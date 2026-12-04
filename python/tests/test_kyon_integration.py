"""Opt-in system test using installed kyon_mujoco resources.

Run with KYON_MUJOCO_TEST=1 after sourcing ROS and the Kyon workspace.
Native viewing requires a display (or xvfb-run); web viewing does not.
"""
import os
from pathlib import Path
import socket
import subprocess
import time
from urllib.request import urlopen

import mujoco
import numpy as np
import pytest

from xbot2_py_mujoco.mjcf_tools import MjcfGenerator
from xbot2_py_mujoco.simulator_wrapper import SimulatorWrapper
from xbot2_py_mujoco.terrain_scan import TerrainScanner

pytestmark = pytest.mark.skipif(
    os.environ.get('KYON_MUJOCO_TEST') != '1', reason='opt-in Kyon system test',
)


@pytest.fixture(scope='module')
def kyon(tmp_path_factory):
    from ament_index_python.packages import get_package_share_directory
    share = {name: Path(get_package_share_directory(name))
             for name in ('kyon_mujoco', 'kyon_urdf')}
    options = ['floating_joint:=true', 'upper_body:=true', 'legs:=true',
               'sensors:=false', 'payload:=false', 'varta:=true',
               'dagana:=false', 'feet:=true', 'wheels:=false',
               'steering_wheels:=false', 'ft_sensors:=true', 'velodyne:=false']

    def xacro(path):
        return subprocess.check_output(['xacro', str(path), *options], text=True)

    gen = MjcfGenerator('kyon', xacro(share['kyon_urdf'] / 'urdf/kyon_robot.urdf.xacro'),
                        output_dir=str(tmp_path_factory.mktemp('kyon')))
    gen.merge_xml(xacro(share['kyon_mujoco'] / 'mjcf/kyon_mujoco.xml.xacro'))
    gen.merge_xml(share['kyon_mujoco'] / 'world/world.xml')
    return gen.generate_mjcf_string(), gen.q_init


def _use_loopback_web(monkeypatch):
    from mujoco.studio.web import web_server
    original_bind = web_server.bind_public_socket

    def bind_loopback(host, port=0):
        # System tests must not expose the robot or logs on the LAN.
        sock = original_bind("127.0.0.1", port)
        assert sock.getsockname()[0] == "127.0.0.1"
        return sock

    monkeypatch.setattr(web_server, "bind_public_socket", bind_loopback)


@pytest.mark.parametrize('backend', ['headless', 'native', 'web'])
def test_kyon_simulation(kyon, backend, tmp_path, monkeypatch):
    if backend == "web":
        _use_loopback_web(monkeypatch)

    xml, q_init = kyon
    model = mujoco.MjModel.from_xml_string(xml)
    scanner = TerrainScanner(model, 'pelvis')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    simulator = SimulatorWrapper(
        model, q_init=q_init, ros=True, viewer=backend != 'headless',
        viewer_backend='web' if backend == 'web' else 'native', web_port=port,
        socket_path=str(tmp_path / 'bridge.sock'), target_rtf=10,
        terrain_scanner=scanner, terrain_scan_decimation=10,
        remote_control_endpoint=f'ipc://{tmp_path}/control.sock',
    )
    try:
        for _ in range(100):
            simulator.run()
        assert simulator.data.time == pytest.approx(100 * model.opt.timestep)
        assert np.isfinite(simulator.data.qpos).all()
        assert simulator.terrain_scan is not None
        simulator.remote_control.handle_request({
            'command': 'add_payload', 'body': 'pelvis', 'mass': 1.0,
            'position': [0, 0, .2],
        })
        simulator.set_paused()
        before = simulator.data.time
        for _ in range(3):
            simulator.run()
        assert simulator.data.time == before
        if backend != 'headless':
            assert simulator.viewer.user_scn.ngeom > 0
        simulator.advance(.01666)
        while simulator._advance_requests or simulator._advance_target is not None:
            simulator.run()
        assert simulator.data.time >= before + .01666
        simulator.set_paused(False)
        simulator.run()
        if backend == 'web':
            deadline = time.monotonic() + 15
            while True:
                try:
                    with urlopen(f'http://127.0.0.1:{port}/', timeout=2) as response:
                        assert response.status == 200
                        assert b'<html' in response.read().lower()
                    break
                except OSError:
                    if time.monotonic() >= deadline:
                        raise
                    simulator.run()
            assert simulator.viewer.is_running()
    finally:
        simulator.close()
        # SimulatorWrapper currently leaves ownership of ROS context to callers.
        import rclpy
        simulator.ros_node.destroy_node()
        rclpy.shutdown()


@pytest.mark.skipif(os.environ.get('KYON_MUJOCO_BROWSER_TEST') != '1',
                    reason='opt-in Playwright browser test')
def test_kyon_web_browser(kyon, tmp_path, monkeypatch):
    """Verify real browser rendering and controls against the host sim state."""
    import shutil
    import threading
    playwright = pytest.importorskip('playwright.sync_api')
    _use_loopback_web(monkeypatch)
    xml, q_init = kyon
    model = mujoco.MjModel.from_xml_string(xml)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    simulator = SimulatorWrapper(
        model, q_init=q_init, ros=False, viewer_backend='web', web_port=port,
        socket_path=str(tmp_path / 'browser-bridge.sock'),
        remote_control_endpoint=f'ipc://{tmp_path}/browser-control.sock',
    )
    simulator.remote_control.handle_request({
        'command': 'add_payload', 'body': 'pelvis', 'mass': 1.0,
        'position': [0, 0, .2],
    })
    from unittest.mock import Mock
    respawn = Mock(wraps=simulator._respawn)
    monkeypatch.setattr(simulator, '_respawn', respawn)
    simulator.run()
    simulator.set_paused()
    stop = threading.Event()
    sim_errors = []

    def run():
        try:
            while not stop.is_set() and simulator.running:
                simulator.run()
        except BaseException as error:
            sim_errors.append(error)

    thread = threading.Thread(target=run)
    thread.start()

    def wait_for(predicate):
        deadline = time.monotonic() + 10
        while not predicate():
            assert not sim_errors, sim_errors
            assert time.monotonic() < deadline, 'Browser control did not reach simulator'
            time.sleep(.01)

    try:
        with playwright.sync_playwright() as api:
            with api.chromium.launch(
                executable_path=shutil.which('google-chrome'), headless=True,
                args=['--enable-unsafe-swiftshader'],
            ) as browser:
                page = browser.new_page(viewport={'width': 1280, 'height': 900})
                logs, errors = [], []
                page.on('console', lambda message: logs.append(message.text))
                page.on('pageerror', lambda error: errors.append(str(error)))
                page.goto(f'http://127.0.0.1:{port}/')
                deadline = time.monotonic() + 30
                while not any('Model loaded and scene initialized successfully!' in log
                              for log in logs):
                    assert not errors, errors
                    assert time.monotonic() < deadline, logs
                    page.wait_for_timeout(100)
                assert page.locator('canvas').is_visible()
                page.mouse.click(900, 650)
                page.keyboard.press('Space')
                wait_for(lambda: not simulator.paused)
                page.wait_for_timeout(150)
                assert simulator.data.time > model.opt.timestep
                page.keyboard.press('Space')
                wait_for(lambda: simulator.paused)
                before = simulator.data.time
                page.wait_for_timeout(150)
                assert simulator.data.time == before
                page.keyboard.press('ArrowRight')
                wait_for(lambda: simulator.data.time >= before + .01666)
                page.wait_for_timeout(150)
                assert .01666 <= simulator.data.time - before < .01666 + model.opt.timestep + 1e-9
                page.keyboard.press('Equal')
                wait_for(lambda: simulator.target_rtf == 1.1)
                page.keyboard.press('Minus')
                wait_for(lambda: simulator.target_rtf == 1.0)
                assert simulator.viewer.user_scn.ngeom > 0
                page.screenshot(path=str(tmp_path / 'kyon-web.png'))
                page.keyboard.press('r')
                page.wait_for_timeout(150)
                respawn.assert_not_called()
                page.keyboard.press('Space')
                wait_for(lambda: not simulator.paused)
                page.keyboard.press('r')
                wait_for(lambda: respawn.call_count == 1)
                page.keyboard.press('Space')
                wait_for(lambda: simulator.paused)
                assert not errors, errors
                assert not sim_errors, sim_errors
    finally:
        stop.set()
        thread.join(timeout=5)
        assert not thread.is_alive(), 'Simulation thread did not stop'
        simulator.close()
