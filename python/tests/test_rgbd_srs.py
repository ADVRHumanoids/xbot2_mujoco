"""The RGB-D cameras published with simple_robot_streams from the rendering thread, with a fake capture (no GL)."""
import time

import mujoco
import numpy as np
import pytest

pytest.importorskip('simple_robot_streams')
from simple_robot_streams.cameras import CameraSubscriber

from xbot2_py_mujoco.rgbd import RgbdCameraCfg, RgbdCameraManager, RgbdFrame, camera_intrinsics, render_resolution
from xbot2_py_mujoco.rgbd_srs import RgbdSrsPublisher
from xbot2_py_mujoco.simulate import _srs_camera_names, _srs_camera_sizes


def model():
    return mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
      <body name="mount" mocap="true"><camera name="front" resolution="64 40" fovy="60"/>
        <camera name="rear"/></body>
    </worldbody></mujoco>''')


class FakeCapture:
    """Frames whose rgb encodes the simulation time, at each camera's render resolution."""

    def __init__(self, m, configs):
        self.model = m

    def render(self, name, state, spec):
        data = mujoco.MjData(self.model)
        mujoco.mj_setState(self.model, data, state, spec)
        width, height = render_resolution(self.model, self.model.camera(name).id)
        rgb = np.full((height, width, 3), int(data.time * 10) % 256, dtype=np.uint8)
        depth = np.linspace(0.5, 2.0, height * width, dtype=np.float32).reshape(height, width)
        depth[:2, :2] = np.nan # the nearest resize to half size samples one of these
        empty = np.zeros(3)
        return RgbdFrame(name, float(data.time), rgb, depth, camera_intrinsics(self.model, name), empty, np.eye(3),
                         'mount', empty, np.eye(3))

    def close(self):
        pass


def test_render_resolution_and_intrinsics():
    m = model()
    assert render_resolution(m, m.camera('front').id) == (64, 40)
    assert render_resolution(m, m.camera('rear').id) == (640, 480)
    k = camera_intrinsics(m, 'front')
    fy = 40 / (2 * np.tan(np.radians(60) / 2))
    np.testing.assert_allclose(k, [[fy, 0, 31.5], [0, fy, 19.5], [0, 0, 1]])


def test_frames_published_from_the_rendering_thread():
    m = model()
    configs = [RgbdCameraCfg('front', 50), RgbdCameraCfg('rear', 50)]
    publisher = RgbdSrsPublisher(m, configs, 'tcp://127.0.0.1:*', sizes={None: (20, 32), 'rear': (48, 64)},
                                 names={'front': 'zed'})
    manager = RgbdCameraManager(m, configs, capture_factory=FakeCapture, on_frame=publisher.publish)
    data = mujoco.MjData(m)
    try:
        with CameraSubscriber(publisher.metadata_endpoint) as sub:
            assert set(sub.cameras) == {'zed', 'rear'}
            zed = sub.cameras['zed']
            assert (zed.height, zed.width, zed.rgb_channels, zed.has_depth) == (20, 32, 3, True)
            assert (zed.source_height, zed.source_width) == (40, 64)
            assert zed.fovy_deg == pytest.approx(60.0, abs=0.01)
            assert (sub.cameras['rear'].height, sub.cameras['rear'].width) == (48, 64)
            received = None
            deadline = time.monotonic() + 5
            while received is None and time.monotonic() < deadline: # frames sent before the subscription are lost
                data.time += 0.1
                before = time.time()
                manager.submit(data)
                received = sub.latest('zed', timeout_s=0.05)
            assert received is not None
            frame = received.frame
            assert frame.rgb.shape == (20, 32, 3) and frame.depth.shape == (20, 32)
            assert (frame.rgb == int(frame.t_src_capture * 10) % 256).all()
            assert np.isnan(frame.depth[0, 0])
            assert frame.t_src_capture == pytest.approx(data.time, abs=0.11) # the time of the state it shows
            assert frame.t_wall_capture <= frame.t_wall_send and frame.t_wall_capture >= before - 1.0
    finally:
        manager.close()
        publisher.close()


def test_publisher_errors_stop_the_worker():
    m = model()
    configs = [RgbdCameraCfg('front')]

    def failing(frame, wall_time):
        raise ValueError('publish failed')

    manager = RgbdCameraManager(m, configs, capture_factory=FakeCapture, on_frame=failing)
    try:
        manager.submit(mujoco.MjData(m))
        deadline = time.monotonic() + 5
        with pytest.raises(RuntimeError, match='RGB-D rendering worker failed'):
            while time.monotonic() < deadline:
                manager.check_error()
                time.sleep(0.01)
    finally:
        manager.close()


def test_bad_options():
    m = model()
    configs = [RgbdCameraCfg('front'), RgbdCameraCfg('rear')]
    with pytest.raises(ValueError, match='tcp://HOST:PORT'):
        RgbdSrsPublisher(m, configs, 'ipc:///tmp/cams')
    with pytest.raises(ValueError, match='not RGB-D cameras'):
        RgbdSrsPublisher(m, configs, 'tcp://127.0.0.1:*', sizes={'side': (10, 10)})
    with pytest.raises(ValueError, match='not RGB-D cameras'):
        RgbdSrsPublisher(m, configs, 'tcp://127.0.0.1:*', names={'side': 'x'})
    with pytest.raises(ValueError, match='same srs name'):
        RgbdSrsPublisher(m, configs, 'tcp://127.0.0.1:*', names={'front': 'rear'})


def test_command_line_values():
    assert _srs_camera_sizes(['102x64', 'front=32x20']) == {None: (64, 102), 'front': (20, 32)}
    assert _srs_camera_sizes(None) == {}
    assert _srs_camera_names(['front=zed']) == {'front': 'zed'}
    for bad in (['64'], ['front=0x10'], ['1x1', '2x2']):
        with pytest.raises(ValueError):
            _srs_camera_sizes(bad)
    for bad in (['front'], ['=zed'], ['front=a', 'front=b']):
        with pytest.raises(ValueError):
            _srs_camera_names(bad)
