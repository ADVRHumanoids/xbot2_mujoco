import pytest
import mujoco
import numpy as np

from xbot2_py_mujoco.simulate import (
    _detect_spawn_file,
    _load_spawn_locations,
    parse_args,
)
from xbot2_py_mujoco.simulator_wrapper import SimulatorWrapper


def test_parse_args_preserves_xml_merge_order():
    args = parse_args([
        '--urdf', 'robot.urdf',
        '--xml-cmd', 'xacro options.xml.xacro',
        '--xml', 'world.xml',
        '--xml-cmd', 'xacro actuators.xml.xacro',
    ])

    assert args.xml_merges == [
        ('cmd', 'xacro options.xml.xacro'),
        ('path', 'world.xml'),
        ('cmd', 'xacro actuators.xml.xacro'),
    ]


def test_actuator_delay_cli():
    assert parse_args([]).actuator_delay == 0.0
    assert parse_args(['--actuator-delay', '0.025']).actuator_delay == 0.025
    for value in ('-1', 'nan', 'inf'):
        with pytest.raises(SystemExit):
            parse_args(['--actuator-delay', value])


def test_load_spawn_locations(tmp_path):
    spawn_file = tmp_path / 'spawn.yaml'
    spawn_file.write_text('spawn_locations:\n  - [1, 2, 3]\n  - [4, 5, 6]\n')

    assert _load_spawn_locations(spawn_file) == [(1.0, 2.0, 3.0), (4.0, 5.0, 6.0)]
    assert _load_spawn_locations(None) == [(0.0, 0.0, 0.0)]


def test_detect_spawn_file_from_merged_xml(tmp_path):
    world = tmp_path / 'world.xml'
    world.write_text('<mujoco/>')
    spawn_file = tmp_path / 'spawn_locations.yaml'
    spawn_file.write_text('spawn_locations:\n  - [1, 2, 3]\n')

    assert _detect_spawn_file([('path', str(world))]) == spawn_file
    assert _detect_spawn_file([('cmd', 'generate-world')]) is None


@pytest.mark.parametrize('contents', [
    'spawn_locations:\n  stairs: [1, 2, 3]\n  rough: [4, 5, 6]\n',
    'stairs: [1, 2, 3]\nrough: [4, 5, 6]\n',
])
def test_load_named_spawn_locations(tmp_path, contents):
    spawn_file = tmp_path / 'spawn.yaml'
    spawn_file.write_text(contents)
    assert _load_spawn_locations(spawn_file) == [(1., 2., 3.), (4., 5., 6.)]


def test_load_spawn_locations_rejects_invalid_shape(tmp_path):
    spawn_file = tmp_path / 'spawn.yaml'
    spawn_file.write_text('spawn_locations:\n  - [1, 2]\n')

    with pytest.raises(ValueError, match=r'\[x, y, z\]'):
        _load_spawn_locations(spawn_file)


@pytest.mark.parametrize('spawn_locations, expected_position', [
    ([(1.0, 2.0, 0.5)], [1.0, 2.0, 0.5]),
    ({'stairs': (1.0, 2.0, 0.5)}, [1.0, 2.0, 0.5]),
    (None, [0.0, 0.0, 1.0]),
])
def test_startup_sets_spawn_before_viewer_and_bridge(monkeypatch, spawn_locations, expected_position):
    from contextlib import nullcontext
    from types import SimpleNamespace
    from xbot2_py_mujoco import simulator_wrapper as wrapper

    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body pos="0 0 1"><freejoint/>'
        '<geom size=".1"/></body></worldbody></mujoco>'
    )
    observed = []

    viewer = SimpleNamespace(close=lambda: None, lock=nullcontext,
                             opt=SimpleNamespace(geomgroup=np.ones(6, dtype=np.uint8)))

    def launch(model, data, **kwargs):
        observed.append(data.qpos[:3].copy())
        return viewer

    def bridge(**kwargs):
        observed.append(kwargs['data'].qpos[:3].copy())
        return SimpleNamespace(close=lambda: None)

    monkeypatch.setattr(wrapper, 'launch_passive', launch)
    monkeypatch.setattr(wrapper, 'MjXbot2Bridge', bridge)
    sim = SimulatorWrapper(model, viewer=True, ros=False, spawn_locations=spawn_locations)
    try:
        assert sim.data.time == 0.0
        np.testing.assert_allclose(sim.data.qpos[:3], expected_position)
        np.testing.assert_allclose(sim.data.xpos[1], expected_position)
        assert len(observed) == 2
        for position in observed:
            np.testing.assert_allclose(position, expected_position)
        # collision geoms (group 1) start hidden, the others visible
        assert viewer.opt.geomgroup.tolist() == [1, 0, 1, 1, 1, 1]
    finally:
        sim.close()


def test_respawn_key_moves_free_root():
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><worldbody><body><freejoint/><geom size="1 1 1"/></body></worldbody></mujoco>'
    )
    simulator = SimulatorWrapper.__new__(SimulatorWrapper)
    simulator.model = model
    simulator.data = mujoco.MjData(model)
    simulator.spawn_locations = [(1.0, 2.0, 3.0)]
    simulator.q_init = {}
    simulator._respawn_lock = __import__('threading').Lock()
    simulator._respawn_requested = False
    simulator._paused = False

    simulator._viewer_key_callback(ord('r'))
    simulator._handle_respawn_request()

    assert simulator.data.qpos[:7].tolist() == [1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0]


@pytest.mark.parametrize('enabled', [None, '', 'base'])
def test_main_wires_terrain_scan_options(monkeypatch, enabled):
    from types import SimpleNamespace
    from xbot2_py_mujoco import simulate

    argv = ['--urdf', 'robot.urdf', '--headless', '--disable-ros',
            '--actuator-delay', '0.025', '--base-velocity-plot-body=base']
    if enabled:
        argv += [
            '--terrain-scan-body', 'base', '--terrain-scan-shape', '3', '2',
            '--terrain-scan-spacing', '0.2', '0.3',
            '--terrain-scan-z-offset', '1', '--terrain-scan-max-distance', '4',
            '--terrain-scan-excluded-groups', '3', '4',
            '--terrain-scan-decimation', '5', '--no-terrain-scan-visualization',
            '--terrain-scan-topic', '/custom_heightscan',
        ]
    elif enabled == '':
        argv += ['--terrain-scan-body=']
    args = parse_args(argv)
    monkeypatch.setattr(simulate, 'parse_args', lambda: args)
    monkeypatch.setattr(simulate, '_read_or_run', lambda *args: '<robot/>')
    xml = '''<mujoco><worldbody>
      <geom type="plane" size="10 10 .1" group="2"/>
      <body name="base" pos="0 0 1">
        <freejoint/><geom type="box" size=".1 .1 .1" group="3"/>
      </body>
    </worldbody></mujoco>'''
    monkeypatch.setattr(simulate, 'MjcfGenerator', lambda **kwargs:
                        SimpleNamespace(q_init={}, rgbd_cameras=['camera-config'], imus=['imu-config'], lidars=['lidar-config'], generate_mjcf_string=lambda: xml))
    captured = {}
    closed = []

    def create_simulator(**kwargs):
        captured.update(kwargs)
        return SimpleNamespace(running=False, close=lambda: closed.append(True))

    monkeypatch.setattr(simulate, 'SimulatorWrapper', create_simulator)
    simulate.main()
    assert closed == [True]
    assert captured['viewer'] is False
    assert captured['actuator_delay_s'] == 0.025
    assert captured['rgbd_cameras'] == ['camera-config']
    assert captured['imus'] == ['imu-config']
    assert captured['lidars'] == ['lidar-config']
    assert captured['base_velocity_plot_body'] == 'base'
    if enabled:
        scanner = captured['terrain_scanner']
        scan = scanner.scan(mujoco.MjData(captured['model']))
        assert scan.heights.shape == (2, 3)
        np.testing.assert_allclose(scan.heights, 0)
        np.testing.assert_allclose(scan.x, [[-.2, 0, .2]] * 2)
        np.testing.assert_allclose(scan.y, [[-.15] * 3, [.15] * 3])
        assert scan.ray_start_height == 2
        assert scanner.max_distance == 4
        assert captured['terrain_scan_decimation'] == 5
        assert captured['terrain_scan_visualization'] is False
        assert captured['terrain_scan_topic'] == '/custom_heightscan'
    else:
        assert captured['terrain_scanner'] is None
        assert captured['terrain_scan_decimation'] == 100
        assert captured['terrain_scan_visualization'] is True
        assert captured['terrain_scan_topic'] == '/heightscan'


@pytest.mark.parametrize('options', [
    ['--terrain-scan-shape', '0', '2'],
    ['--terrain-scan-spacing', '.1', '-.1'],
    ['--terrain-scan-z-offset', 'nan'],
    ['--terrain-scan-max-distance', 'inf'],
    ['--terrain-scan-decimation', '0'],
    ['--terrain-scan-excluded-groups', '6'],
])
def test_cli_rejects_invalid_terrain_scan_values(options):
    with pytest.raises(SystemExit) as exc:
        parse_args(options)
    assert exc.value.code == 2


def test_parse_args_ignores_blank_arguments(monkeypatch):
    args = parse_args(['--urdf', 'robot.urdf', '', ' ', '--headless', '\n'])
    assert args.urdf == 'robot.urdf' and args.headless
    monkeypatch.setattr('sys.argv', ['simulate.py', '--urdf', 'robot.urdf', '', '  '])
    assert parse_args().urdf == 'robot.urdf'


def test_base_velocity_plot_cli_defaults():
    assert parse_args([]).base_velocity_plot_body is None
    assert parse_args(['--base-velocity-plot-body=']).base_velocity_plot_body == ''
