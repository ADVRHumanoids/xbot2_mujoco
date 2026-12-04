import os
# NVIDIA's OpenGL driver otherwise busy-waits for vsync in the viewer's buffer swaps, keeping a CPU at 100%. The driver
# reads it when it is loaded, so it is set before anything imports OpenGL; a value from the environment is kept.
os.environ.setdefault('__GL_YIELD', 'USLEEP')

import mujoco
from pathlib import Path
import subprocess
import yaml
import argparse
import math
import re
import sys

from xbot2_py_mujoco.mjcf_tools import MjcfGenerator
from xbot2_py_mujoco.model_dump import print_mj_model
from xbot2_py_mujoco.simulator_wrapper import SimulatorWrapper
from xbot2_py_mujoco.terrain_scan import TerrainScanner


def _positive_int(value):
    number = int(value)
    if number <= 0:
        raise argparse.ArgumentTypeError('Must be a positive integer')
    return number


def _positive_float(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('Must be a positive finite number')
    return number


def _nonnegative_float(value):
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError('Must be a non-negative finite number')
    return number


class _AppendXmlMerge(argparse.Action):

    def __call__(self, parser, namespace, values, option_string=None):
        xml_merges = getattr(namespace, self.dest, None)
        if xml_merges is None:
            xml_merges = []
        kind = 'cmd' if option_string == '--xml-cmd' else 'path'
        xml_merges.append((kind, values))
        setattr(namespace, self.dest, xml_merges)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description='MuJoCo xbot2 simulator')

    # --- MjcfGenerator args ---
    g = p.add_argument_group('MjcfGenerator')
    g.add_argument('--urdf',       metavar='PATH', help='Path to robot URDF file')
    g.add_argument('--urdf-cmd',   metavar='CMD',  help='Command that generates the URDF')
    g.add_argument('--name',       default='robot', metavar='NAME', help='Robot name (default: robot)')
    g.add_argument('--xml', dest='xml_merges', action=_AppendXmlMerge, default=None, metavar='PATH',
                   help='Extra MJCF XML file to merge (repeatable, in command-line order)')
    g.add_argument('--xml-cmd', dest='xml_merges', action=_AppendXmlMerge, default=None, metavar='CMD',
                   help='Command that generates extra MJCF XML file to merge (repeatable, in command-line order)')
    g.add_argument('--output-dir', metavar='DIR',  help='MjcfGenerator output directory')
    g.add_argument('--copy-assets', action='store_true', help='Copy assets instead of symlinking')
    g.add_argument('--dump-model', metavar='PATH',
                   help='Write a human-readable dump of the compiled MuJoCo model to PATH '
                        '(bodies, joints, dofs, actuators, ..., then the full mj_printModel output)')

    # --- SimulatorWrapper args ---
    s = p.add_argument_group('SimulatorWrapper')
    s.add_argument('--srdf',       metavar='PATH', help='Path to robot SRDF file')
    s.add_argument('--srdf-cmd',   metavar='CMD',  help='Command that generates the SRDF')
    viewers = s.add_mutually_exclusive_group()
    viewers.add_argument('--headless', action='store_true', help='Disable MuJoCo viewer')
    viewers.add_argument('--web-viewer', action='store_true', help='Opt in to MuJoCo Studio web viewer')
    s.add_argument('--web-port', type=int, choices=range(65536), default=0, metavar='PORT',
                   help='Web viewer port (0 selects a free port starting at 8080)')
    s.add_argument('--web-open-browser', action='store_true', help='Open the web viewer in a browser')
    s.add_argument('--viewer-fps',            type=int,   default=60,    metavar='N',   help='Viewer render fps (default: 60)')
    s.add_argument('--base-velocity-plot-body', metavar='BODY',
                   help='Show linear and angular velocity plots in this body frame')
    s.add_argument('--disable-ros',           action='store_true', help='Disable ROS2 publishing')
    s.add_argument('--disable-odometry',      action='store_true', help='Disable the ROS2 odometry of the root bodies')
    s.add_argument('--disable-rgbd-ros',      action='store_true',
                   help='Disable the ROS2 images, camera info and TF of the RGB-D cameras')
    s.add_argument('--ros-node-name',         metavar='NAME', help='ROS2 node name')
    s.add_argument('--ros-topic',             metavar='TOPIC', help='ROS2 robot_description topic')
    s.add_argument('--send-state-decimation', type=int,   metavar='N',   help='Send state every N steps')
    s.add_argument('--sync-interval',         type=float, metavar='SEC', help='Real-time sync interval in seconds')
    s.add_argument('--target-rtf',            type=float, metavar='RTF', help='Target real-time factor (default: 1.0)')
    s.add_argument('--socket-path',           metavar='PATH', help='Unix socket path for xbot2 bridge')
    s.add_argument('--remote-control-endpoint', metavar='ENDPOINT',
                   help='Enable the ZeroMQ/JSON control server (for example tcp://127.0.0.1:5555)')
    s.add_argument('--actuator-delay', type=_nonnegative_float, default=0.0, metavar='SEC',
                   help='Delay XBot2 actuator commands by simulation seconds (default: 0)')
    s.add_argument('--spawn-file',            metavar='PATH', help='YAML file with spawn locations')
    s.add_argument('--detect-spawn-locations', action='store_true',
                   help='Load spawn_locations.yaml beside a merged XML file')

    scan = p.add_argument_group('Terrain height scan')
    scan.add_argument('--terrain-scan-body', metavar='BODY',
                      help='Enable terrain scanning centered on this robot root body')
    scan.add_argument('--terrain-scan-shape', nargs=2, type=_positive_int,
                      default=(17, 11), metavar=('N', 'M'),
                      help='Samples along body heading and horizontal lateral axis (default: 17 11)')
    scan.add_argument('--terrain-scan-spacing', nargs=2, type=_positive_float,
                      default=(0.1, 0.1), metavar=('DX', 'DY'),
                      help='Forward and lateral grid spacing in meters (default: 0.1 0.1)')
    scan.add_argument('--terrain-scan-z-offset', type=_positive_float, default=2.0,
                      metavar='METERS', help='Ray origin height above the robot body (default: 2)')
    scan.add_argument('--terrain-scan-max-distance', type=_positive_float, default=5.0,
                      metavar='METERS', help='Maximum downward ray distance (default: 5)')
    scan.add_argument('--terrain-scan-excluded-groups', nargs='+', type=int,
                      choices=range(6), default=(0, 1, 3), metavar='GROUP',
                      help='Geom groups excluded from rays (default: 0 1 3)')
    scan.add_argument('--terrain-scan-decimation', type=_positive_int, default=100,
                      metavar='STEPS', help='Scan every this many simulation steps (default: 100)')
    scan.add_argument('--terrain-scan-topic', default='/heightscan', metavar='TOPIC',
                      help='ROS PointCloud2 topic when ROS is enabled (default: /heightscan)')
    scan.add_argument('--no-terrain-scan-visualization', action='store_true',
                      help='Hide scan spheres while still computing terrain heights')

    poses = p.add_argument_group('Link poses (simple_robot_streams)')
    poses.add_argument('--pose-link', dest='pose_links', nargs=2, action='append', default=None,
                       metavar=('LINK', 'FRAME'),
                       help='Publish the pose of body LINK relative to body FRAME, "world" for the world frame '
                            '(repeatable; needs the simple_robot_streams package)')
    poses.add_argument('--pose-endpoint', default='tcp://*:5800', metavar='ENDPOINT',
                       help='Address the pose publisher binds to (default: tcp://*:5800)')
    poses.add_argument('--pose-decimation', type=_positive_int, default=1, metavar='STEPS',
                       help='Publish poses every this many simulation steps (default: 1)')

    srs = p.add_argument_group('RGB-D cameras over simple_robot_streams')
    srs.add_argument('--srs-cameras', metavar='ENDPOINT',
                     help='Publish the RGB-D cameras with simple_robot_streams, as soon as they are rendered: the '
                          'metadata on ENDPOINT (tcp://HOST:PORT, e.g. tcp://*:5700), the cameras on the following '
                          'ports, in the order of the <rgbd> elements')
    srs.add_argument('--srs-camera-size', dest='srs_camera_sizes', action='append', default=None,
                     metavar='[CAMERA=]WxH',
                     help='Published resolution, width x height: of CAMERA, or of every camera without its own '
                          '(repeatable; default: the render resolution)')
    srs.add_argument('--srs-camera-name', dest='srs_camera_names', action='append', default=None,
                     metavar='CAMERA=NAME', help='Publish CAMERA as NAME (repeatable; default: its own name)')

    # ros2 launch passes each $(var ...) substitution as one argument, even when
    # it is empty: drop blank arguments, so optional flags can be left empty
    if argv is None:
        argv = sys.argv[1:]
    return p.parse_args([arg for arg in argv if arg.strip()])


def _read_or_run(path_arg, cmd_arg, label):
    if path_arg and cmd_arg:
        raise ValueError(f'Provide either --{label} or --{label}-cmd, not both')
    if path_arg:
        return Path(path_arg).read_text()
    if cmd_arg:
        try:
            result = subprocess.run(cmd_arg, shell=True, capture_output=True, text=True, check=True)
        except subprocess.CalledProcessError as e:
            print(e.stderr)
            raise
        return result.stdout
    return None

def _load_spawn_locations(path):
    if path is None:
        return [(0.0, 0.0, 0.0)]
    locations = yaml.safe_load(Path(path).read_text())
    if isinstance(locations, dict) and 'spawn_locations' in locations:
        locations = locations['spawn_locations']
    if not locations:
        raise ValueError('Spawn file must contain at least one spawn location')
    if isinstance(locations, dict):
        locations = locations.values()
    try:
        locations = [tuple(float(value) for value in location) for location in locations]
    except (TypeError, ValueError) as exc:
        raise ValueError('Spawn locations must be [x, y, z] values') from exc
    if any(len(location) != 3 or not all(math.isfinite(value) for value in location)
           for location in locations):
        raise ValueError('Spawn locations must be finite [x, y, z] values')
    return locations


def _detect_spawn_file(xml_merges):
    for kind, xml_value in xml_merges or []:
        if kind != 'path':
            continue
        candidate = Path(xml_value).expanduser().parent / 'spawn_locations.yaml'
        if candidate.is_file():
            return candidate
    return None


def _pose_links(pairs):
    links = {}
    for link, frame in pairs or []:
        if link in links:
            raise ValueError(f'--pose-link {link} given more than once')
        links[link] = frame
    return links


def _srs_camera_sizes(values):
    """--srs-camera-size values as {camera or None: (height, width)}."""
    sizes = {}
    for value in values or []:
        camera, _, size = value.rpartition('=')
        match = re.fullmatch(r'(\d+)x(\d+)', size)
        if match is None or int(match.group(1)) <= 0 or int(match.group(2)) <= 0:
            raise ValueError(f'--srs-camera-size {value}: the size must be WxH, e.g. 102x64')
        key = camera or None
        if key in sizes:
            raise ValueError(f'--srs-camera-size given more than once for {camera or "all cameras"}')
        sizes[key] = (int(match.group(2)), int(match.group(1)))
    return sizes


def _srs_camera_names(values):
    """--srs-camera-name values as {camera: name}."""
    names = {}
    for value in values or []:
        camera, sep, name = value.partition('=')
        if not sep or not camera or not name:
            raise ValueError(f'--srs-camera-name {value}: must be CAMERA=NAME')
        if camera in names:
            raise ValueError(f'--srs-camera-name given more than once for {camera}')
        names[camera] = name
    return names


def main():

    args = parse_args()

    # read urdf and srdf from file or command
    urdf = _read_or_run(args.urdf, args.urdf_cmd, 'urdf')
    if urdf is None:
        raise ValueError('Provide either --urdf or --urdf-cmd')
    srdf = _read_or_run(args.srdf, args.srdf_cmd, 'srdf')
    spawn_file = args.spawn_file
    if spawn_file is None and args.detect_spawn_locations:
        spawn_file = _detect_spawn_file(args.xml_merges)
    spawn_locations = _load_spawn_locations(spawn_file) if spawn_file is not None else None
    pose_links = _pose_links(args.pose_links)
    srs_camera_sizes = _srs_camera_sizes(args.srs_camera_sizes)
    srs_camera_names = _srs_camera_names(args.srs_camera_names)

    # create the mjcf file (xml) from the urdf, merging extra xml files and
    # finally patching the result with information from the config yaml file
    gen = MjcfGenerator(name=args.name,
                        urdf_str=urdf,
                        output_dir=args.output_dir,
                        copy_assets=args.copy_assets)

    for xml_kind, xml_value in args.xml_merges or []:
        if xml_kind == 'path':
            gen.merge_xml(Path(xml_value))
        else:
            xml_str = _read_or_run(None, xml_value, 'xml')
            gen.merge_xml(xml_str)

    # create mujoco model from the generated mjcf xml string
    model = mujoco.MjModel.from_xml_string(gen.generate_mjcf_string())
    if args.dump_model:
        print_mj_model(model, full_dump=True, file=args.dump_model)
        print(f'[Simulator] Model dump written to {args.dump_model}')

    terrain_scanner = None
    if args.terrain_scan_body:
        terrain_scanner = TerrainScanner(
            model, robot_body=args.terrain_scan_body,
            shape=args.terrain_scan_shape, spacing=args.terrain_scan_spacing,
            z_offset=args.terrain_scan_z_offset,
            max_distance=args.terrain_scan_max_distance,
            excluded_geom_groups=args.terrain_scan_excluded_groups,
        )

    # create simulator wrapper, which will handle the simulation loop, viewer, ROS publishing, and xbot2 bridge communication
    sim = SimulatorWrapper(
        model=model,
        q_init=gen.q_init,
        viewer=not args.headless,
        viewer_fps=args.viewer_fps,
        viewer_backend="web" if args.web_viewer else "native",
        web_port=args.web_port,
        web_open_browser=args.web_open_browser,
        base_velocity_plot_body=args.base_velocity_plot_body,
        ros=not args.disable_ros,
        ros_node_name=args.ros_node_name,
        ros_robot_description_topic=args.ros_topic,
        urdf_str=urdf,
        srdf_str=srdf,
        send_state_decimation=args.send_state_decimation,
        sync_interval=args.sync_interval,
        target_rtf=args.target_rtf,
        socket_path=args.socket_path,
        remote_control_endpoint=args.remote_control_endpoint,
        actuator_delay_s=args.actuator_delay,
        spawn_locations=spawn_locations,
        terrain_scanner=terrain_scanner,
        terrain_scan_decimation=args.terrain_scan_decimation,
        terrain_scan_visualization=not args.no_terrain_scan_visualization,
        terrain_scan_topic=args.terrain_scan_topic,
        rgbd_cameras=gen.rgbd_cameras,
        pose_links=pose_links,
        pose_endpoint=args.pose_endpoint,
        pose_decimation=args.pose_decimation,
        odometry=not args.disable_odometry,
        rgbd_ros=not args.disable_rgbd_ros,
        srs_cameras_endpoint=args.srs_cameras,
        srs_camera_sizes=srs_camera_sizes,
        srs_camera_names=srs_camera_names,
        imus=gen.imus,
        lidars=gen.lidars,
    )

    # main simulation loop, which runs until the viewer window is closed (if enabled) or the process is killed
    try:
        while sim.running:
            sim.pre_step()
            sim.step()
            sim.post_step()
    finally:
        sim.close()


if __name__ == '__main__':
    main()
