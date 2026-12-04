
import time
import math
from collections import deque
import functools
import random
import threading
from typing import Callable

import mujoco
import numpy as np
from mujoco.viewer import launch_passive, Handle
from xbot2_py_mujoco.remote_control import RemoteControlServer
from xbot2_py_mujoco.simulation_control import SimulationControl
from xbot2_py_mujoco.base_velocity_plot import BaseVelocityPlot
from xbot2_py_mujoco.terrain_scan import TerrainScanner, TerrainScan
from xbot2_py_mujoco.rgbd import RgbdCameraCfg, RgbdCameraManager, validate_cameras
from xbot2_py_mujoco.imu import Imu, ImuCfg, ImuSample
from xbot2_py_mujoco.lidar import Lidar, LidarCfg, LidarScan


def MjXbot2Bridge(*args, **kwargs):
    """Load the default transport only when it is actually selected."""
    from xbot2_py_mujoco.mj_xbot2_bridge import MjXbot2Bridge as Bridge
    return Bridge(*args, **kwargs)


class SimulatorWrapper:
    """MuJoCo simulation with an optional injected command/state bridge.

    bridge_factory(model, data) overrides the default transport, including when
    enable_xbot2_bridge=False. Bridges implement receive(), send_state(), and
    close(). An optional reset() hook is called after initial joint placement
    and on respawn/reset; legacy bridges retain reset_velocity_integrators().
    """

    # Wall time a lagging simulation may recover by running faster than the target RTF.
    MAX_PACING_LAG = 0.01

    def __init__(self, model: mujoco.MjModel,
                 q_init: dict[str, float] = None,
                 ignore_joints: list[str] = None,
                 viewer: bool = True,
                 viewer_fps: int = 60,
                 viewer_key_callback: Callable[[int], None] = None,
                 ros: bool = True,
                 ros_node_name: str = None,
                 ros_robot_description_topic: str = None,
                 urdf_str: str = None,
                 srdf_str: str = None,
                 send_state_decimation: int = None,
                 sync_interval: float = None,
                 target_rtf: float = None,
                 socket_path: str = None,
                 remote_control_endpoint: str = None,
                 actuator_delay_s: float = 0.0,
                 spawn_locations: list[tuple[float, float, float]] | dict[str, tuple[float, float, float]] = None,
                 terrain_scanner: TerrainScanner = None,
                 terrain_scan_decimation: int = 100,
                 terrain_scan_visualization: bool = True,
                 terrain_scan_topic: str = '/heightscan',
                 rgbd_cameras: list[RgbdCameraCfg] | None = None,
                 imus: list[ImuCfg] | None = None,
                 lidars: list[LidarCfg] | None = None,
                 base_velocity_plot_body: str = None,
                 enable_xbot2_bridge: bool = True,
                 bridge_factory: Callable[[mujoco.MjModel, mujoco.MjData], object] = None,
                 enable_pacing: bool = True,
                 viewer_backend: str = "native",
                 web_port: int = 0,
                 web_open_browser: bool = False,
                 pose_links: dict[str, str] | None = None,
                 pose_endpoint: str = 'tcp://*:5800',
                 pose_decimation: int = 1,
                 odometry: bool = True,
                 rgbd_ros: bool = True,
                 srs_cameras_endpoint: str | None = None,
                 srs_camera_sizes: dict[str | None, tuple[int, int]] | None = None,
                 srs_camera_names: dict[str, str] | None = None):

        # A custom factory takes precedence over the default XBot2 bridge flag.
        self._custom_bridge = bridge_factory is not None
        self.enable_pacing = enable_pacing
        self.physics_steps = 0
        self._status_text = ''
        self._status_text_was_visible = False
        self._status_font = None

        if viewer_backend not in ("native", "web"):
            raise ValueError("viewer_backend must be native or web")
        if isinstance(web_port, bool) or not isinstance(web_port, int) or not 0 <= web_port <= 65535:
            raise ValueError("web_port must be an integer between 0 and 65535")

        rgbd_cameras = tuple(rgbd_cameras or ())
        validate_cameras(model, rgbd_cameras)
        self.rgbd_manager = None
        self.rgbd_publisher = None
        self.rgbd_srs_publisher = None

        if (isinstance(terrain_scan_decimation, bool)
                or not isinstance(terrain_scan_decimation, int)
                or terrain_scan_decimation <= 0):
            raise ValueError("terrain_scan_decimation must be a positive integer")
        if (isinstance(pose_decimation, bool)
                or not isinstance(pose_decimation, int)
                or pose_decimation <= 0):
            raise ValueError("pose_decimation must be a positive integer")
        if terrain_scanner is not None and terrain_scanner.model is not model:
            raise ValueError("terrain_scanner must use the simulator model")
        self.terrain_scanner = terrain_scanner
        self.terrain_scan_decimation = terrain_scan_decimation
        self.terrain_scan: TerrainScan | None = None
        self.terrain_scan_visualization = terrain_scan_visualization
        self.terrain_scan_pub = None
        self.lidars = [Lidar(model, cfg) for cfg in lidars or ()]
        self.lidar_scans: dict[str, LidarScan] = {}
        self.lidar_pubs = {}
        self.lidar_scan_pubs = {}
        self.imus = [Imu(model, cfg) for cfg in imus or ()]
        self.imu_samples: dict[str, ImuSample] = {}
        self.imu_pubs = {}
        self.clock_pub = None
        self.odometry_publisher = None

        # define default values
        if q_init is None:
            q_init = {}

        if ignore_joints is None:
            ignore_joints = []

        if ros_robot_description_topic is None:
            ros_robot_description_topic = '/robot_description'
        
        if ros_node_name is None:
            ros_node_name = 'simulator_wrapper_node'

        if send_state_decimation is None:
            send_state_decimation = 1

        if sync_interval is None:
            sync_interval = 0.0

        if target_rtf is None:
            target_rtf = 1.0
        if not math.isfinite(target_rtf) or target_rtf <= 0:
            raise ValueError("target_rtf must be finite and positive")

        explicit_spawn_locations = spawn_locations is not None
        if spawn_locations is None:
            spawn_locations = [(0.0, 0.0, 0.0)]
        if isinstance(spawn_locations, dict):
            spawn_locations = spawn_locations.values()
    
        # save model and create data
        self.model = model
        self.data = mujoco.MjData(model)
        self.spawn_locations = [tuple(location) for location in spawn_locations]
        if explicit_spawn_locations:
            self._set_spawn_position()
        mujoco.mj_forward(self.model, self.data)
        self._respawn_lock = threading.Lock()
        self._respawn_requested = False
        # The viewer callback only changes control state, never MuJoCo data.
        self._paused = False
        self._advance_requests = deque()
        self._advance_target = None
        self._timing_reset_requested = False
        self._pre_step_skipped = False
        self._step_skipped = False
        self.viewer_fps = viewer_fps
        self.target_rtf = target_rtf

        self.base_velocity_plot = None
        if viewer and base_velocity_plot_body:
            if not callable(getattr(Handle, 'set_figures', None)):
                raise RuntimeError('Base velocity plots require a MuJoCo viewer with set_figures support')
            self.base_velocity_plot = BaseVelocityPlot(model, base_velocity_plot_body)

        # create viewer if requested
        if viewer:
            if viewer_key_callback is None:
                viewer_key_callback = self._viewer_key_callback
            if viewer_backend == "web":
                from xbot2_py_mujoco.web_viewer import WebViewerHandle
                self.viewer = WebViewerHandle(
                    model, self.data, viewer_key_callback, self,
                    port=web_port, open_browser=web_open_browser,
                )
            else:
                self.viewer = launch_passive(model, self.data, key_callback=viewer_key_callback)
                # Start with collision geoms (group 1) hidden; they can be shown from the viewer panel.
                with self.viewer.lock():
                    self.viewer.opt.geomgroup[1] = 0
        else:
            self.viewer : Handle = None

        # ros setup, urdf and srdf publishing
        if ros:
            import rclpy
            from rclpy.node import Node
            from rosgraph_msgs.msg import Clock
            from std_msgs.msg import String
            from rclpy.qos import QoSProfile, DurabilityPolicy
            rclpy.init()
            self.ros_node = Node(ros_node_name or 'simulator_wrapper_node')
            self.clock_pub = self.ros_node.create_publisher(Clock, '/clock', 1)
            if odometry:
                from xbot2_py_mujoco.odometry_ros import OdometryPublisher
                self.odometry_publisher = OdometryPublisher(self.ros_node, model)
            latching_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.urdf_pub = self.ros_node.create_publisher(String, ros_robot_description_topic, latching_qos)
            self.srdf_pub = self.ros_node.create_publisher(String, ros_robot_description_topic + '_semantic', latching_qos)
            if urdf_str:
                self.urdf_pub.publish(String(data=urdf_str))
                print(f"[Simulator] Published URDF to {ros_robot_description_topic}")
            if srdf_str:
                self.srdf_pub.publish(String(data=srdf_str))
                print(f"[Simulator] Published SRDF to {ros_robot_description_topic + '_semantic'}")
            if terrain_scanner is not None:
                from sensor_msgs.msg import PointCloud2
                from rclpy.qos import qos_profile_sensor_data
                self.terrain_scan_pub = self.ros_node.create_publisher(
                    PointCloud2, terrain_scan_topic, qos_profile_sensor_data,
                )
            if self.lidars:
                from sensor_msgs.msg import LaserScan, PointCloud2
                from rclpy.qos import qos_profile_sensor_data
                for lidar in self.lidars:
                    qos = 10 if lidar.cfg.reliable else qos_profile_sensor_data
                    self.lidar_pubs[lidar.cfg.site] = self.ros_node.create_publisher(
                        PointCloud2, lidar.cfg.topic, qos,
                    )
                    if lidar.cfg.scan_topic is not None:
                        self.lidar_scan_pubs[lidar.cfg.site] = self.ros_node.create_publisher(
                            LaserScan, lidar.cfg.scan_topic, qos,
                        )
            # Reliable, as ros_gz_bridge's and the robot's drivers: reliable subscribers
            # (e.g. FAST-LIO's IMU) get them too.
            if self.imus:
                from sensor_msgs.msg import Imu as ImuMsg
                for imu in self.imus:
                    self.imu_pubs[imu.cfg.topic] = self.ros_node.create_publisher(
                        ImuMsg, imu.cfg.topic, 10,
                    )
            if rgbd_cameras and rgbd_ros:
                from xbot2_py_mujoco.rgbd_ros import RgbdPublisher
                self.rgbd_publisher = RgbdPublisher(self.ros_node, rgbd_cameras)

        # create xbot2 bridge server
        if self._custom_bridge:
            self.xbot2_bridge = bridge_factory(self.model, self.data)
        elif enable_xbot2_bridge:
            self.xbot2_bridge = MjXbot2Bridge(
                name='mj_simulator', model=self.model, data=self.data,
                socket_path=socket_path, actuator_delay_s=actuator_delay_s,
            )
        else:
            self.xbot2_bridge = None
        # Python calls and remote requests mutate the same state, even with no socket.
        self.control = SimulationControl(self.model, self.data, self.xbot2_bridge)
        self.remote_control = (
            RemoteControlServer(self.model, self.data, remote_control_endpoint,
                                control=self.control)
            if remote_control_endpoint else None
        )

        # link poses over simple_robot_streams, imported only when requested
        self.pose_decimation = pose_decimation
        self.pose_publisher = None
        if pose_links:
            from xbot2_py_mujoco.pose_publish import BodyPosePublisher
            self.pose_publisher = BodyPosePublisher(self.model, pose_links, pose_endpoint)
            print(f"[Simulator] Publishing poses of {len(pose_links)} links on {self.pose_publisher.endpoint}")

        # variables
        self.q_init = q_init
        self.time_start = time.perf_counter()
        self._next_viewer_sync_wall = self.time_start
        self.send_state_decimation = send_state_decimation
        self.sync_interval = sync_interval
        self.rtf_print_interval = 1.0
        self.iter_counter = 0
        self.frames = 0
        self.last_sync_wall = self.time_start
        self.last_sync_sim = self.data.time
        self.last_print_wall = self.time_start
        self.last_print_sim = self.data.time
        self.last_sim_time = self.data.time

        # running flag
        self.running = True
        # The RGB-D cameras over simple_robot_streams, imported only when requested: their frames are published by
        # the rendering thread as soon as they are rendered
        on_frame = None
        if srs_cameras_endpoint is not None:
            if rgbd_cameras:
                from xbot2_py_mujoco.rgbd_srs import RgbdSrsPublisher
                self.rgbd_srs_publisher = RgbdSrsPublisher(model, rgbd_cameras, srs_cameras_endpoint,
                                                           sizes=srs_camera_sizes, names=srs_camera_names)
                on_frame = self.rgbd_srs_publisher.publish
                cameras = ', '.join(f"{name} on {endpoint}"
                                    for name, endpoint in self.rgbd_srs_publisher.endpoints.items())
                print(f"[Simulator] Publishing RGB-D cameras with srs, metadata on "
                      f"{self.rgbd_srs_publisher.metadata_endpoint}: {cameras}")
            else:
                print("[Simulator] Warning: srs cameras endpoint given, but the model has no RGB-D cameras")
        if rgbd_cameras:
            self.rgbd_manager = RgbdCameraManager(model, rgbd_cameras, on_frame=on_frame)
            self.rgbd_manager.reset()
        self._clear_velocity_plot()
        # Finish initialization before scripts can issue commands or disturbances.
        self._set_initial_position(self.data)
        mujoco.mj_forward(self.model, self.data)
        self._initial_position_initialized = True

    @property
    def elapsed_time(self):
        """Total physics time, independent of episode resets."""
        return self.physics_steps * self.model.opt.timestep

    @property
    def status_text(self):
        return self._status_text

    def set_status_text(self, text):
        """Set the small top-left status overlay; an empty string clears it."""
        if not isinstance(text, str):
            raise TypeError('status text must be a string')
        self._status_text = text

    def draw_status_text(self, frame):
        """Add the same status to an RGB video frame, leaving input pixels intact."""
        if not self._status_text:
            return frame
        import textwrap
        from PIL import Image, ImageDraw, ImageFont
        if self._status_font is None:
            self._status_font = ImageFont.load_default(size=14)
        columns = max(1, int((frame.shape[1] - 28) / self._status_font.getlength('M')))
        lines = [part for line in self._status_text.splitlines()
                 for part in (textwrap.wrap(line, width=columns) or [''])]
        text = '\n'.join(lines[:6] + (['...'] if len(lines) > 6 else []))
        image = Image.fromarray(frame).copy()
        draw = ImageDraw.Draw(image)
        box = draw.multiline_textbbox((14, 12), text, font=self._status_font, spacing=3)
        draw.rectangle((8, 8, box[2] + 6, box[3] + 6), fill=(20, 20, 20))
        draw.multiline_text((14, 12), text, font=self._status_font, fill='white', spacing=3)
        return np.asarray(image).copy()

    @staticmethod
    def _control_value(value):
        if isinstance(value, np.ndarray):
            return value.tolist()
        if isinstance(value, np.generic):
            return value.item()
        if isinstance(value, (list, tuple)):
            return [SimulatorWrapper._control_value(item) for item in value]
        if isinstance(value, dict):
            return {key: SimulatorWrapper._control_value(item) for key, item in value.items()}
        return value

    @staticmethod
    def _selectors(names):
        return [names] if isinstance(names, str) else names

    def control_request(self, request):
        """Execute any mjctl JSON command locally; raises CommandError on invalid input.

        Call control methods between physics steps on the simulation thread.
        No remote endpoint or bridge is required for model/wrench operations.
        """
        return self.control.handle_request(self._control_value(request))

    def set_contact_parameters(self, bodies, parameters=None, *, regex=False, **kwargs):
        values = dict(parameters or {})
        values.update(kwargs)
        return self.control_request({'command': 'set_contact_parameters',
                                     'bodies': self._selectors(bodies), 'parameters': values, 'regex': regex})

    def set_friction(self, bodies, values, *, regex=False):
        return self.set_contact_parameters(bodies, friction=values, regex=regex)

    def set_body_properties(self, bodies, *, mass=None, com=None, regex=False):
        properties = {}
        if mass is not None:
            properties['mass'] = mass
        if com is not None:
            properties['com'] = com
        return self.control_request({'command': 'set_body_properties', 'bodies': self._selectors(bodies),
                                     'properties': properties, 'regex': regex})

    def add_payload(self, body_name, mass, position, *, regex=False):
        return self.control_request({'command': 'add_payload', 'body': body_name,
                                     'mass': mass, 'position': position, 'regex': regex})

    def set_joint_torque_limits(self, joints, limit, *, regex=False):
        return self.control_request({'command': 'set_joint_torque_limits',
                                     'joints': self._selectors(joints), 'limit': limit, 'regex': regex})

    def set_actuator_delay(self, seconds):
        return self.control_request({'command': 'set_actuator_delay', 'delay': seconds})

    def set_velocity_feedback_noise(self, joints, stddev, *, regex=False):
        return self.control_request({'command': 'set_velocity_feedback_noise',
                                     'joints': self._selectors(joints), 'stddev': stddev, 'regex': regex})

    def set_body_pose(self, body_name, position, quaternion=(1., 0., 0., 0.),
                      linear_velocity=(0., 0., 0.), angular_velocity=(0., 0., 0.)):
        """Place a body moved by a single free joint at a world pose (quaternion w, x, y, z), with world-frame
        linear (m/s) and angular (rad/s) velocities. Joint positions, controls and time are unchanged."""
        return self.control_request({'command': 'set_body_pose', 'body': body_name, 'position': position,
                                     'quaternion': quaternion, 'linear_velocity': linear_velocity,
                                     'angular_velocity': angular_velocity})

    def restore(self):
        """Restore mjctl-managed startup properties and clear applied forces, preserving state."""
        return self.control_request({'command': 'restore'})

    def apply_wrench(self, body_name, force=(0., 0., 0.), torque=(0., 0., 0.), *,
                     frame='global', duration=None, regex=False):
        """Apply a COM wrench (N, Nm), in global/world or local/body axes.

        Without duration, replaces a persistent wrench on each selected body.
        With duration in simulation seconds, adds a timed wrench; overlaps sum.
        Persistent and timed wrenches share one manager with mjctl requests.
        """
        return self.control.apply_wrench(body_name, self._control_value(force), self._control_value(torque),
                                         frame=frame, duration=self._control_value(duration), regex=regex)

    def clear_wrenches(self, body_name=None):
        self.control.clear_wrenches(body_name)
        if body_name is None:
            self.data.xfrc_applied[:] = 0

    @property
    def rgbd_frames(self):
        """Independent copies of the latest RGB-D frames, keyed by camera name."""
        manager = getattr(self, 'rgbd_manager', None)
        return manager.latest_frames if manager is not None else {}

    def _poll_rgbd(self):
        manager = getattr(self, 'rgbd_manager', None)
        if manager is not None:
            for frame in manager.poll():
                if self.rgbd_publisher is not None:
                    self.rgbd_publisher.publish(frame)

    @property
    def paused(self) -> bool:
        """Whether continuous simulation updates are paused (including advances)."""
        with self._respawn_lock:
            return self._paused

    def set_paused(self, paused: bool = True):
        """Pause or resume; safe to call from a viewer callback or another thread."""
        with self._respawn_lock:
            if self._paused == paused:
                return
            self._paused = bool(paused)
            self._advance_requests.clear()
            self._advance_target = None
            self._timing_reset_requested = True
            if self._paused:
                self._respawn_requested = False

    def advance(self, duration_s: float = 0.1):
        """Queue a positive simulation-time advance while paused; otherwise ignore it."""
        if not math.isfinite(duration_s) or duration_s <= 0:
            raise ValueError("duration_s must be finite and positive")
        with self._respawn_lock:
            if self._paused:
                self._advance_requests.append(duration_s)

    def set_target_rtf(self, target_rtf: float):
        """Set a positive target RTF and rebase pacing on the simulation thread."""
        if not math.isfinite(target_rtf) or target_rtf <= 0:
            raise ValueError("target_rtf must be finite and positive")
        with self._respawn_lock:
            if self.target_rtf != target_rtf:
                self.target_rtf = target_rtf
                self._timing_reset_requested = True

    def _viewer_key_callback(self, key):
        if key == ord(' '):
            self.set_paused(not self.paused)
        elif key == 262:  # GLFW_KEY_RIGHT, as passed by MuJoCo's viewer
            self.advance(duration_s=0.01666)  # ~1 frame at 60Hz
        elif key in (ord('+'), ord('='), 334, ord('-'), 333):
            # GLFW reports the main '+' key as EQUAL; 334/333 are keypad +/-.
            delta = -0.1 if key in (ord('-'), 333) else 0.1
            self.set_target_rtf(max(0.1, round(self.target_rtf + delta, 10)))
            print(f"[Simulator] Target RTF: {self.target_rtf:g}")
        elif key in (ord('r'), ord('R')):
            with self._respawn_lock:
                if not self._paused:
                    self._respawn_requested = True

    def _handle_respawn_request(self):
        with self._respawn_lock:
            if self._paused or not self._respawn_requested:
                return
            self._respawn_requested = False
        self._respawn()

    def _reset_timing(self):
        """Rebase pacing on the simulation thread, excluding time spent idle."""
        now = time.perf_counter()
        self.time_start = now
        self.frames = 0
        self._next_viewer_sync_wall = now
        self.last_sync_wall = self.last_print_wall = now
        self.last_sync_sim = self.last_print_sim = self.data.time

    def _can_update(self, start_advance=False):
        with self._respawn_lock:
            if (self._paused and start_advance and self._advance_target is None
                    and self._advance_requests):
                self._advance_target = self.data.time + self._advance_requests.popleft()
            enabled = not self._paused or self._advance_target is not None
            reset_timing = enabled and self._timing_reset_requested
            if reset_timing:
                self._timing_reset_requested = False
        if reset_timing:
            self._reset_timing()
        return enabled

    def _sync_viewer(self, idle=False):
        """Keep the viewer interactive even when no simulation updates are allowed."""
        self._poll_rgbd()
        period = 1.0 / max(1, self.viewer_fps)
        now = time.perf_counter()
        if idle:
            delay = max(0.0, self._next_viewer_sync_wall - now) if self.viewer else period
            if delay:
                time.sleep(delay)
            now = time.perf_counter()
        if self.viewer is None:
            return
        if not self.viewer.is_running():
            self.running = False
            return
        if now >= self._next_viewer_sync_wall:
            if self.control is not None or self.terrain_scanner is not None:
                with self.viewer.lock():
                    self._update_visuals(self.viewer.user_scn)
            if self.base_velocity_plot is not None:
                self.base_velocity_plot.sample(self.data)
                self.viewer.set_figures(self.base_velocity_plot.overlays(self.viewer.viewport))
            if self._status_text or self._status_text_was_visible:
                if not callable(getattr(self.viewer, 'set_texts', None)):
                    raise RuntimeError('Status overlays require a MuJoCo viewer with set_texts support')
                self.viewer.set_texts([(mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                       self._status_text, '')] if self._status_text else [])
                self._status_text_was_visible = bool(self._status_text)
            self.viewer.sync(state_only=True)
            self.frames += 1
            self._next_viewer_sync_wall = now + period
        if not self.viewer.is_running():
            self.running = False

    def _respawn(self):
        if getattr(self, 'control', None) is not None:
            self.clear_wrenches()
        elif getattr(self, 'remote_control', None) is not None:
            self.remote_control.clear_wrenches()
        if not self._set_spawn_position():
            return
        if getattr(self, 'rgbd_manager', None) is not None:
            self.rgbd_manager.reset()
        self._set_initial_position(self.data)
        mujoco.mj_forward(self.model, self.data)
        self._clear_velocity_plot()

    def _set_spawn_position(self):
        """Apply a configured world pose at startup or on respawn."""
        free_joints = np.flatnonzero(
            self.model.jnt_type == mujoco.mjtJoint.mjJNT_FREE
        )
        if not len(free_joints):
            print("[Simulator] Warning: No free joint found in the model, cannot set spawn position.")
            return False
        joint_id = int(free_joints[0])
        qpos_start = self.model.jnt_qposadr[joint_id]
        dof_start = self.model.jnt_dofadr[joint_id]
        x, y, z = random.choice(self.spawn_locations)
        print(f"[Simulator] Setting spawn position to ({x}, {y}, {z}).")
        self.data.qpos[qpos_start:qpos_start + 3] = (x, y, z)
        self.data.qpos[qpos_start + 3:qpos_start + 7] = (1.0, 0.0, 0.0, 0.0)
        self.data.qvel[dof_start:dof_start + 6] = 0.0
        return True

    def _clear_velocity_plot(self):
        plot = getattr(self, "base_velocity_plot", None)
        if plot is not None:
            plot.clear()

    def _catch_interrupt(fn):
        """Decorator: catch KeyboardInterrupt, set running=False and close viewer."""
        @functools.wraps(fn)
        def wrapper(self, *args, **kwargs):
            try:
                return fn(self, *args, **kwargs)
            except KeyboardInterrupt:
                self.running = False
                if self.viewer is not None:
                    self.viewer.close()
        return wrapper

    @_catch_interrupt
    def pre_step(self):
        self._pre_step_skipped = not self._can_update(start_advance=True)
        if self._pre_step_skipped:
            return
        self._handle_respawn_request()

        # set initial position if sim time is 0 (first step or after reset)
        if self.data.time == 0.0 and (not self._initial_position_initialized or self.last_sim_time > 0):
            if getattr(self, 'rgbd_manager', None) is not None:
                self.rgbd_manager.reset()
            self._clear_velocity_plot()
            self._set_initial_position(self.data)
            if not self._custom_bridge:
                self.data.time = self.last_sim_time
            self.last_sync_sim = self.data.time

        # One shared manager applies local and remote mutations before sensing.
        if self.remote_control is not None:
            self.remote_control.process_requests()
        self.control.apply_wrenches()
        if self.xbot2_bridge is not None:
            self.xbot2_bridge.receive()

    
    @_catch_interrupt
    def step(self):
        # If a key arrives between phases, wait for the next complete cycle so
        # an advance cannot start with physics but without bridge receive.
        self._step_skipped = self._pre_step_skipped or not self._can_update(start_advance=True)
        if self._step_skipped:
            return

        # step simulation
        mujoco.mj_step(self.model, self.data)
        self.physics_steps += 1

    @_catch_interrupt
    def post_step(self):
        if self._pre_step_skipped or self._step_skipped or not self._can_update():
            self._sync_viewer(idle=True)
            return

        # save last sim time
        self.last_sim_time = self.data.time
        if self.clock_pub is not None:
            from builtin_interfaces.msg import Time
            from rosgraph_msgs.msg import Clock
            seconds, nanoseconds = divmod(round(self.data.time * 1e9), 1_000_000_000)
            self.clock_pub.publish(Clock(clock=Time(sec=seconds, nanosec=nanoseconds)))

        if self.rgbd_manager is not None:
            self.rgbd_manager.submit(self.data)

        for lidar in self.lidars:
            scan = lidar.step(self.data)
            if scan is not None:
                self.lidar_scans[lidar.cfg.site] = scan
                publisher = self.lidar_pubs.get(lidar.cfg.site)
                if publisher is not None:
                    from xbot2_py_mujoco.lidar_ros import pointcloud_from_scan
                    publisher.publish(pointcloud_from_scan(scan, lidar.cfg.frame_id))
                scan_publisher = self.lidar_scan_pubs.get(lidar.cfg.site)
                if scan_publisher is not None:
                    from xbot2_py_mujoco.lidar_ros import laserscan_from_scan
                    scan_publisher.publish(laserscan_from_scan(scan, lidar.cfg))
        for imu in self.imus:
            sample = imu.step(self.data)
            if sample is not None:
                self.imu_samples[imu.cfg.topic] = sample
                publisher = self.imu_pubs.get(imu.cfg.topic)
                if publisher is not None:
                    from xbot2_py_mujoco.imu_ros import imu_message
                    publisher.publish(imu_message(sample, imu.cfg))

        # send state to bridge at specified decimation
        self.iter_counter += 1
        if (self.terrain_scanner is not None
                and self.iter_counter % self.terrain_scan_decimation == 0):
            self.terrain_scan = self.terrain_scanner.scan(self.data)
            if self.terrain_scan_pub is not None:
                from xbot2_py_mujoco.terrain_scan_ros import pointcloud_from_scan
                frame_id = self.model.body(self.terrain_scanner.body_id).name
                self.terrain_scan_pub.publish(pointcloud_from_scan(self.terrain_scan, frame_id))
        if (self.pose_publisher is not None
                and self.iter_counter % self.pose_decimation == 0):
            self.pose_publisher.publish(self.data)
        if self.iter_counter % self.send_state_decimation == 0:
            if self.xbot2_bridge is not None:
                self.xbot2_bridge.send_state()
            if self.odometry_publisher is not None:
                self.odometry_publisher.publish(self.data)

        # sync viewer at given fps
        self._sync_viewer()

        # Sleep until the wall time at which the current sim time is due. The
        # next sync point is that due time, so sleep overshoot is recovered,
        # but a simulation that fell behind recovers at most MAX_PACING_LAG.
        now = time.perf_counter()
        if self.enable_pacing and now - self.last_sync_wall >= self.sync_interval:
            due = (self.last_sync_wall +
                   (self.data.time - self.last_sync_sim) / self.target_rtf)
            if due > now:
                time.sleep(due - now)
            self.last_sync_wall = max(due, time.perf_counter() - self.MAX_PACING_LAG)
            self.last_sync_sim = self.data.time

        # print RTF at specified interval
        now = time.perf_counter()

        if now - self.last_print_wall >= self.rtf_print_interval:
            wall_delta = now - self.last_print_wall
            sim_delta = self.data.time - self.last_print_sim
            rtf = sim_delta / wall_delta if wall_delta > 0 else 0.0
            print(f'RTF: {rtf:.3f} (target {self.target_rtf:g})')
            self.last_print_wall = now
            self.last_print_sim = self.data.time
            
            
        # Finish an advance only after all normal post-step updates and pacing.
        with self._respawn_lock:
            if (self._advance_target is not None
                    and self.data.time >= self._advance_target - 1e-12):
                self._advance_target = None
                if not self._advance_requests:
                    self._timing_reset_requested = True

    def _update_visuals(self, scene: mujoco.MjvScene):
        """Rebuild all simulator overlays while holding the viewer lock."""
        scene.ngeom = 0
        control = getattr(self, 'control', self.remote_control)
        if control is not None:
            control.update_visuals(scene)
        if self.terrain_scan_visualization and self.terrain_scan is not None:
            self.terrain_scan.add_visuals(scene)

    def run(self):
        self.pre_step()
        self.step()
        self.post_step()

    def close(self):
        self.clear_wrenches()
        if getattr(self, 'rgbd_manager', None) is not None:
            self.rgbd_manager.close()
        # after the rendering thread, which publishes on it, has stopped
        if getattr(self, 'rgbd_srs_publisher', None) is not None:
            self.rgbd_srs_publisher.close()
        if self.remote_control is not None:
            self.remote_control.close()
        if getattr(self, 'pose_publisher', None) is not None:
            self.pose_publisher.close()
        if self.viewer is not None:
            self.viewer.close()
        if self.xbot2_bridge is not None:
            self.xbot2_bridge.close()


    def _set_initial_position(self, data: mujoco.MjData):
        for joint, q in self.q_init.items():
            try:
                data.joint(joint).qpos = q
                actuator = self.model.actuator(joint)
                if actuator.dyntype[0] != mujoco.mjtDyn.mjDYN_INTEGRATOR:
                    data.actuator(joint).ctrl = q
            except KeyError as e:
                print(f"[Simulator] Warning: joint '{joint}' not found in model, cannot set initial position.")
        if getattr(self, 'control', None) is not None:
            self.clear_wrenches()
        bridge = getattr(self, 'xbot2_bridge', None)
        reset = getattr(bridge, 'reset', None)
        if reset is not None:
            reset()
            return
        reset_integrators = getattr(bridge,
                                    'reset_velocity_integrators', None)
        if reset_integrators is not None:
            reset_integrators()
