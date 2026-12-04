from xbot2_py_bridge.bridge_server import BridgeServer, RobotCommand, JointCommand, RobotState, JointState, ImuState
from collections import deque
from dataclasses import dataclass
import math
import mujoco
import numpy as np
import time, struct


@dataclass(frozen=True)
class _PendingCommand:
    deadline: float
    q: tuple[float, ...]
    dq: tuple[float, ...]
    tau: tuple[float, ...]
    k: tuple[float, ...]
    d: tuple[float, ...]

try:
    from pyxbot2_diagnostics.stats_accumulator import StatAccumulator
    from pyxbot2_diagnostics.publisher import DiagPublisher
except ImportError:
    # dummy diagnostics if pyxbot2_diagnostics is not available
    class StatAccumulator:
        def update(self, value):
            pass

    class DiagPublisher:
        def __init__(self, *args, **kwargs):
            pass
        def publish_stats(self, *args, **kwargs):
            pass


class MjXbot2Bridge:

    def __init__(self, name: str, model: mujoco.MjModel, data: mujoco.MjData,
                 socket_path: str = None, actuator_delay_s: float = 0.0, server=None):
        """Bridge a MuJoCo model to an XBot2 controller.

        Parameters
        ----------
        name : str
            Name used to create the BridgeServer. Unused if server is given.
        model : mujoco.MjModel
            MuJoCo model to bridge.
        data : mujoco.MjData
            MuJoCo data associated with model.
        socket_path : str, optional
            Socket path used to create the BridgeServer. Unused if server is given.
        actuator_delay_s : float
            Delay applied to the actuator commands, in seconds.
        server : optional
            Server to be used in place of the default BridgeServer. It must implement what BridgeServer offers:
            receive(), which tells whether a new command is available; command.joints (q, dq, tau, k and d, one value
            per joint in the order of joint_names); command.stamp_rx_feedback (0 when unknown); send_state(state);
            close().
        """

        self.set_actuator_delay(actuator_delay_s)
        self.initial_actuator_delay_s = self.actuator_delay_s
        self._pending_commands = deque()

        # save model and data
        self.model = model
        self.data = data

        # discover joints and imus from model
        self.joint_names = self._discover_joints(model)
        self.imu_map, self.imu_names = self._discover_imus(model)
        self._joint_name_to_index = {name: i for i, name in enumerate(self.joint_names)}
        self.velocity_feedback_noise_std = np.zeros(len(self.joint_names))
        self._noise_rng = np.random.default_rng()

        # helper to get joint/actuator handles, returns None if not found
        def _or_none(fn, *args):
            try:
                return fn(*args)
            except Exception as e:
                return None

        # save joint handles for quick access
        self.joint_handles = [self.data.joint(jn) for jn in self.joint_names]
        self.act_handles = [_or_none(self.data.actuator, jn) for jn in self.joint_names]
        self.model_act_handles = [_or_none(self.model.actuator, jn) for jn in self.joint_names]
        self.velocity_integral = [
            a is not None and a.dyntype[0] == mujoco.mjtDyn.mjDYN_INTEGRATOR
            for a in self.model_act_handles
        ]

        # Indices into the model and data arrays, so that send_state() and apply_due_commands() read and write all
        # joints with a few array operations: going through the handles above takes a call per joint and field.
        joint_ids = np.array([self.model.joint(jn).id for jn in self.joint_names], dtype=int)
        self._qpos_adr = self.model.jnt_qposadr[joint_ids]
        self._dof_adr = self.model.jnt_dofadr[joint_ids]
        self._actuated = np.array([a is not None for a in self.model_act_handles], dtype=bool)
        act_ids = np.array([a.id if a is not None else -1 for a in self.model_act_handles], dtype=int)
        # the joints that have an actuator: all of them (as a slice, which indexes without copying), or a mask
        self._actuated_joints = slice(None) if self._actuated.all() else self._actuated
        self._act_ids = act_ids[self._actuated_joints]
        self._velocity_integral = np.array(self.velocity_integral, dtype=bool)
        # joints whose qref is the last commanded one rather than their actuator's control
        self._qref_from_command = self._velocity_integral | ~self._actuated

        # save last received command
        self.qref = [float(j.qpos[0]) if self.velocity_integral[i] else float(a.ctrl[0])
                     for i, (j, a) in enumerate(zip(self.joint_handles, self.act_handles))]
        self.vref = [0.0] * len(self.joint_names)
        self.tauref = [0.0] * len(self.joint_names)
        self.reset_velocity_integrators()

        # create bridge server
        self.bridge_server = (server if server is not None
                              else BridgeServer(name, socket_path, self.joint_names, self.imu_names))

        # diagnostics
        self._last_stamp_us = 0.
        self._last_stamp_rx_feedback = 0
        self._rtt_acc = StatAccumulator()
        self._diag_pub = DiagPublisher(node_name='joint_mj/rtt', hw_id='xbot2_mujoco', throttle_publish_interval_sec=1.0)

    def _encode_timestamp(self, link_pos: float, stamp_us: int) -> float:
        """Patch 20 LSBs of link_pos with current monotonic microseconds."""
        bits = struct.unpack('<Q', struct.pack('<d', link_pos))[0]
        bits = (bits & ~0xFFFFF) | stamp_us
        return struct.unpack('<d', struct.pack('<Q', bits))[0]

    def _decode_comm_delay_us(self, link_pos: float, now: float) -> tuple[int, int]:
        """Extract hidden microsecond timestamp from 20 LSBs of link_pos and return comm delay in µs."""
        bits = struct.unpack('<Q', struct.pack('<d', link_pos))[0]
        stamp_us = bits & 0xFFFFF
        now_us = int(now * 1e6) & 0xFFFFF
        delay_us = (now_us - stamp_us) & 0xFFFFF
        if delay_us > (1 << 19):
            delay_us -= (1 << 20)  # signed wraparound correction
        return delay_us, stamp_us

    def _per_joint(self, per_actuator: np.ndarray) -> np.ndarray:
        """The value of each joint's actuator in per_actuator, and 0 for a joint without one."""
        if isinstance(self._actuated_joints, slice):
            return per_actuator[self._act_ids]
        values = np.zeros(len(self.joint_names))
        values[self._actuated_joints] = per_actuator[self._act_ids]
        return values

    def send_state(self):
        # A joint without an actuator reports k = d = 0 and its last commanded qref
        velocity = self.data.qvel[self._dof_adr]
        noisy = self.velocity_feedback_noise_std > 0
        if noisy.any():
            velocity[noisy] += self._noise_rng.normal(
                0.0, self.velocity_feedback_noise_std[noisy]
            )

        joint_state = JointState(
            q=self.data.qpos[self._qpos_adr],
            dq=velocity,
            tau=self.data.qfrc_smooth[self._dof_adr],
            k=self._per_joint(self.model.actuator_gainprm[:, 0]),
            d=self._per_joint(-self.model.actuator_biasprm[:, 2]),
            qref=np.where(self._qref_from_command, self.qref, self._per_joint(self.data.ctrl)),
            vref=self.vref,
            tauref=self.tauref
        )

        robot_state = RobotState(
            time=self.data.time,
            joints=joint_state,
            imus={n : self._get_imu_state(n) for n in self.imu_names}
        )

        self.bridge_server.send_state(robot_state)

    def receive(self):

        cmd = self.bridge_server.receive()

        if not cmd:
            self.apply_due_commands()
            return False

        if isinstance(cmd, bool):
            # Shared-memory mode: receive() only reports whether a fresh command
            # exists; the command arrays are exposed as zero-copy NumPy views.
            joint_cmd = self.bridge_server.command.joints
        else:
            # Legacy JSON mode: receive() returns a RobotCommand dataclass.
            joint_cmd: JointCommand = cmd.joint_command

        # Diagnostics: stamp_rx_feedback is the rx timestamp that the command
        # was computed from. Compare it with current sim time to estimate the
        # feedback-to-command roundtrip delay without perturbing joint values.
        stamp_rx_feedback = int(self.bridge_server.command.stamp_rx_feedback)
        if stamp_rx_feedback != 0:
            if stamp_rx_feedback != self._last_stamp_rx_feedback:
                self._last_stamp_rx_feedback = stamp_rx_feedback
                now_ns = int(self.data.time * 1e9)
                delay_us = (now_ns - stamp_rx_feedback) / 1e3
                self._rtt_acc.update(delay_us)
                self._diag_pub.publish_stats('rtt', self._rtt_acc)


        # Copy every field: shared-memory arrays are overwritten by later receives.
        self._pending_commands.append(_PendingCommand(
            deadline=float(self.data.time) + self.actuator_delay_s,
            q=tuple(float(value) for value in joint_cmd.q),
            dq=tuple(float(value) for value in joint_cmd.dq),
            tau=tuple(float(value) for value in joint_cmd.tau),
            k=tuple(float(value) for value in joint_cmd.k),
            d=tuple(float(value) for value in joint_cmd.d),
        ))
        self.apply_due_commands()
        return True

    def set_actuator_delay(self, seconds: float) -> float:
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
            raise ValueError("actuator delay must be finite and non-negative")
        seconds = float(seconds)
        if not math.isfinite(seconds) or seconds < 0:
            raise ValueError("actuator delay must be finite and non-negative")
        self.actuator_delay_s = seconds
        return seconds

    def set_velocity_feedback_noise(self, joint_names: list[str], stddev: float) -> None:
        """Set per-joint Gaussian velocity feedback noise in joint units/s."""
        if isinstance(stddev, bool) or not isinstance(stddev, (int, float)) \
                or not math.isfinite(stddev) or stddev < 0:
            raise ValueError("velocity feedback noise stddev must be finite and non-negative")
        indices = [self._joint_name_to_index[name] for name in joint_names]
        self.velocity_feedback_noise_std[indices] = stddev

    def reset_velocity_feedback_noise(self) -> None:
        self.velocity_feedback_noise_std[:] = 0.0

    def reset_velocity_integrators(self):
        """Align integrated velocity targets with the current joint positions."""
        for i, (joint, act, model_act, is_integral) in enumerate(zip(
                self.joint_handles, self.act_handles, self.model_act_handles,
                self.velocity_integral)):
            if is_integral:
                self.data.act[int(model_act.actadr[0])] = joint.qpos[0]
                act.ctrl = 0.0
                self.qref[i] = float(joint.qpos[0])

    def apply_due_commands(self) -> bool:
        # Deadlines can be out of order after a live delay change. Never apply
        # an older command after a newer one has already reached the actuators.
        newest_due = None
        for index, command in enumerate(self._pending_commands):
            if command.deadline <= float(self.data.time) + 1e-12:
                newest_due = index
        if newest_due is None:
            return False
        command = self._pending_commands[newest_due]
        for _ in range(newest_due + 1):
            self._pending_commands.popleft()

        self.qref = list(command.q)
        self.vref = command.dq
        self.tauref = command.tau
        
        # Only the joints that have an actuator
        joints = self._actuated_joints
        q = np.array(command.q)[joints]
        dq = np.array(command.dq)[joints]
        tau = np.array(command.tau)[joints]
        k = np.array(command.k)[joints]
        d = np.array(command.d)[joints]

        # A position actuator takes qref; intvelocity integrates the velocity
        # reference internally, so its control is vref.
        self.data.ctrl[self._act_ids] = np.where(self._velocity_integral[joints], dq, q)

        # Position: tau = tau_ff + k*(qref-q) + d*(vref-v).
        # Intvelocity: tau = tau_ff + k*integral(vref-v) + d*(vref-v),
        # provided its activation was initialized to the joint position.
        # Both use the same affine gain/bias parameters; only ctrl differs.
        self.model.actuator_biasprm[self._act_ids, 0] = d*dq + tau  # feedforward
        self.model.actuator_biasprm[self._act_ids, 1] = -k
        self.model.actuator_biasprm[self._act_ids, 2] = -d
        self.model.actuator_gainprm[self._act_ids, 0] = k

        return True

    def close(self):
        """Release bridge and diagnostics transports before interpreter shutdown."""
        if self._diag_pub is not None:
            close = getattr(self._diag_pub, 'close', None)
            if close is not None:
                close()
            self._diag_pub = None
        if self.bridge_server is not None:
            self.bridge_server.close()
            self.bridge_server = None

    def _get_imu_state(self, imu_name: str) -> ImuState:
        imu_ids = self.imu_map[imu_name]
        gyro_id = imu_ids['gyro_id']
        acc_id = imu_ids['acc_id']
        site_id = imu_ids['site_id']

        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, self.data.site_xmat[site_id])
        quat_w = quat[[1, 2, 3, 0]]  # wxyz to xyzw
        lin_acc_b = self.data.sensordata[acc_id*3:(acc_id+1)*3]
        ang_vel_b = self.data.sensordata[gyro_id*3:(gyro_id+1)*3]

        return ImuState(quat_w=quat_w, lin_acc_b=lin_acc_b, ang_vel_b=ang_vel_b)

    @staticmethod
    def _discover_joints(model: mujoco.MjModel) -> list:
        # Tuple membership invokes enum.__eq__(numpy_scalar), which returns
        # False in MuJoCo 3.15 even for matching values. Compare plain integers.
        scalar_types = (int(mujoco.mjtJoint.mjJNT_HINGE),
                        int(mujoco.mjtJoint.mjJNT_SLIDE))
        return [model.joint(jnt).name for jnt in range(model.njnt)
                if int(model.jnt_type[jnt]) in scalar_types]

    @staticmethod
    def _discover_imus(model: mujoco.MjModel) -> tuple:
        site_imu_map = {}
        for i in range(model.nsensor):
            if model.sensor_objtype[i] != mujoco.mjtObj.mjOBJ_SITE:
                continue
            site_id = model.sensor_objid[i]
            site_name = model.site(site_id).name
            if model.sensor_type[i] == mujoco.mjtSensor.mjSENS_GYRO:
                site_imu_map.setdefault(site_name, {})['gyro_id'] = i
                site_imu_map[site_name]['site_id'] = site_id
            elif model.sensor_type[i] == mujoco.mjtSensor.mjSENS_ACCELEROMETER:
                site_imu_map.setdefault(site_name, {})['acc_id'] = i
                site_imu_map[site_name]['site_id'] = site_id
        imu_map = {name: ids for name, ids in site_imu_map.items()
                   if 'gyro_id' in ids and 'acc_id' in ids}
        return imu_map, list(imu_map.keys())
