"""Publishing the poses of MuJoCo bodies with simple_robot_streams, each relative to a reference body."""
from __future__ import annotations

import mujoco
import numpy as np

try:
    from simple_robot_streams.poses import PosePublisher
except ImportError as e:
    raise ImportError("publishing link poses needs the simple_robot_streams package "
                      "(uv pip install git+https://github.com/c-rizz/simple_robot_streams)") from e


class BodyPosePublisher:
    """Publishes the pose of bodies, each relative to its own reference body ("world" is the world frame)."""

    def __init__(self, model: mujoco.MjModel, links: dict[str, str], endpoint: str):
        """links maps each body to the body its pose is expressed in. endpoint is the address the publisher binds
        to, e.g. "tcp://*:5800"."""
        if not links:
            raise ValueError("no links to publish")
        self._pairs = [(self._body_id(model, link), self._body_id(model, frame)) for link, frame in links.items()]
        # mj_step leaves in data the kinematics of the state it started from: publish() recomputes them for the
        # current state here, without touching the simulator's data
        self._model = model
        self._data = mujoco.MjData(model)
        # buffers of poses(), which runs at every published step: MuJoCo's pose functions on them take a few
        # microseconds per link, where numpy operations on such small arrays take several each
        self._ref_inv_pos = np.empty(3)
        self._ref_inv_quat = np.empty(4)
        self._pos = np.empty(3)
        self._quat = np.empty(4)
        self._poses = np.empty((len(self._pairs), 7))
        self.publisher = PosePublisher(links, endpoint)
        self.endpoint = self.publisher.endpoint

    @staticmethod
    def _body_id(model: mujoco.MjModel, name: str) -> int:
        body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
        if body_id < 0:
            raise ValueError(f"pose link or frame '{name}' is not a body of the model")
        return body_id

    def poses(self, data: mujoco.MjData) -> np.ndarray:
        """(n_links, 7) x, y, z, qx, qy, qz, qw of each link in its reference body, from the kinematics in data."""
        for i, (body_id, ref_id) in enumerate(self._pairs):
            mujoco.mju_negPose(self._ref_inv_pos, self._ref_inv_quat, data.xpos[ref_id], data.xquat[ref_id])
            mujoco.mju_mulPose(self._pos, self._quat, self._ref_inv_pos, self._ref_inv_quat,
                               data.xpos[body_id], data.xquat[body_id])
            self._poses[i, :3] = self._pos
            self._poses[i, 3:6] = self._quat[1:]  # MuJoCo's quaternions are w, x, y, z
            self._poses[i, 6] = self._quat[0]
        return self._poses.copy()

    def publish(self, data: mujoco.MjData):
        """Publish the poses of the current state of data (its qpos and mocap bodies), stamped with data.time."""
        self._data.qpos[:] = data.qpos
        self._data.mocap_pos[:] = data.mocap_pos
        self._data.mocap_quat[:] = data.mocap_quat
        mujoco.mj_kinematics(self._model, self._data)
        self.publisher.publish(self.poses(self._data), data.time)

    def close(self):
        self.publisher.close()
