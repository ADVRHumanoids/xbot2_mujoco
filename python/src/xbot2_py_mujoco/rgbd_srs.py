"""Publishing the RGB-D cameras with simple_robot_streams (srs): no ROS, and no work in the simulation loop, as the
frames are published by the rendering thread."""
from __future__ import annotations

import re

from xbot2_py_mujoco.rgbd import RgbdCameraCfg, camera_intrinsics, render_resolution

try:
    from simple_robot_streams.cameras import CameraPublisher, Intrinsics, PublishConfig, SourceCamera, SourceFrame
except ImportError as e:
    raise ImportError("publishing the RGB-D cameras with srs needs the simple_robot_streams package "
                      "(uv pip install git+https://github.com/c-rizz/simple_robot_streams)") from e

_ENDPOINT = re.compile(r'tcp://(.+):(\d+|\*)')


class RgbdSrsPublisher:
    """Publishes the frames of the RGB-D cameras with an srs CameraPublisher: the metadata on metadata_endpoint
    (tcp://HOST:PORT), the cameras on the following ports, in the order of configs ("*" for PORT picks free ports).

    publish() is meant as the RgbdCameraManager's on_frame, so that it runs in the rendering thread: it must be called
    from one thread only."""

    def __init__(self, model, configs: list[RgbdCameraCfg], metadata_endpoint: str,
                 sizes: dict[str | None, tuple[int, int]] | None = None, names: dict[str, str] | None = None):
        """sizes maps a camera to the (height, width) it is published at, and None to the size of the cameras that
        have none of their own; a camera without either is published at its render resolution. names maps a camera
        to the name it is published with (default: its own)."""
        match = _ENDPOINT.fullmatch(metadata_endpoint)
        if match is None:
            raise ValueError(f"the srs cameras endpoint must be tcp://HOST:PORT, got {metadata_endpoint!r}")
        host, port = match.group(1), match.group(2)
        cameras = [cfg.camera for cfg in configs]
        sizes = dict(sizes or {})
        names = dict(names or {})
        for what, given in (('size', [c for c in sizes if c is not None]), ('name', list(names))):
            unknown = sorted(set(given) - set(cameras))
            if unknown:
                raise ValueError(f"srs camera {what} given for {unknown}, which are not RGB-D cameras: {cameras}")
        self._names = {camera: names.get(camera, camera) for camera in cameras}
        if len(set(self._names.values())) != len(cameras):
            raise ValueError(f"two RGB-D cameras would be published with the same srs name: {self._names}")
        published = {}
        for i, camera in enumerate(cameras):
            width, height = render_resolution(model, model.camera(camera).id)
            k = camera_intrinsics(model, camera)
            source = SourceCamera(height=height, width=width,
                                  intrinsics=Intrinsics(fx=float(k[0, 0]), fy=float(k[1, 1]),
                                                        cx=float(k[0, 2]), cy=float(k[1, 2])),
                                  has_rgb=True, has_depth=True)
            camera_port = port if port == '*' else int(port) + 1 + i
            config = PublishConfig(endpoint=f"tcp://{host}:{camera_port}", out_hw=sizes.get(camera, sizes.get(None)))
            published[self._names[camera]] = (source, config)
        self._publisher = CameraPublisher.for_cameras(published, metadata_endpoint)
        self.metadata_endpoint = self._publisher.metadata_endpoint
        self.endpoints = dict(self._publisher.endpoints)
        """Actual endpoint of each camera, by published name."""

    def publish(self, frame, wall_time: float):
        """Publish a rendered RgbdFrame, taken from the simulation at wall_time (time.time()); its capture time as
        the source stamps it is the simulation time."""
        self._publisher.publish(SourceFrame(self._names[frame.camera], t_wall_capture=wall_time, rgb=frame.rgb,
                                            depth=frame.depth, t_src_capture=frame.time))

    def close(self):
        self._publisher.close()
