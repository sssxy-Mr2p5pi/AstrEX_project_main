"""Synchronized MuJoCo RGB and metric optical-Z capture."""

import time

import mujoco
import numpy as np


CAMERAS = ("base", "wrist", "third")
# Both MuJoCo and USD cameras use +X right, +Y up, -Z forward.
GL_FROM_OPTICAL = np.diag([1., -1., -1.])


def _pose(position, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = position
    return matrix


class CameraRig:
    """Create offscreen renderers on first use; capture never steps the simulation."""

    def __init__(self, model):
        self.model = model
        self._renderers = {}

    def capture(self, data, camera="base", *, frame_id=0, source_epoch="", depth=False):
        if camera not in CAMERAS:
            raise ValueError(f"unknown camera {camera!r}; choose from {CAMERAS}")
        if depth and camera != "base":
            raise ValueError("the Isaac rig provides depth on the base camera only")
        cam_id = self.model.camera(camera).id
        width, height = map(int, self.model.cam_resolution[cam_id])
        if (width, height) not in self._renderers:
            self._renderers[width, height] = mujoco.Renderer(self.model, height=height, width=width)
        renderer = self._renderers[width, height]
        renderer.update_scene(data, camera=cam_id)
        rgb = renderer.render().copy()
        # The source rig uses a centered pinhole and square pixels.
        focal_px = 0.5 * height / np.tan(np.deg2rad(self.model.cam_fovy[cam_id]) / 2)
        K = np.array([[focal_px, 0., width / 2], [0., focal_px, height / 2], [0., 0., 1.]])
        world_from_optical = _pose(data.cam_xpos[cam_id],
                                   data.cam_xmat[cam_id].reshape(3, 3) @ GL_FROM_OPTICAL)
        base = data.body("base_link")
        world_from_base = _pose(base.xpos, base.xmat.reshape(3, 3))
        stamp_ns = round(data.time * 1e9)
        packet = {
            "rgb": rgb, "K": K, "world_from_optical": world_from_optical,
            "base_from_optical": np.linalg.solve(world_from_base, world_from_optical),
            "sim_time": float(data.time), "stamp_ns": stamp_ns,
            "camera": camera, "origin": "sim_mujoco",
            "frame_id": int(frame_id), "source_epoch": str(source_epoch),
        }
        if depth:
            # Renderer.render() returns linear axial distance in model units, not a GL buffer.
            renderer.enable_depth_rendering()
            try:
                z = renderer.render().astype(np.float32, copy=True)
            finally:
                renderer.disable_depth_rendering()
            far = self.model.stat.extent * self.model.vis.map.zfar
            z[~np.isfinite(z) | (z <= 0) | (z >= far * (1 - 1e-5))] = np.nan
            packet.update(depth=z, depth_stamp_ns=stamp_ns)
        packet["capture_monotonic_ns"] = time.monotonic_ns()
        return packet

    def close(self):
        for renderer in self._renderers.values():
            renderer.close()
        self._renderers.clear()
