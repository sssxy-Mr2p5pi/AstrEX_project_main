"""Capture the three render products from the same Isaac render event, at 15 Hz."""
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from fractions import Fraction
import json
import math
import os

import numpy as np

from static_cameras import atomic_json, calibration_from_render

VIEWS = ("base", "wrist", "third")
FPS = 15


class SynchronizedRecorder:
    def __init__(self, directory):
        directory.mkdir()
        self.directory = directory
        self.index = (directory / "frames.jsonl").open("x", buffering=1)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pending = deque()
        self.last_tick = -1
        self.skipped = Counter()
        self.written = 0

    def capture(self, rig):
        while self.pending and self.pending[0].done():
            self.pending.popleft().result()
        frames = {name: rig.cameras[name].get_current_frame() for name in VIEWS}
        stamp = float(frames["base"]["rendering_time"])
        if not math.isfinite(stamp) or stamp <= 0:
            return
        tick = math.floor(stamp * FPS + 1e-7)
        if tick <= self.last_tick:
            return
        if any(abs(float(f["rendering_time"]) - stamp) > 1e-7 for f in frames.values()):
            self.skipped["different_sim_times"] += 1
            return
        try:
            refs = [Fraction(int(f["rendering_frame"]["referenceTimeNumerator"]),
                             int(f["rendering_frame"]["referenceTimeDenominator"])) for f in frames.values()]
        except (KeyError, TypeError, ZeroDivisionError, ValueError):
            self.skipped["render_reference_unavailable"] += 1
            return
        if len(set(refs)) != 1:
            self.skipped["different_render_events"] += 1
            return
        self.last_tick = tick
        if len(self.pending) >= 8:
            self.skipped["writer_busy"] += 1
            return
        arrays = {}
        base_from_world = np.linalg.inv(rig._world_from_base())
        for name, frame in frames.items():
            w, h = rig.specs[name]["resolution"]
            rgba = np.asarray(frame.get("rgb"))
            params = frame.get("camera_params")
            if rgba.shape != (h, w, 4) or rgba.dtype != np.uint8 or not params:
                self.skipped["initializing"] += 1
                return
            try:
                K, pose = calibration_from_render(params, base_from_world, (w, h))
            except (KeyError, ValueError, np.linalg.LinAlgError):
                self.skipped["calibration_unavailable"] += 1
                return
            arrays[name] = rgba[:, :, :3].copy()
            arrays[name + "_K"] = K
            arrays[name + "_base_from_optical"] = pose
        depth = np.asarray(frames["base"].get("distance_to_image_plane"))
        if depth.shape != arrays["base"].shape[:2]:
            self.skipped["depth_unavailable"] += 1
            return
        arrays["depth_m"] = depth.astype(np.float32, copy=True)
        row = {"file": f"{tick:08d}.npz", "tick": tick, "sim_time": stamp,
               "reference": str(refs[0]), "frames": {n: rig.cameras[n].capture_sequence for n in VIEWS},
               "capture_monotonic": max(rig.cameras[n].capture_monotonic for n in VIEWS)}
        self.pending.append(self.pool.submit(self._save, row, arrays))

    def _save(self, row, arrays):
        path = self.directory / row["file"]
        temporary = path.with_suffix(".tmp")
        with temporary.open("xb") as stream:
            np.savez(stream, **arrays)
        os.replace(temporary, path)
        self.index.write(json.dumps(row, allow_nan=False) + "\n")
        self.written += 1

    def close(self):
        self.pool.shutdown(wait=True)
        try:
            for future in self.pending:
                future.result()
        finally:
            self.index.close()
            atomic_json(self.directory/"capture.json", {"fps": FPS, "frames": self.written,
                                                       "skipped": dict(self.skipped)})
