"""Pure geometry and file-contract tests; no Isaac process is started."""
import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1]/"scripts"
sys.path.insert(0, str(SCRIPTS))
from static_cameras import (PREVIEW_WARMUP_FRAMES, StaticVisionRig, atomic_npz, calibration_from_render,
                            camera_specs, fixed_jaw_positions, measured_pad_spacing)


class StaticCameraTests(unittest.TestCase):
    def test_camera_mount_basis_and_marker_order(self):
        specs = camera_specs()
        self.assertEqual(specs["base"]["parent"], "arm_rotor")
        self.assertEqual(specs["wrist"]["parent"], "gripper_mount")
        config_path = Path(__file__).resolve().parents[1] / "config/ros_static_vision.json"
        mounts = json.loads(config_path.read_text())["camera_mounts"]
        for name, spec in specs.items():
            np.testing.assert_allclose(spec["parent_from_optical"][:3, 3], mounts[name]["position_m"])
            forward = np.asarray(mounts[name]["forward_local"], dtype=float)
            np.testing.assert_allclose(spec["parent_from_optical"][:3, 2], forward / np.linalg.norm(forward))
        for spec in specs.values():
            rotation = spec["parent_from_optical"][:3, :3]
            np.testing.assert_allclose(rotation.T@rotation, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(rotation), 1.)
        chassis = camera_specs("chassis")["base"]
        self.assertEqual(chassis["parent"], "arm_mount")
        expected = specs["base"]["parent_from_optical"].copy()
        expected[2, 3] += .064273
        np.testing.assert_allclose(chassis["parent_from_optical"], expected)
        self.assertEqual(specs["third"]["parent"], "/World")
        self.assertAlmostEqual(specs["wrist"]["hfov_deg"], 80.)
        wrist = specs["wrist"]["parent_from_optical"]
        q = .37075196029785273
        marker_centers = []
        for sign in (1, -1):
            a = -sign*q
            rotation = np.array([[1,0,0], [0,math.cos(a),-math.sin(a)],
                                 [0,math.sin(a),math.cos(a)]])
            marker_centers.append(rotation@np.array([0,-sign*.015,.066])
                                  + [0,sign*.016,.016])
        optical = [np.linalg.inv(wrist)@np.r_[p, 1] for p in marker_centers]
        self.assertLess(optical[0][0], optical[1][0])  # Cyan left, magenta right.
        for point in optical:
            self.assertGreater(point[2], .05)
            self.assertLess(abs(point[0]/point[2]), math.tan(math.radians(80)/2))
            self.assertLess(abs(point[1]/point[2]), .75*math.tan(math.radians(80)/2))
        np.testing.assert_allclose(wrist[:3, 0], [0,-1,0], atol=1e-12)

    def test_calibration_uses_rendered_view_translation_and_cv_axes(self):
        world_from_usd = np.eye(4)
        world_from_usd[:3, 3] = [.1, -.2, .3]
        base_from_world = np.eye(4)
        base_from_world[2, 3] = -.005
        params = {"cameraViewTransform": np.linalg.inv(world_from_usd).T.ravel(),
                  "renderProductResolution": [320,240], "cameraFocalLength": 4.,
                  "cameraAperture": [8.,6.], "cameraApertureOffset": [0,0],
                  "metersPerSceneUnit": 1.}
        K, transform = calibration_from_render(params, base_from_world)
        np.testing.assert_allclose(K, [[160,0,160],[0,160,120],[0,0,1]])
        np.testing.assert_allclose(transform[:3,3], [.1,-.2,.295])
        np.testing.assert_allclose(transform[:3,:3], np.diag([1,-1,-1]))
        params["cameraProjection"] = np.diag([1., 4/3, 1., 1.]).ravel()
        params["cameraFocalLength"] *= 100
        params["cameraAperture"] = np.asarray(params["cameraAperture"])*100
        scaled_K, _ = calibration_from_render(params, base_from_world)
        np.testing.assert_allclose(scaled_K, K)
        params["cameraProjection"] = np.diag([12.5, 12.5*4/3, 1., 1.]).ravel()
        with self.assertRaisesRegex(ValueError, "projection differs"):
            calibration_from_render(params, base_from_world)
        del params["cameraProjection"]
        params["metersPerSceneUnit"] = .01
        with self.assertRaises(ValueError):
            calibration_from_render(params, base_from_world)

    def test_physical_jaw_reference_and_derived_lock(self):
        profile = {"gripper_geometry": {"type":"geared_large", "contact_inward":.016,
                    "contact_down":.066, "pivot_half_span":.016},
                   "joint_limits": {"gripper_drive":{"lower":0.,"upper":1.06534805}},
                   "mimic_joints": {"gripper_opposite":{
                       "joint":"gripper_drive","multiplier":-1.,"offset":0.}}}
        positions = fixed_jaw_positions(profile)
        q = positions["gripper_drive"]
        self.assertAlmostEqual(q, .37075196029785273)
        link_poses = {
            "gripper_left_finger": np.array([0,.016,.016,-math.sin(q/2),0,0,math.cos(q/2)]),
            "gripper_right_finger": np.array([0,-.016,.016,math.sin(q/2),0,0,math.cos(q/2)]),
        }
        self.assertAlmostEqual(measured_pad_spacing(link_poses), .05)
        link_poses["gripper_right_finger"][1] -= .003
        self.assertAlmostEqual(measured_pad_spacing(link_poses), .053)
        link_poses["gripper_left_finger"][6] = 0
        with self.assertRaises(ValueError):
            measured_pad_spacing(link_poses)

    def test_packet_publish_is_atomic_no_pickle_and_no_clobber(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"capture.npz"
            packet = {"rgb": np.zeros((240,320,3),dtype=np.uint8),
                      "camera": np.str_("base"), "frame_id": np.int64(3)}
            atomic_npz(path, packet)
            with np.load(path, allow_pickle=False) as loaded:
                self.assertEqual(str(loaded["camera"]), "base")
                self.assertEqual(loaded["rgb"].shape, (240,320,3))
            before = path.read_bytes()
            with self.assertRaises(FileExistsError):
                atomic_npz(path, {"frame_id": np.int64(9)})
            self.assertEqual(path.read_bytes(), before)
            self.assertEqual([p.name for p in Path(directory).iterdir()], ["capture.npz"])

    def test_requests_wait_two_new_events_and_new_simulation_stamp(self):
        with tempfile.TemporaryDirectory() as directory:
            sensor = types.SimpleNamespace(capture_sequence=4, capture_monotonic=10.,
                                           get_current_frame=lambda: {"rendering_time": 1.})
            rig = StaticVisionRig.__new__(StaticVisionRig)
            rig.output = Path(directory)
            rig.initialized = True
            rig.last_poll = 0.
            rig.packet_count = 0
            rig.pending = {}
            rig.cameras = {"base": sensor}
            rig.last_seen = {"base": 4}
            rig.preview_done = set()
            rig._preview = Mock()
            rig._packet = lambda name: {"frame_id": np.int64(sensor.capture_sequence)}
            request = rig.output/"request-unit-test.json"
            request.write_text(json.dumps({"request_id":"unit-test","camera":"base"}))
            with patch("static_cameras.time.monotonic", return_value=10.):
                rig.poll_requests(1.)
            self.assertFalse(request.exists())
            sensor.capture_sequence = 5
            sensor.capture_monotonic = 10.1
            with patch("static_cameras.time.monotonic", return_value=10.1):
                rig.after_render(1.1)
            self.assertFalse((rig.output/"unit-test.npz").exists())
            sensor.capture_sequence = 6
            sensor.capture_monotonic = 10.2
            with patch("static_cameras.time.monotonic", return_value=10.2):
                rig.after_render(1.2)
            self.assertFalse((rig.output/"unit-test.npz").exists())  # Source time stale.
            sensor.capture_sequence = 7
            sensor.capture_monotonic = 10.3
            sensor.get_current_frame = lambda: {"rendering_time": 1.25}
            with patch("static_cameras.time.monotonic", return_value=10.3):
                rig.after_render(1.3)
            self.assertTrue((rig.output/"unit-test.npz").exists())
            self.assertEqual(rig.packet_count, 1)
            self.assertFalse(rig.pending)
            rig._preview.assert_not_called()
            for sequence in (PREVIEW_WARMUP_FRAMES - 1, PREVIEW_WARMUP_FRAMES):
                sensor.capture_sequence = sequence
                rig.after_render(1.4)
            rig._preview.assert_called_once_with("base", {"frame_id": PREVIEW_WARMUP_FRAMES})


if __name__ == "__main__":
    unittest.main()
