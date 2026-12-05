"""Independent pinhole ray-cast fixtures and fail-closed image gate checks.

Synthetic scene truth exists only in this test renderer and assertions; the
perception functions receive RGB, optical Z, calibration, and table/cube size.
No Isaac, ROS, hardware, OpenCV, or GUI is required.
"""
from copy import deepcopy
import json
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
from jetmax_core.static_vision import VisionError, check_wrist, locate_cube


def scene(center=(.28, .04, .160), camera=(.13, -.20, .38), yaw=.37, aim_offset=(0, 0, 0), focal=260.):
    """Ray/box and ray/table intersections with optical-Z depth output."""
    center, camera = np.array(center), np.array(camera)
    forward = center + np.array(aim_offset) - camera
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, [0., 0., 1.])
    right /= np.linalg.norm(right)
    down = np.cross(forward, right)
    pose = np.eye(4)
    pose[:3, :3] = np.column_stack([right, down, forward])
    pose[:3, 3] = camera
    K = np.array([[focal, 0., 159.5], [0., focal, 119.5], [0., 0., 1.]])
    rows, cols = np.indices((240, 320))
    rays_optical = np.stack([(cols - K[0, 2]) / K[0, 0],
                             (rows - K[1, 2]) / K[1, 1], np.ones_like(cols)], axis=-1)
    rays_base = rays_optical @ pose[:3, :3].T
    c, s = math.cos(yaw), math.sin(yaw)
    cube_rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
    origin = (camera - center) @ cube_rotation
    rays_cube = rays_base @ cube_rotation
    with np.errstate(divide="ignore", invalid="ignore"):
        a, b = (-.015 - origin) / rays_cube, (.015 - origin) / rays_cube
        near = np.maximum(np.minimum(a, b).max(axis=-1), 0)
        far = np.maximum(a, b).min(axis=-1)
        table_depth = (.145 - camera[2]) / rays_base[:, :, 2]
    table_depth[table_depth <= 0] = np.inf
    visible = (near <= far) & (near > 0) & (near < table_depth)
    depth = table_depth.copy()
    depth[visible] = near[visible]
    rgb = np.full((240, 320, 3), 70, dtype=np.uint8)
    surface = camera + rays_base * depth[:, :, None]
    top = visible & (np.abs(surface[:, :, 2] - (center[2] + .015)) < 1e-8)
    rgb[visible] = [180, 24, 18]
    rgb[top] = [245, 35, 26]
    return rgb, depth, K, pose


def locate_config():
    return {"table_top_base_m": .145, "cube_size_m": .03,
            "observation": {"now_s": 5., "rgb_stamp_s": 4.95,
                            "depth_stamp_s": 4.95, "pose_stamp_s": 4.95}}


def wrist_image(green=False):
    rgb = np.full((240, 320, 3), 65, dtype=np.uint8)
    rgb[85:145, 95:105] = [30, 210, 245] if not green else [30, 220, 40]
    rgb[85:145, 215:225] = [245, 25, 230] if not green else [30, 220, 40]
    rgb[95:135, 130:190] = [230, 20, 18]
    return rgb


def wrist_config():
    return {"roi_xyxy": [.35, .3, .65, .7], "finger_mode": "fiducials",
            "observation": {"now_s": 5., "rgb_stamp_s": 4.95}}


class RejectionCase(unittest.TestCase):
    def reject(self, code, operation):
        with self.assertRaises(VisionError) as caught:
            operation()
        self.assertEqual(caught.exception.code, code)
        self.assertIsInstance(caught.exception, ValueError)


class CubeTests(RejectionCase):
    def setUp(self):
        self.inputs = scene()
        self.config = locate_config()

    def locate(self, inputs=None, config=None):
        return locate_cube(*(self.inputs if inputs is None else inputs),
                           self.config if config is None else config)

    def test_nonidentity_camera_recovers_cube_center_from_top_not_surface_centroid(self):
        result = self.locate()
        np.testing.assert_allclose(result["center_base_m"], [.28, .04, .16], atol=.0015)
        self.assertGreater(result["top_point_count"], 12)
        self.assertLess(result["top_point_count"], result["depth_count"])
        self.assertEqual(result["depth_semantics"], "optical_z_m")
        json.dumps(result, allow_nan=False)
        rgb, depth, K, pose = self.inputs
        rows, cols = np.nonzero(rgb[:, :, 0] > 150)
        points = np.column_stack([cols, rows, np.ones_like(cols)]) @ np.linalg.inv(K).T
        points = points * depth[rows, cols, None] @ pose[:3, :3].T + pose[:3, 3]
        self.assertGreater(np.linalg.norm(points.mean(axis=0) - [.28, .04, .16]), .003)

    def test_other_turret_poses_cube_yaws_and_positions(self):
        for center, camera, yaw in [((.24, -.055, .16), (.11, -.26, .42), .02),
                                    ((.31, .08, .16), (.35, -.18, .4), 1.12),
                                    ((.23, .11, .16), (.09, .13, .39), .78)]:
            with self.subTest(center=center, yaw=yaw):
                result = self.locate(scene(center, camera, yaw))
                np.testing.assert_allclose(result["center_base_m"], center, atol=.0015)

    def test_float_rgb_and_sparse_depth_holes_with_submillimetre_noise(self):
        rgb, depth, K, pose = self.inputs
        rng = np.random.default_rng(184)
        depth = depth + rng.normal(0, .0003, depth.shape)
        depth[rng.random(depth.shape) < .08] = np.nan
        result = self.locate((rgb.astype(float) / 255, depth, K, pose))
        np.testing.assert_allclose(result["center_base_m"], [.28, .04, .16], atol=.0015)

    def test_declared_320_by_240_turret_camera_field_of_view(self):
        focal = 160 / math.tan(math.radians(86 / 2))
        inputs = scene(camera=(.055, -.085, .285), focal=focal)
        result = self.locate(inputs)
        np.testing.assert_allclose(result["center_base_m"], [.28, .04, .16], atol=.0015)
        self.assertGreater(result["top_point_count"], 100)

    def test_missing_zero_infinite_out_of_range_and_wrong_shaped_depth_reject(self):
        rgb, depth, K, pose = self.inputs
        for value in (0., np.nan, np.inf, -.5, 5.):
            with self.subTest(value=value):
                self.reject("insufficient_depth", lambda: self.locate((rgb, np.full_like(depth, value), K, pose)))
        for bad in (None, depth[:-1], depth[:, :, None], np.full(depth.shape, "x")):
            self.reject("invalid_depth", lambda: self.locate((rgb, bad, K, pose)))

    def test_ray_length_is_not_accepted_as_optical_z(self):
        inputs = scene(aim_offset=(.12, 0, 0))
        rgb, depth, K, pose = inputs
        rows, cols = np.indices(depth.shape)
        rays = np.stack([(cols - K[0, 2]) / K[0, 0], (rows - K[1, 2]) / K[1, 1], np.ones_like(cols)], -1)
        result = self.locate(inputs)
        np.testing.assert_allclose(result["center_base_m"], [.28, .04, .16], atol=.0015)
        ranges = depth * np.linalg.norm(rays, axis=-1)
        self.reject("insufficient_top_face", lambda: self.locate((rgb, ranges, K, pose)))

    def test_wrong_pose_table_height_and_partial_top_fail(self):
        rgb, depth, K, pose = self.inputs
        wrong = pose.copy()
        wrong[2, 3] += .06
        self.reject("inconsistent_cube", lambda: self.locate((rgb, depth, K, wrong)))
        cfg = deepcopy(self.config)
        cfg["table_top_base_m"] += .06
        self.reject("inconsistent_cube", lambda: self.locate(config=cfg))
        # An occluder removes half the observed cube without changing depth.
        rgb = rgb.copy()
        rgb[:, 160:] = 70
        self.reject("insufficient_top_face", lambda: self.locate((rgb, depth, K, pose)))

    def test_no_red_target_and_two_ambiguous_red_regions(self):
        rgb, depth, K, pose = self.inputs
        self.reject("no_red_target", lambda: self.locate((np.full_like(rgb, 60), depth, K, pose)))
        extra = rgb.copy()
        extra[20:55, 20:55] = [230, 10, 10]
        self.reject("ambiguous_target", lambda: self.locate((extra, depth, K, pose)))

    def test_missing_stale_future_or_unsynchronized_observation(self):
        cfg = deepcopy(self.config)
        del cfg["observation"]
        self.reject("missing_observation", lambda: self.locate(config=cfg))
        for field in ("rgb_stamp_s", "depth_stamp_s", "pose_stamp_s"):
            cfg = deepcopy(self.config)
            cfg["observation"][field] = 4.
            self.reject("stale_frame", lambda: self.locate(config=cfg))
        cfg = deepcopy(self.config)
        cfg["observation"]["rgb_stamp_s"] = 5.2
        self.reject("future_frame", lambda: self.locate(config=cfg))
        cfg = deepcopy(self.config)
        cfg["observation"]["pose_stamp_s"] = 4.9
        self.reject("frame_skew", lambda: self.locate(config=cfg))

    def test_invalid_calibration_and_rgb_fail_closed(self):
        rgb, depth, K, pose = self.inputs
        for bad_K in (np.eye(2), K * np.nan, np.diag([-1., 200., 1.])):
            self.reject("invalid_intrinsics", lambda: self.locate((rgb, depth, bad_K, pose)))
        bad_pose = pose.copy()
        bad_pose[0, 0] *= 2
        for bad in (np.eye(3), bad_pose, pose * np.nan):
            self.reject("invalid_pose", lambda: self.locate((rgb, depth, K, bad)))
        for bad in (rgb[:, :, :2], rgb.astype(float), np.full(rgb.shape, np.nan), rgb.astype(np.int16)):
            self.reject("invalid_rgb", lambda: self.locate((bad, depth, K, pose)))


class WristTests(RejectionCase):
    def setUp(self):
        self.rgb, self.config = wrist_image(), wrist_config()

    def test_both_distinct_pad_markers_target_roi_and_gap(self):
        result = check_wrist(self.rgb, self.config)
        self.assertTrue(result["accepted"])
        self.assertEqual(result["target_bbox_px"], [130, 95, 190, 135])
        self.assertEqual(result["left_finger_bbox_px"], [95, 85, 105, 145])
        self.assertEqual(result["right_finger_bbox_px"], [215, 85, 225, 145])
        json.dumps(result, allow_nan=False)

    def test_each_missing_or_occluded_finger_independently_rejects(self):
        for region, code in [((slice(85, 145), slice(95, 105)), "missing_left_finger"),
                             ((slice(85, 145), slice(215, 225)), "missing_right_finger")]:
            image = self.rgb.copy()
            image[region] = 65
            self.reject(code, lambda: check_wrist(image, self.config))
        image = self.rgb.copy()
        image[85:145, 215:225] = [30, 210, 245]
        self.reject("finger_geometry", lambda: check_wrist(image, self.config))

    def test_two_green_regions_pass_but_connected_gripper_cannot_count_twice(self):
        cfg = deepcopy(self.config)
        cfg["finger_mode"] = "green"
        image = wrist_image(green=True)
        self.assertTrue(check_wrist(image, cfg)["accepted"])
        image[85:90, 95:225] = [30, 220, 40]
        self.reject("missing_right_finger", lambda: check_wrist(image, cfg))

    def test_roi_is_required_and_full_target_must_be_inside(self):
        cfg = deepcopy(self.config)
        del cfg["roi_xyxy"]
        self.reject("invalid_config", lambda: check_wrist(self.rgb, cfg))
        cfg["roi_xyxy"] = [.45, .3, .65, .7]
        self.reject("roi_rejected", lambda: check_wrist(self.rgb, cfg))
        cfg["roi_xyxy"] = np.array(.5)
        self.reject("invalid_config", lambda: check_wrist(self.rgb, cfg))

    def test_no_target_and_clipped_visible_marker_reject(self):
        self.reject("no_red_target", lambda: check_wrist(np.zeros_like(self.rgb), self.config))
        image = self.rgb.copy()
        image[85:145, 95:105] = 65
        image[85:145, 0:10] = [30, 210, 245]
        self.reject("finger_geometry", lambda: check_wrist(image, self.config))

    def test_target_not_between_both_fingers_rejects(self):
        cfg = deepcopy(self.config)
        cfg["roi_xyxy"] = [.05, .05, .95, .95]
        image = self.rgb.copy()
        image[95:135, 130:190] = 65
        image[95:135, 30:80] = [230, 20, 18]
        self.reject("target_not_between_fingers", lambda: check_wrist(image, cfg))
        image = self.rgb.copy()
        image[95:135, 130:190] = 65
        image[190:220, 130:190] = [230, 20, 18]
        self.reject("target_not_between_fingers", lambda: check_wrist(image, cfg))

    def test_reversed_markers_or_misaligned_fingers_reject(self):
        image = self.rgb.copy()
        image[85:145, 95:105], image[85:145, 215:225] = [245, 25, 230], [30, 210, 245]
        self.reject("finger_geometry", lambda: check_wrist(image, self.config))
        image = self.rgb.copy()
        image[85:145, 215:225] = 65
        image[155:215, 215:225] = [245, 25, 230]
        self.reject("finger_geometry", lambda: check_wrist(image, self.config))

    def test_stale_missing_and_nonfinite_wrist_observations_reject(self):
        cfg = deepcopy(self.config)
        cfg["observation"]["rgb_stamp_s"] = 4.
        self.reject("stale_frame", lambda: check_wrist(self.rgb, cfg))
        del cfg["observation"]
        self.reject("missing_observation", lambda: check_wrist(self.rgb, cfg))
        cfg = deepcopy(self.config)
        cfg["observation"]["now_s"] = math.nan
        self.reject("invalid_config", lambda: check_wrist(self.rgb, cfg))


if __name__ == "__main__":
    unittest.main()
