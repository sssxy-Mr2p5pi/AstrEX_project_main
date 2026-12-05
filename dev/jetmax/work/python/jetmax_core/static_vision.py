"""Image-only perception for the bounded static dual-camera simulation.

No simulator, object poses, labels, ROS state, or hardware are read here. The
cube must rest upright on the configured horizontal table, with its top face
visible. Depth is optical-axis Z in metres, never distance along a unit ray.
Pixel coordinates refer to pixel centres at integer (column, row) locations.
All returned values are JSON serializable. Rejections raise VisionError.

Both functions require config['observation'] with now_s and rgb_stamp_s in
one clock domain. locate_cube also requires depth_stamp_s and pose_stamp_s.
The caller is responsible for stamping the actual synchronized acquisition,
not the time at which a cached frame was read. A rigid pose is base_from_optical.
The wrist roi_xyxy is normalized [left, top, right, bottom], frozen before use.
"""
from collections import deque
from collections.abc import Mapping
import math
from numbers import Real

import numpy as np


class VisionError(ValueError):
    """A rejected observation, with a stable machine-readable reason code."""

    def __init__(self, code, detail):
        self.code = code
        super().__init__(f"{code}: {detail}")


def _reject(code, detail):
    raise VisionError(code, detail)


def _number(value, name, low=None, high=None):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, Real):
        _reject("invalid_config", f"{name} must be a finite number")
    value = float(value)
    if not math.isfinite(value) or (low is not None and value < low) or (
            high is not None and value > high):
        _reject("invalid_config", f"{name} is nonfinite or outside its allowed range")
    return value


def _setting(config, key, default, low=None, high=None):
    return _number(config.get(key, default), key, low, high)


def _count(config, key, default, minimum=1):
    value = _setting(config, key, default, minimum)
    if value != int(value):
        _reject("invalid_config", f"{key} must be an integer")
    return int(value)


def _fresh(config, depth=False):
    if not isinstance(config, Mapping):
        _reject("invalid_config", "config must be a mapping")
    observation = config.get("observation")
    names = ["rgb_stamp_s"] + (["depth_stamp_s", "pose_stamp_s"] if depth else [])
    if not isinstance(observation, Mapping) or any(
            key not in observation for key in ["now_s"] + names):
        _reject("missing_observation", "acquisition timestamps and now_s are required")
    now = _number(observation["now_s"], "now_s", 0)
    stamps = [_number(observation[key], key, 0) for key in names]
    max_age = _setting(config, "max_age_s", .25, 0.000001)
    max_skew = _setting(config, "max_stamp_skew_s", .02, 0)
    if any(now - stamp > max_age + 1e-9 for stamp in stamps):
        _reject("stale_frame", "an image, depth, or pose timestamp is too old")
    if any(stamp - now > max_skew + 1e-9 for stamp in stamps):
        _reject("future_frame", "an acquisition timestamp is ahead of now_s")
    if max(stamps) - min(stamps) > max_skew + 1e-9:
        _reject("frame_skew", "RGB, depth, and camera pose are not synchronized")
    return {"age_s": float(now - min(stamps)), "stamp_skew_s": float(max(stamps) - min(stamps))}


def _array(value, code, name):
    try:
        return np.asarray(value)
    except (TypeError, ValueError) as exc:
        _reject(code, f"{name} is not an array: {exc}")


def _rgb(rgb):
    rgb = _array(rgb, "invalid_rgb", "RGB")
    if rgb.ndim != 3 or rgb.shape[2] != 3 or min(rgb.shape[:2]) < 3:
        _reject("invalid_rgb", "expected HxWx3 RGB image")
    if rgb.dtype == np.uint8:
        return rgb.astype(np.float64) / 255.
    if not np.issubdtype(rgb.dtype, np.floating) or not np.isfinite(rgb).all():
        _reject("invalid_rgb", "RGB must be uint8 or finite float in [0, 1]")
    if np.any(rgb < 0) or np.any(rgb > 1):
        _reject("invalid_rgb", "float RGB must be in [0, 1]")
    return rgb.astype(np.float64, copy=False)


def _mask(rgb, color, config):
    r, g, b = np.moveaxis(rgb, -1, 0)
    minimum = _setting(config, "color_min", .25, 0, 1)
    dominance = _setting(config, "color_dominance", 1.5, 1.01, 10)
    difference = _setting(config, "color_difference", .12, 0, 1)
    if color in ("red", "green"):
        main, other1, other2 = (r, g, b) if color == "red" else (g, r, b)
        return ((main >= minimum) & (main >= dominance * other1) &
                (main >= dominance * other2) & (main - np.maximum(other1, other2) >= difference))
    a, c, other = (g, b, r) if color == "cyan" else (r, b, g)
    return ((np.minimum(a, c) >= minimum) &
            (np.minimum(a, c) >= dominance * other) &
            (np.minimum(a, c) - other >= difference) &
            (np.maximum(a, c) <= 1.8 * np.minimum(a, c)))


def _components(mask, minimum):
    """Four-connected regions; distinct fingers must not share a region."""
    height, width = mask.shape
    remaining = mask.ravel().copy()
    components = []
    for seed in np.flatnonzero(remaining):
        if not remaining[seed]:
            continue
        remaining[seed] = False
        pending, pixels = deque([int(seed)]), []
        while pending:
            position = pending.popleft()
            pixels.append(position)
            row, col = divmod(position, width)
            for neighbor in ((position - width if row else -1),
                             (position + width if row + 1 < height else -1),
                             (position - 1 if col else -1),
                             (position + 1 if col + 1 < width else -1)):
                if neighbor >= 0 and remaining[neighbor]:
                    remaining[neighbor] = False
                    pending.append(neighbor)
        if len(pixels) >= minimum:
            components.append(np.column_stack(np.unravel_index(pixels, mask.shape)))
    return sorted(components, key=len, reverse=True)


def _bbox(points):
    lower, upper = points.min(axis=0), points.max(axis=0) + 1
    return [int(lower[1]), int(lower[0]), int(upper[1]), int(upper[0])]


def _one_component(rgb, color, config, minimum, missing_code):
    components = _components(_mask(rgb, color, config), minimum)
    if not components:
        _reject(missing_code, f"no sufficiently large {color} component")
    ratio = _setting(config, "ambiguity_ratio", .5, .01, 1)
    if len(components) > 1 and len(components[1]) >= ratio * len(components[0]):
        _reject("ambiguous_target" if color == "red" else "finger_geometry",
                f"multiple substantial {color} components")
    return components[0]


def _not_clipped(component, shape, code):
    x0, y0, x1, y1 = _bbox(component)
    if x0 == 0 or y0 == 0 or x1 == shape[1] or y1 == shape[0]:
        _reject(code, "component touches the image edge")


def _calibration(K, base_from_optical, shape):
    try:
        intrinsics = np.asarray(K, dtype=float)
    except (TypeError, ValueError):
        _reject("invalid_intrinsics", "K must be a numeric array")
    if (intrinsics.shape != (3, 3) or not np.isfinite(intrinsics).all() or
            not np.allclose(intrinsics[2], [0, 0, 1], atol=1e-9, rtol=0) or
            abs(intrinsics[1, 0]) > 1e-9 or intrinsics[0, 0] <= 0 or intrinsics[1, 1] <= 0 or
            not 0 <= intrinsics[0, 2] < shape[1] or not 0 <= intrinsics[1, 2] < shape[0]):
        _reject("invalid_intrinsics", "K must describe positive-focal-length calibrated pixels")
    try:
        pose = np.asarray(base_from_optical, dtype=float)
    except (TypeError, ValueError):
        _reject("invalid_pose", "base_from_optical must be a numeric array")
    if (pose.shape != (4, 4) or not np.isfinite(pose).all() or
            not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-9, rtol=0)):
        _reject("invalid_pose", "base_from_optical must be a finite homogeneous matrix")
    rotation = pose[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0) or
            not math.isclose(float(np.linalg.det(rotation)), 1., abs_tol=1e-6)):
        _reject("invalid_pose", "camera pose must contain a proper rigid rotation")
    return intrinsics, pose


def _top_rectangle(xy):
    # A square's PCA axes are unstable. Search yaw for the minimum-area
    # enclosing rectangle. Small quantile trimming suppresses isolated noise.
    origin = np.median(xy, axis=0)
    local = xy - origin
    best = None
    for angle in np.linspace(0, math.pi / 2, 181, endpoint=False):
        c, s = math.cos(angle), math.sin(angle)
        axes = np.array([[c, -s], [s, c]])
        rotated = local @ axes
        low, high = np.quantile(rotated, [.005, .995], axis=0)
        spans = high - low
        area = float(np.prod(spans))
        if best is None or area < best[0]:
            best = area, (low + high) / 2 @ axes.T + origin, spans, angle
    return best[1], best[2], best[3]


def locate_cube(rgb, depth, K, base_from_optical, config):
    """Locate one upright red cube from synchronized RGB, optical Z, and K.

    Required config: table_top_base_m and observation timestamps. Optional
    cube_size_m defaults to .030. Depth range defaults to [.05, 2.0] metres.
    center_base_m uses the measured top footprint and the known cube height.
    A small/partial top face or inconsistent depth fails instead of guessing.
    """
    freshness = _fresh(config, depth=True)
    rgb = _rgb(rgb)
    depth = _array(depth, "invalid_depth", "depth")
    if depth.shape != rgb.shape[:2] or not np.issubdtype(depth.dtype, np.number) or np.iscomplexobj(depth):
        _reject("invalid_depth", "depth must be numeric HxW optical Z in metres")
    intrinsics, pose = _calibration(K, base_from_optical, rgb.shape)
    size = _setting(config, "cube_size_m", .03, .001, 1)
    if "table_top_base_m" not in config:
        _reject("invalid_config", "table_top_base_m is required")
    table = _setting(config, "table_top_base_m", None)
    near = _setting(config, "min_depth_m", .05, .000001)
    far = _setting(config, "max_depth_m", 2., near + .000001)
    height_tolerance = _setting(config, "top_height_tolerance_m", .003, .000001, size / 4)
    component = _one_component(rgb, "red", config, _count(config, "min_red_pixels", 24), "no_red_target")
    _not_clipped(component, rgb.shape, "inconsistent_cube")
    depths = depth[component[:, 0], component[:, 1]].astype(float)
    valid = np.isfinite(depths) & (depths >= near) & (depths <= far)
    depth_count = int(valid.sum())
    if (depth_count < _count(config, "min_depth_pixels", 16) or
            depth_count / len(component) < _setting(config, "min_valid_depth_fraction", .6, .01, 1)):
        _reject("insufficient_depth", "too few red pixels have valid in-range optical depth")
    pixels = component[valid]
    homogeneous = np.column_stack([pixels[:, 1], pixels[:, 0], np.ones(depth_count)])
    # K^-1 [u,v,1] already has z=1: do NOT normalize this ray.
    optical_points = (homogeneous @ np.linalg.inv(intrinsics).T) * depths[valid, None]
    points = optical_points @ pose[:3, :3].T + pose[:3, 3]
    top_z = table + size
    physical = ((points[:, 2] >= table - height_tolerance) &
                (points[:, 2] <= top_z + height_tolerance))
    if float(physical.mean()) < _setting(config, "min_cube_height_fraction", .85, .01, 1):
        _reject("inconsistent_cube", "red depth distribution disagrees with cube/table height")
    top = points[np.abs(points[:, 2] - top_z) <= height_tolerance]
    if len(top) < _count(config, "min_top_pixels", 12):
        _reject("insufficient_top_face", "the visible top face has insufficient depth support")
    center_xy, spans, yaw = _top_rectangle(top[:, :2])
    min_size = _setting(config, "min_top_size_ratio", .8, .5, 1)
    max_size = _setting(config, "max_top_size_ratio", 1.15, 1, 2)
    if np.any(spans < size * min_size) or np.any(spans > size * max_size):
        _reject("inconsistent_cube", "top footprint is partial or inconsistent with the known cube size")
    # Estimate missing-edge bias plus finite pixel sampling. This is a fit
    # quality heuristic, not a proven error bound or statistical covariance.
    sampling = float(max(spans) / math.sqrt(len(top)))
    uncertainty = float(max(np.maximum(size - spans, 0)) / 2 + sampling)
    if uncertainty > _setting(config, "max_center_uncertainty_m", .0045, .000001):
        _reject("insufficient_top_face", "top footprint does not constrain the cube centre sufficiently")
    return {"center_base_m": [float(center_xy[0]), float(center_xy[1]), table + size / 2],
            "top_center_base_m": [float(center_xy[0]), float(center_xy[1]), float(np.median(top[:, 2]))],
            "pixel_count": int(len(component)), "depth_count": depth_count,
            "top_point_count": int(len(top)), "target_bbox_px": _bbox(component),
            "top_spans_m": spans.tolist(), "top_yaw_rad": float(yaw),
            "center_uncertainty_estimate_m": uncertainty,
            "top_height_residual_m": float(np.median(top[:, 2]) - top_z),
            "depth_semantics": "optical_z_m", "source": "rgb_depth_top_face",
            **freshness}


def _roi(config, shape):
    value = config.get("roi_xyxy")
    if not isinstance(value, (list, tuple, np.ndarray)) or np.shape(value) != (4,):
        _reject("invalid_config", "a preconfigured normalized roi_xyxy is required")
    x0, y0, x1, y1 = [_number(v, "roi_xyxy", 0, 1) for v in value]
    if not x0 < x1 or not y0 < y1:
        _reject("invalid_config", "roi_xyxy must have positive width and height")
    height, width = shape[:2]
    return [x0 * width, y0 * height, x1 * width, y1 * height]


def check_wrist(rgb, config):
    """Require target in a frozen ROI and between two independently seen pads.

    finger_mode='fiducials' requires a cyan image-left pad and magenta
    image-right pad; finger_mode='green' requires two separate elongated green
    regions. A single connected green gripper silhouette is not two fingers.
    Bounding boxes use half-open [left, top, right, bottom] pixel coordinates.
    This is an image observation gate, not contact or grasp-success feedback.
    """
    freshness = _fresh(config)
    rgb = _rgb(rgb)
    height, width = rgb.shape[:2]
    roi = _roi(config, rgb.shape)
    target = _one_component(rgb, "red", config, _count(config, "min_red_pixels", 12), "no_red_target")
    _not_clipped(target, rgb.shape, "roi_rejected")
    target_box = _bbox(target)
    if any((target_box[0] < roi[0], target_box[1] < roi[1],
            target_box[2] > roi[2], target_box[3] > roi[3])):
        _reject("roi_rejected", "the full red target is outside the configured ROI")
    minimum = _count(config, "min_finger_pixels", 8)
    mode = config.get("finger_mode", "fiducials")
    if mode == "fiducials":
        left = _one_component(rgb, "cyan", config, minimum, "missing_left_finger")
        right = _one_component(rgb, "magenta", config, minimum, "missing_right_finger")
    elif mode == "green":
        components = _components(_mask(rgb, "green", config), minimum)
        if len(components) < 2:
            _reject("missing_left_finger" if not components else "missing_right_finger",
                    "two separate green finger regions are required")
        if len(components) > 2 and len(components[2]) >= .5 * len(components[1]):
            _reject("finger_geometry", "more than two substantial green regions")
        left, right = sorted(components[:2], key=lambda points: np.mean(points[:, 1]))
        for points in (left, right):
            x0, y0, x1, y1 = _bbox(points)
            if (y1 - y0) / (x1 - x0) < _setting(config, "min_finger_aspect", .75, .1):
                _reject("finger_geometry", "green regions lack the expected finger elongation")
    else:
        _reject("invalid_config", "finger_mode must be 'fiducials' or 'green'")
    _not_clipped(left, rgb.shape, "finger_geometry")
    _not_clipped(right, rgb.shape, "finger_geometry")
    left_box, right_box = _bbox(left), _bbox(right)
    gap = right_box[0] - left_box[2]
    if gap < _setting(config, "min_finger_gap_fraction", .04, 0, 1) * width:
        _reject("finger_geometry", "finger pads overlap, have reversed sides, or have no clear gap")
    tolerance = _setting(config, "finger_vertical_tolerance_fraction", .12, 0, .5) * height
    target_y = float(np.mean(target[:, 0]))
    left_y, right_y = float(np.mean(left[:, 0])), float(np.mean(right[:, 0]))
    if abs(left_y - right_y) > tolerance:
        _reject("finger_geometry", "the two visible pads are not vertically aligned")
    if any(target_y < box[1] - tolerance or target_y >= box[3] + tolerance
           for box in (left_box, right_box)):
        _reject("target_not_between_fingers", "target is vertically outside the finger pad region")
    margin = _setting(config, "between_margin_px", 0, 0)
    if target_box[0] < left_box[2] + margin or target_box[2] > right_box[0] - margin:
        _reject("target_not_between_fingers", "the full target is not between both visible pads")
    return {"accepted": True, "target_bbox_px": target_box,
            "left_finger_bbox_px": left_box, "right_finger_bbox_px": right_box,
            "target_center_px": [float(np.mean(target[:, 1])), target_y],
            "gap_px": int(gap), "target_pixel_count": int(len(target)),
            "left_finger_pixel_count": int(len(left)), "right_finger_pixel_count": int(len(right)),
            "roi_px": roi, "finger_mode": mode, "source": "wrist_rgb_visibility", **freshness}
