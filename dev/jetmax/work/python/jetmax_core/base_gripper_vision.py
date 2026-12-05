"""Base RGB-D gripper edge detection for encoder-free closure stall proof."""
from __future__ import annotations

import math
import cv2
import numpy as np

from .visual_grasp_perception import cloud


def green_gripper_mask(rgb):
    """Isolate the JetMax gripper's deep green body pixels while rejecting yellow-green cups."""
    arr = np.asarray(rgb, dtype=np.float32)
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    # Real/sim gripper green: r/g p95=0.296, b/g p95=0.338 (distinct from 065-c cup r/g p05=0.420).
    return (g >= 45.0) & (r <= 0.38 * g) & (b <= 0.45 * g)


class GripperEdgeProvider:
    """Pluggable interface for extracting left/right gripper finger edges from base RGB-D."""

    def measure(self, packet, tcp_xyz, heading, geometry, *, obj_mask=None):
        raise NotImplementedError


def _measure_from_finger_masks(
    packet,
    mask_a,
    mask_b,
    tcp_xyz,
    heading,
    geometry,
    *,
    obj_mask=None,
    source='base_green_body',
    pad_wall_offset_m=0.011,
    min_side_px=15,
    extra=None,
):
    """Project two finger masks into the lower 45 mm jaw band (polarity-invariant along across)."""
    xyz = cloud(packet)
    fin = np.isfinite(xyz).all(2)
    mask_a = np.asarray(mask_a, dtype=bool)
    mask_b = np.asarray(mask_b, dtype=bool)
    tcp = np.asarray(tcp_xyz, dtype=float)
    rel = xyz[:, :, :2] - tcp[:2]
    axis = np.array([math.cos(heading), math.sin(heading)], dtype=float)
    normal = np.array([-axis[1], axis[0]], dtype=float)
    along = rel @ axis
    across = rel @ normal
    pivot_z = float(tcp[2]) + geometry.tcp_down - geometry.pivot_depth
    gate = (
        fin
        & (np.abs(along) <= 0.055)
        & (np.abs(across) <= 0.095)
        & (xyz[:, :, 2] >= float(tcp[2]) - 0.025)
        & (xyz[:, :, 2] <= pivot_z - 0.002)
    )
    env_a = gate & mask_a
    env_b = gate & mask_b
    env_all = env_a | env_b
    total_px = int(np.count_nonzero(env_all))
    if total_px < 40:
        return dict(valid=False, reason='insufficient_gripper_envelope', total_px=total_px, source=source)

    z_env = xyz[env_all, 2]
    z_lo = float(np.percentile(z_env, 2))
    z_hi = z_lo + 0.045
    band_mask = (xyz[:, :, 2] >= z_lo) & (xyz[:, :, 2] <= z_hi)
    band_a = env_a & band_mask
    band_b = env_b & band_mask
    cnt_a = int(np.count_nonzero(band_a))
    cnt_b = int(np.count_nonzero(band_b))
    if cnt_a < min_side_px or cnt_b < min_side_px:
        return dict(
            valid=False,
            reason='insufficient_gripper_fingers',
            left_px=cnt_a,
            right_px=cnt_b,
            source=source,
        )

    ac_a = across[band_a]
    ac_b = across[band_b]
    # JetMax URDF gripper_left_finger sits at across < 0 while synthetic setups may use +across.
    # Always sort by median across so outer_span_m > 0 regardless of link naming polarity.
    if float(np.median(ac_a)) >= float(np.median(ac_b)):
        ac_pos, ac_neg = ac_a, ac_b
    else:
        ac_pos, ac_neg = ac_b, ac_a

    pos_inner = float(np.percentile(ac_pos, 5))
    pos_outer = float(np.percentile(ac_pos, 95))
    neg_inner = float(np.percentile(ac_neg, 95))
    neg_outer = float(np.percentile(ac_neg, 5))
    outer_span = float(pos_outer - neg_outer)
    inner_gap = float(pos_inner - neg_inner)
    median_span = float(np.median(ac_pos) - np.median(ac_neg))

    touching = False
    edge_clearance = None
    if obj_mask is not None:
        obj_bool = np.asarray(obj_mask, dtype=bool)
        obj_band = obj_bool & fin & (np.abs(along) <= 0.055) & band_mask
        if int(np.count_nonzero(obj_band)) >= 15:
            obj_ac = across[obj_band]
            obj_pos = float(np.percentile(obj_ac, 95))
            obj_neg = float(np.percentile(obj_ac, 5))
            gap_pos = float(pos_inner - obj_pos)
            gap_neg = float(obj_neg - neg_inner)
            edge_clearance = [gap_pos, gap_neg]
            touching = bool(gap_pos <= pad_wall_offset_m and gap_neg <= pad_wall_offset_m)

    out = dict(
        valid=True,
        outer_span_m=outer_span,
        median_span_m=median_span,
        inner_gap_m=inner_gap,
        left_px=cnt_a,
        right_px=cnt_b,
        z_band_m=[float(z_lo), float(z_hi)],
        touching_object=touching,
        edge_clearance_m=edge_clearance,
        source=source,
    )
    if extra:
        out.update(extra)
    return out


class GreenBodyGripperEdgeProvider(GripperEdgeProvider):
    """Extract rigid green finger edges around TCP using calibrated base RGB-D."""

    def measure(self, packet, tcp_xyz, heading, geometry, *, obj_mask=None):
        green = green_gripper_mask(packet['rgb'])
        if obj_mask is not None:
            obj_bool = np.asarray(obj_mask, dtype=bool)
            green = green & ~cv2.dilate(obj_bool.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        xyz = cloud(packet)
        tcp = np.asarray(tcp_xyz, dtype=float)
        rel = xyz[:, :, :2] - tcp[:2]
        axis = np.array([math.cos(heading), math.sin(heading)], dtype=float)
        normal = np.array([-axis[1], axis[0]], dtype=float)
        across = rel @ normal
        return _measure_from_finger_masks(
            packet,
            green & (across > 0.004),
            green & (across < -0.004),
            tcp_xyz,
            heading,
            geometry,
            obj_mask=obj_mask,
            source='base_green_body',
            pad_wall_offset_m=0.011,
            min_side_px=20,
        )


class YoloGripperEdgeProvider(GripperEdgeProvider):
    """Extract explicit left/right finger edges using the dedicated 7-class YOLO-seg head."""

    def __init__(self, detector, *, conf_min=0.25):
        self.detector = detector
        self.conf_min = float(conf_min)

    def measure(self, packet, tcp_xyz, heading, geometry, *, obj_mask=None):
        if self.detector is None:
            return dict(
                valid=False,
                reason='missing_yolo_gripper_mask',
                has_left=False,
                has_right=False,
                source='base_yolo_gripper',
            )
        candidates = self.detector.candidates(
            packet['rgb'],
            'cup',
            target_classes=['gripper_left', 'gripper_right'],
        )
        qualified = [c for c in candidates if float(c.get('confidence', 0.0)) >= self.conf_min]
        left_c = max((c for c in qualified if c.get('label') == 'gripper_left'), key=lambda c: float(c['confidence']), default=None)
        right_c = max((c for c in qualified if c.get('label') == 'gripper_right'), key=lambda c: float(c['confidence']), default=None)
        if left_c is None or right_c is None:
            return dict(
                valid=False,
                reason='missing_yolo_gripper_mask',
                has_left=left_c is not None,
                has_right=right_c is not None,
                source='base_yolo_gripper',
            )
        return _measure_from_finger_masks(
            packet,
            left_c['mask'],
            right_c['mask'],
            tcp_xyz,
            heading,
            geometry,
            obj_mask=obj_mask,
            source='base_yolo_gripper',
            pad_wall_offset_m=0.006,
            min_side_px=15,
            extra=dict(
                conf_left=float(left_c['confidence']),
                conf_right=float(right_c['confidence']),
            ),
        )
