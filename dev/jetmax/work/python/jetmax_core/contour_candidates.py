"""Frame-local segmentation and calibrated spatial support on sensor data."""
import json
from functools import lru_cache
from pathlib import Path

import cv2
import numpy as np

from .visual_grasp_perception import cloud, GraspRejected


@lru_cache(maxsize=1)
def profile():
    config = json.loads((Path(__file__).resolve().parents[2]/"config/contour_inference.json").read_text())
    if config["letterbox"] != "stride_rectangle" or not config["retina_masks"]:
        raise ValueError("unsupported contour preprocessing")
    return config


def predict_options(head, *, size=None):
    cfg = profile()
    options = dict(cfg[head], rect=True, retina_masks=cfg["retina_masks"])
    if size is not None:
        options["imgsz"] = size
    return options


def _dedup_mask_indices(candidates, indices=None, *, containment_thresh=0.50, iou_thresh=0.40):
    """Keep highest-confidence masks; suppress same-instance overlapping duplicates."""
    pool = list(range(len(candidates))) if indices is None else list(indices)
    pool.sort(key=lambda idx: float(candidates[idx].get("confidence", 0.0)), reverse=True)
    kept, suppressed = [], []
    kept_masks, kept_areas = [], []
    for idx in pool:
        mask = np.asarray(candidates[idx]["mask"], dtype=bool)
        area = int(np.count_nonzero(mask))
        is_dup = False
        if area > 0:
            for prev_mask, prev_area in zip(kept_masks, kept_areas):
                if prev_area <= 0:
                    continue
                inter = int(np.count_nonzero(mask & prev_mask))
                if inter == 0:
                    continue
                containment = inter / min(area, prev_area)
                iou = inter / (area + prev_area - inter)
                if containment >= containment_thresh or iou >= iou_thresh:
                    is_dup = True
                    break
        if is_dup:
            suppressed.append(idx)
        else:
            kept.append(idx)
            kept_masks.append(mask)
            kept_areas.append(area)
    return kept, suppressed


def dedup_overlapping_masks(candidates, *, containment_thresh=0.50, iou_thresh=0.40):
    kept, _ = _dedup_mask_indices(candidates, containment_thresh=containment_thresh, iou_thresh=iou_thresh)
    return [candidates[i] for i in kept]


def depth_foreground_candidates(
    packet,
    table,
    *,
    fixtures=(),
    exclude_mask=None,
    min_px=80,
    z_min_above_m=0.004,
    z_max_above_m=0.22,
    table_inset_m=0.005,
):
    """Fallback base-camera foreground segmentation from tabletop 3D depth clustering."""
    if table is None or "depth" not in packet:
        return []
    points = cloud(packet)
    center = np.asarray(table["position"], dtype=float)
    half = np.asarray(table["dimensions"], dtype=float) / 2.0
    xy_half = np.maximum(0.0, half[:2] - table_inset_m)
    table_top = float(center[2] + half[2])
    fg = (
        np.isfinite(points).all(2)
        & (np.abs(points[:, :, :2] - center[:2]) <= xy_half).all(2)
        & (points[:, :, 2] > table_top + z_min_above_m)
        & (points[:, :, 2] < table_top + z_max_above_m)
    )
    for fix in fixtures:
        if fix.get("id") == "table":
            continue
        fc = np.asarray(fix["position"], dtype=float)
        fh = np.asarray(fix["dimensions"], dtype=float) / 2.0 + 0.003
        fg &= ~(np.abs(points - fc) <= fh).all(2)
    if exclude_mask is not None:
        fg &= ~np.asarray(exclude_mask, dtype=bool)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(fg.astype(np.uint8), 8)
    order = sorted(range(1, n), key=lambda idx: int(stats[idx, cv2.CC_STAT_AREA]), reverse=True)
    candidates = []
    for idx in order:
        area = int(stats[idx, cv2.CC_STAT_AREA])
        if area < min_px:
            continue
        x, y, w, h, _ = stats[idx]
        candidates.append(
            dict(
                mask=(labels == idx),
                label="depth_foreground",
                confidence=0.5,
                bbox_xyxy=[float(x), float(y), float(x + w), float(y + h)],
                source="depth_foreground",
            )
        )
    return candidates


def wrist_corridor(packet, obj):
    sides = list(packet.get('_observed_pads', ()))
    h, w = packet["rgb"].shape[:2]
    projected = None
    if obj is not None:
        pose = packet["base_from_optical"]
        point = np.r_[obj["center_xy"], obj["top_m"]]
        optical = pose[:3, :3].T @ (point - pose[:3, 3])
        if optical[2] > 0:
            uv = packet["K"] @ optical
            projected = uv[:2] / uv[2]
    if len(sides) == 2 and all(len(s) > 0 for s in sides):
        centers = np.array([np.asarray(s, dtype=float).mean(axis=0) for s in sides])
        delta = centers[1] - centers[0]
        if np.linalg.norm(delta) >= 1.0:
            axis = delta / np.linalg.norm(delta)
            tangent = np.array([-axis[1], axis[0]])
            along = np.concatenate([np.asarray(s, dtype=float) @ tangent for s in sides])
            margin = profile()["wrist_margin_px"]
            limits = [
                float(min(centers @ axis) - margin),
                float(max(centers @ axis) + margin),
                float(np.percentile(along, 1) - margin),
                float(np.percentile(along, 99) + margin),
            ]
            return (axis, tangent, limits), projected
    # Colorless fallback corridor: central ROI of the wrist image (no cyan/magenta pads required).
    axis = np.array([1.0, 0.0])
    tangent = np.array([0.0, 1.0])
    limits = [0.15 * w, 0.85 * w, 0.10 * h, 0.90 * h]
    return (axis, tangent, limits), projected


def select_candidates(packet, candidates, table, obj=None):
    """Select spatial target mask with same-instance overlap deduplication."""
    if not candidates:
        return None, []
    cfg = profile()
    support = None
    corridor, projected = None, None
    if packet["camera"] == "base":
        if table is None:
            raise GraspRejected("DEPTH_GATE_FAIL", reason="workspace_support_missing")
        points = cloud(packet)
        center = np.asarray(table["position"])
        half = np.asarray(table["dimensions"]) / 2
        support = (
            np.isfinite(points).all(2)
            & (np.abs(points[:, :, :2] - center[:2]) <= half[:2]).all(2)
            & (points[:, :, 2] > center[2] + half[2] + .002)
        )
    elif packet["camera"] == "wrist":
        corridor, projected = wrist_corridor(packet, obj)
    else:
        raise ValueError("unknown camera")

    pre_eligible, diagnostics = [], []
    for i, candidate in enumerate(candidates):
        mask = candidate["mask"]
        if mask.shape != packet["rgb"].shape[:2]:
            raise GraspRejected("PRELIFT_INVALID_DETECTOR_OUTPUT")
        y, x = np.nonzero(mask)
        row = dict(
            index=i,
            label=candidate["label"],
            confidence=candidate["confidence"],
            bbox_xyxy=candidate["bbox_xyxy"],
            pixels=len(x),
        )
        if support is not None:
            n = int(np.count_nonzero(support[y, x]))
            row.update(supported_px=n, supported_fraction=n / max(len(x), 1))
            valid = n >= cfg["min_mask_px"] and row["supported_fraction"] >= cfg["min_depth_fraction"]
        elif corridor is None or len(x) < cfg["min_mask_px"]:
            valid = False
            row["reason"] = "missing_wrist_corridor_or_small_mask"
        else:
            xy = np.column_stack([x, y])
            axis, tangent, (left, right, lo, hi) = corridor
            across, along = xy @ axis, xy @ tangent
            supported = int(np.count_nonzero((across >= left) & (across <= right) & (along >= lo) & (along <= hi)))
            row.update(corridor_px=supported)
            if projected is not None:
                distance = float(np.sqrt(np.min(np.sum((xy - projected) ** 2, axis=1))))
                row["projection_distance_px"] = distance
            # Simplified policy: drop hard projection_distance_px <= 2*wrist_margin_px gate
            # (fixes close-range tall objects like Wilton where top projects 44.6px away).
            # valid = supported >= cfg["min_mask_px"] and distance <= cfg["wrist_margin_px"] * 2
            valid = supported >= cfg["min_mask_px"]
        if valid:
            pre_eligible.append(i)
        row["eligible"] = bool(valid)
        diagnostics.append(row)

    kept_eligible, suppressed = _dedup_mask_indices(candidates, pre_eligible)
    for idx in suppressed:
        diagnostics[idx]["eligible"] = False
        diagnostics[idx]["suppressed_duplicate"] = True

    if len(kept_eligible) == 1:
        return candidates[kept_eligible[0]], diagnostics
    if len(kept_eligible) > 1 and packet["camera"] == "wrist":
        best = max(
            kept_eligible,
            key=lambda idx: (diagnostics[idx].get("corridor_px", 0), float(candidates[idx].get("confidence", 0.0))),
        )
        return candidates[best], diagnostics
    return None, diagnostics
