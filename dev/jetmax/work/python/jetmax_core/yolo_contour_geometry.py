"""Geometry measured from visible target and pad pixels. Axes are in image coordinates."""
import math
import cv2
import numpy as np


def extract_contour_obb(mask):
    mask = np.asarray(mask, dtype=np.uint8)
    if mask.ndim != 2:
        raise ValueError("expected 2D instance mask")
    parts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not parts or max(map(cv2.contourArea, parts)) < 4:
        raise ValueError("insufficient contour")
    outline = max(parts, key=cv2.contourArea)
    center, (a,b), angle = cv2.minAreaRect(outline)
    y, _ = np.nonzero(mask)
    return dict(short_px=min(a,b), long_px=max(a,b), center_xy=list(center),
                yaw_rad=math.radians(angle + (90 if a<b else 0)) % math.pi,
                top_px=float(np.percentile(y,2)), bottom_px=float(np.percentile(y,98)),area_px=len(y))


def pad_overlap(mask, axis, tangent, bounds, extent):
    y,x = np.nonzero(mask)
    if not len(x):
        return 0.
    xy = np.column_stack((x,y))
    across, along = xy@axis, xy@tangent
    return float(np.mean((across>=bounds[0]) & (across<=bounds[1]) &
                         (along>=extent[0]) & (along<=extent[1])))


def classify_jaw_state_contour(wrist_obs,min_object_overlap_ratio=.55):
    width = wrist_obs.get("width_m")
    ratio = wrist_obs.get("overlap_ratio")
    if width is None or not math.isfinite(width) or width<0:
        return dict(jaw_posture="unknown",gap_visible="uncertain",object_between_jaws=None)
    return dict(jaw_posture="closed" if width <= wrist_obs.get("closed_tolerance_m",.002) else "open",
                gap_visible="clear",object_between_jaws=None if ratio is None else ratio>=min_object_overlap_ratio)


def measure_prelift_contour_shift(t0_mask,t1_mask):
    a,b = (extract_contour_obb(mask) for mask in (t0_mask,t1_mask))
    return dict(top_shift_over_height=(a["top_px"]-b["top_px"])/max(1.,a["bottom_px"]-a["top_px"]),
                area_ratio=b["area_px"]/a["area_px"],
                yaw_shift_rad=(b["yaw_rad"]-a["yaw_rad"]+math.pi/2)%math.pi-math.pi/2)

