"""Tests for encoder-free base RGB-D gripper edge tracking and depth/dedup fallbacks."""
from __future__ import annotations

import math
import numpy as np

from jetmax_core import GearedJawGeometry
from jetmax_core.base_gripper_vision import (
    GreenBodyGripperEdgeProvider,
    YoloGripperEdgeProvider,
    green_gripper_mask,
)
from jetmax_core.prelift_models import GRIPPER_LABELS, YoloSegDetector
from jetmax_core.contour_candidates import dedup_overlapping_masks, depth_foreground_candidates
from jetmax_core.progressive_closure import ProgressiveClosure, closure_limits


def _synthetic_base_packet(left_y, right_y, *, cup_rgb=(77, 121, 21)):
    h, w = 120, 160
    K = np.array([[200.0, 0.0, 80.0], [0.0, 200.0, 60.0], [0.0, 0.0, 1.0]], dtype=float)
    pose = np.eye(4, dtype=float)
    rgb = np.full((h, w, 3), 180, dtype=np.uint8)
    xyz = np.full((h, w, 3), np.nan, dtype=np.float64)
    # Place left finger (y > 0) and right finger (y < 0) in camera/base coordinates around tcp=[0.20, 0.0, 0.14]
    # Note optical==base here: xyz[:, :, 2] is z in base frame when we set pose accordingly; instead populate cloud cache or depth:
    # With pose=eye(4), optical z == base z. Put pixels directly via grid -> depth and overwrite base_from_optical=I so x,y,z map directly.
    for row in range(30, 80):
        z = 0.140 + (row - 30) * 0.001  # 0.140 .. 0.189 (inside finger envelope below pivot_z=0.206)
        for col in range(45, 70):
            # Left finger around across = left_y .. left_y + 0.015
            frac = (col - 45) / 24.0
            y = left_y + frac * 0.015
            rgb[row, col] = (19, 76, 22)  # exact simulated gripper green
            xyz[row, col] = (0.20, y, z)
        for col in range(90, 115):
            frac = (col - 90) / 24.0
            y = right_y - frac * 0.015
            rgb[row, col] = (19, 76, 22)
            xyz[row, col] = (0.20, y, z)
        # Yellow-green cup (065-c_cups mean_rgb=(77, 121, 21)) sitting right between fingers
        for col in range(72, 88):
            frac = (col - 72) / 15.0
            rgb[row, col] = cup_rgb
            xyz[row, col] = (0.20, -0.015 + frac * 0.030, z)
    return {
        'camera': 'base',
        'rgb': rgb,
        'depth': np.full((h, w), 0.25, dtype=np.float64),
        'K': K,
        'base_from_optical': pose,
        '_target_cache': {'points_base': xyz},
    }


def test_green_gripper_mask_rejects_yellow_green_cup():
    rgb = np.zeros((10, 20, 3), dtype=np.uint8)
    rgb[:, :10] = (19, 76, 22)   # Gripper green (r/g = 0.25)
    rgb[:, 10:] = (77, 121, 21)  # 065-c cup green (r/g = 0.64)
    mask = green_gripper_mask(rgb)
    assert mask[:, :10].all()
    assert not mask[:, 10:].any()


def test_base_gripper_provider_tracks_span_and_stalls_without_encoder():
    geom = GearedJawGeometry()
    provider = GreenBodyGripperEdgeProvider()
    tcp = np.array([0.20, 0.0, 0.14])

    p0 = _synthetic_base_packet(0.025, -0.025)
    m0 = provider.measure(p0, tcp, 0.0, geom)
    assert m0['valid'] and abs(m0['outer_span_m'] - 0.080) < 0.002

    p1 = _synthetic_base_packet(0.021, -0.021)
    m1 = provider.measure(p1, tcp, 0.0, geom)
    assert m1['valid'] and m0['outer_span_m'] - m1['outer_span_m'] > 0.006

    # Stalled against object despite smaller commanded width (2 flat steps OR 1 flat step + touch)
    p2 = _synthetic_base_packet(0.0208, -0.0208)
    p3 = _synthetic_base_packet(0.0207, -0.0207)
    m2_no_touch = provider.measure(p2, tcp, 0.0, geom)
    obj_mask = np.zeros((120, 160), dtype=bool)
    obj_mask[30:80, 72:88] = True
    m3_touch = provider.measure(p3, tcp, 0.0, geom, obj_mask=obj_mask)

    limits = closure_limits({'width_m': 0.036, 'rim_width_m': 0.044}, 0.036, geom)
    closure = ProgressiveClosure(limits, geom, {'stall_source': 'base_vision'}, contact_geometry={'top_m': 0.2, 'table_m': 0.09, 'pad_height_m': 0.012})
    assert not closure.observe_base_vision(0.060, m0)
    assert not closure.observe_base_vision(0.056, m1)
    assert not closure.observe_base_vision(0.052, m2_no_touch)  # 1 flat step without touch waits for 2nd flat step
    assert closure.observe_base_vision(0.048, m3_touch)
    assert closure.stalled


def test_dedup_and_depth_foreground_fallback():
    m1 = np.zeros((40, 40), dtype=bool)
    m1[5:25, 5:25] = True
    m_dup = np.zeros((40, 40), dtype=bool)
    m_dup[8:22, 8:22] = True  # fully inside m1 -> suppressed duplicate
    m_other = np.zeros((40, 40), dtype=bool)
    m_other[5:25, 28:38] = True  # spatially separate instance -> kept
    kept = dedup_overlapping_masks([
        {'mask': m_dup, 'confidence': 0.3},
        {'mask': m1, 'confidence': 0.9},
        {'mask': m_other, 'confidence': 0.8},
    ])
    assert len(kept) == 2
    assert kept[0]['confidence'] == 0.9 and kept[1]['confidence'] == 0.8

    pkt = _synthetic_base_packet(0.025, -0.025, cup_rgb=(150, 90, 60))
    table = {'id': 'table', 'position': [0.22, 0.0, 0.045], 'dimensions': [0.25, 0.30, 0.09]}
    excl = green_gripper_mask(pkt['rgb'])
    cands = depth_foreground_candidates(pkt, table, exclude_mask=excl, min_px=50)
    assert len(cands) == 1
    assert cands[0]['label'] == 'depth_foreground'


def test_yolo_gripper_provider_pure_and_polarity_invariant():
    geom = GearedJawGeometry()
    tcp = np.array([0.20, 0.0, 0.14])
    # _synthetic_base_packet puts pixels at cols 45..70 (+y, across > 0) and 90..115 (-y, across < 0).
    # Simulate real JetMax URDF polarity: gripper_left sits at across < 0, gripper_right sits at across > 0.
    p = _synthetic_base_packet(0.025, -0.025)
    left_mask = np.zeros((120, 160), dtype=bool)
    left_mask[30:80, 90:115] = True
    right_mask = np.zeros((120, 160), dtype=bool)
    right_mask[30:80, 45:70] = True

    class _FakeDetector:
        def __init__(self, items):
            self.items = items
            self.calls = []

        def candidates(self, rgb, shape, *, target_classes=None):
            self.calls.append((shape, tuple(target_classes or ())))
            return list(self.items)

    det_ok = _FakeDetector([
        {'label': 'gripper_left', 'confidence': 0.91, 'mask': left_mask},
        {'label': 'gripper_right', 'confidence': 0.88, 'mask': right_mask},
        {'label': 'gripper_right', 'confidence': 0.30, 'mask': np.zeros((120, 160), dtype=bool)},
    ])
    prov_ok = YoloGripperEdgeProvider(det_ok, conf_min=0.25)
    res = prov_ok.measure(p, tcp, 0.0, geom)
    assert res['valid'] and res['source'] == 'base_yolo_gripper'
    assert abs(res['outer_span_m'] - 0.080) < 0.002
    assert det_ok.calls == [('cup', ('gripper_left', 'gripper_right'))]

    # Missing one finger MUST return valid=False even though bright green gripper pixels exist in rgb (NO HSV fallback).
    det_partial = _FakeDetector([
        {'label': 'gripper_left', 'confidence': 0.92, 'mask': left_mask},
        {'label': 'gripper_right', 'confidence': 0.12, 'mask': right_mask},  # below conf_min
    ])
    miss = YoloGripperEdgeProvider(det_partial, conf_min=0.25).measure(p, tcp, 0.0, geom)
    assert not miss['valid']
    assert miss['reason'] == 'missing_yolo_gripper_mask'
    assert miss['has_left'] is True and miss['has_right'] is False


def test_prelift_models_gripper_routing_and_exclusion():
    class _FakeTorchTensor:
        def __init__(self, arr):
            self._arr = np.asarray(arr)

        def detach(self):
            return self

        def cpu(self):
            return self

        def numpy(self):
            return self._arr

        def item(self):
            return float(self._arr) if self._arr.ndim == 0 else self._arr.tolist()

        def tolist(self):
            return self._arr.tolist()

    class _FakeBox:
        def __init__(self, cls_idx, conf):
            self.cls = _FakeTorchTensor(np.array(cls_idx))
            self.conf = _FakeTorchTensor(np.array(conf))
            self.xyxy = [_FakeTorchTensor([0.0, 0.0, 5.0, 5.0])]

    class _FakePred:
        def __init__(self, names, items, hw=(16, 16)):
            self.names = names
            masks = np.array([m for _, _, m in items], dtype=np.float32) if items else np.zeros((0, *hw), dtype=np.float32)
            self.masks = type('M', (), {'data': _FakeTorchTensor(masks)})()
            self.boxes = [_FakeBox(c, conf) for c, conf, _ in items]

    class _FakeYolo:
        def __init__(self, names, raw_items):
            self.names = names
            self.raw_items = raw_items
            self.seen_classes = []

        def predict(self, **kwargs):
            cls_filter = kwargs.get('classes')
            self.seen_classes.append(cls_filter)
            items = [it for it in self.raw_items if cls_filter is None or it[0] in cls_filter]
            return [_FakePred(self.names, items)]

    m = np.ones((16, 16), dtype=bool)
    task_names = {0: 'sim_block', 1: 'sim_cylinder', 2: 'office_cup', 3: 'office_bottle', 4: 'small_carton'}
    grp_names = {**task_names, 5: 'gripper_left', 6: 'gripper_right'}
    coco_names = {0: 'person', 41: 'cup', 73: 'book'}

    det = object.__new__(YoloSegDetector)
    det.model = _FakeYolo(task_names, [(2, 0.9, m)])
    det.general = _FakeYolo(coco_names, [(41, 0.8, m)])
    det.gripper = _FakeYolo(grp_names, [(2, 0.85, m), (5, 0.95, m), (6, 0.90, m)])
    det.device = 'cpu'
    det.input_profile = 'task'
    det.supported_shapes = {'cup', 'bottle', 'carton', 'box', 'cylinder'}
    det.last = {}

    rgb = np.zeros((16, 16, 3), dtype=np.uint8)
    # Querying gripper labels routes specifically to the dedicated gripper head.
    g_out = det.candidates(rgb, 'cup', target_classes=['gripper_left', 'gripper_right'])
    assert [c['label'] for c in g_out] == ['gripper_left', 'gripper_right']
    assert det.last['head'] == 'gripper'

    # Class-agnostic query (target_classes=None) MUST exclude GRIPPER_LABELS even on a 7-class task head.
    det_single = object.__new__(YoloSegDetector)
    det_single.model = _FakeYolo(grp_names, [(2, 0.85, m), (5, 0.95, m), (6, 0.90, m)])
    det_single.general = det_single.model
    det_single.gripper = det_single.model
    det_single.device = 'cpu'
    det_single.input_profile = 'task'
    det_single.supported_shapes = {'cup', 'bottle', 'carton', 'box', 'cylinder'}
    det_single.last = {}
    o_out = det_single.candidates(rgb, 'cup')
    assert [c['label'] for c in o_out] == ['office_cup']
    assert all(c['label'] not in GRIPPER_LABELS for c in o_out)


def test_depth_foreground_z_cap_excludes_palm_above_object():
    pkt = _synthetic_base_packet(0.025, -0.025, cup_rgb=(150, 90, 60))
    # Inject non-green grey wrist/palm block at z=0.24 m directly above the cup (cup z <= 0.19 m, table top = 0.09 m)
    pkt['rgb'][5:20, 65:95] = (110, 112, 115)
    pkt['_target_cache']['points_base'][5:20, 65:95] = np.array([0.20, 0.0, 0.24])
    table = {'id': 'table', 'position': [0.22, 0.0, 0.045], 'dimensions': [0.25, 0.30, 0.09]}
    excl = green_gripper_mask(pkt['rgb'])
    cands = depth_foreground_candidates(pkt, table, exclude_mask=excl, min_px=50, z_max_above_m=0.11)
    assert len(cands) == 1
    assert not cands[0]['mask'][5:20, 65:95].any()
    assert cands[0]['mask'][30:80, 72:88].all()
