"""Quantitative 2D px and 3D mm edge-offset audit of the 7-class YOLO-seg model on 40 val frames."""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

WORK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORK / 'python'))
sys.path.insert(0, str(WORK / 'scripts'))

from jetmax_core import geometry_from_spec
from jetmax_core.contour_candidates import dedup_overlapping_masks
from jetmax_core.prelift_models import YoloSegDetector
from jetmax_core.visual_grasp_perception import cloud


def _safe_stats(vals: list[float]) -> dict:
    arr = [float(v) for v in vals if math.isfinite(v)]
    if not arr:
        return {'count': 0, 'p50': None, 'p90': None, 'mean': None}
    return {
        'count': len(arr),
        'p50': float(np.percentile(arr, 50)),
        'p90': float(np.percentile(arr, 90)),
        'mean': float(np.mean(arr)),
    }


def _mask_iou(a: np.ndarray | None, b: np.ndarray | None) -> float | None:
    if a is None or b is None:
        return None
    union = int(np.count_nonzero(a | b))
    if union == 0:
        return None
    return float(np.count_nonzero(a & b) / union)


def _extract_edges(packet, left_mask, right_mask, obj_mask, tcp_xyz, heading, geometry):
    """Extract polarity-invariant 3D (across, m) and 2D (u, px) edges in the lower 45 mm finger band."""
    if left_mask is None or right_mask is None:
        return None
    xyz = cloud(packet)
    fin = np.isfinite(xyz).all(2)
    l_valid = fin & left_mask
    r_valid = fin & right_mask
    tcp = np.asarray(tcp_xyz, dtype=float)
    axis = np.array([math.cos(heading), math.sin(heading)], dtype=float)
    normal = np.array([-axis[1], axis[0]], dtype=float)
    rel = xyz[:, :, :2] - tcp[:2]
    along = rel @ axis
    across = rel @ normal
    pivot_z = float(tcp[2]) + geometry.tcp_down - geometry.pivot_depth
    z_ok = (xyz[:, :, 2] >= float(tcp[2]) - 0.030) & (xyz[:, :, 2] <= pivot_z - 0.002)
    ab_ok = (np.abs(along) <= 0.060) & (np.abs(across) <= 0.105)
    env_l = l_valid & z_ok & ab_ok
    env_r = r_valid & z_ok & ab_ok
    z_all = xyz[env_l | env_r, 2]
    if len(z_all) < 30:
        return None
    z_lo = float(np.percentile(z_all, 2))
    z_hi = z_lo + 0.045
    band_l = env_l & (xyz[:, :, 2] >= z_lo) & (xyz[:, :, 2] <= z_hi)
    band_r = env_r & (xyz[:, :, 2] >= z_lo) & (xyz[:, :, 2] <= z_hi)
    if int(np.count_nonzero(band_l)) < 15 or int(np.count_nonzero(band_r)) < 15:
        return None

    ac_l = across[band_l]
    ac_r = across[band_r]
    if float(np.median(ac_l)) >= float(np.median(ac_r)):
        ac_pos, ac_neg = ac_l, ac_r
        mask_pos, mask_neg = band_l, band_r
    else:
        ac_pos, ac_neg = ac_r, ac_l
        mask_pos, mask_neg = band_r, band_l

    pos_inner = float(np.percentile(ac_pos, 5))
    pos_outer = float(np.percentile(ac_pos, 95))
    neg_inner = float(np.percentile(ac_neg, 95))
    neg_outer = float(np.percentile(ac_neg, 5))

    # Image column edges inside the lower band (sorted by actual u polarity).
    _, u_l = np.where(band_l)
    _, u_r = np.where(band_r)
    side_a = {'label': 'left', 'u_lo': float(np.percentile(u_l, 5)), 'u_hi': float(np.percentile(u_l, 95))}
    side_b = {'label': 'right', 'u_lo': float(np.percentile(u_r, 5)), 'u_hi': float(np.percentile(u_r, 95))}
    if np.median(u_l) <= np.median(u_r):
        img_l, img_r = side_a, side_b
    else:
        img_l, img_r = side_b, side_a

    # Map edges cleanly per semantic label ('gripper_left' / 'gripper_right')
    res = dict(
        outer_span_m=pos_outer - neg_outer,
        inner_gap_m=pos_inner - neg_inner,
        img_left_outer_u=img_l['u_lo'],
        img_left_inner_u=img_l['u_hi'],
        img_right_inner_u=img_r['u_lo'],
        img_right_outer_u=img_r['u_hi'],
        obj_2d=None,
        obj_3d=None,
        clearance_pos_m=None,
        clearance_neg_m=None,
    )

    if obj_mask is not None:
        o_valid = fin & obj_mask
        o_band = o_valid & (np.abs(along) <= 0.060) & (xyz[:, :, 2] >= z_lo) & (xyz[:, :, 2] <= z_hi)
        if int(np.count_nonzero(o_band)) >= 15:
            ac_o = across[o_band]
            o_pos = float(np.percentile(ac_o, 95))
            o_neg = float(np.percentile(ac_o, 5))
            res['obj_3d'] = (o_neg, o_pos)
            res['clearance_pos_m'] = pos_inner - o_pos
            res['clearance_neg_m'] = o_neg - neg_inner
        _, u_o = np.where(obj_mask)
        if len(u_o) >= 20:
            res['obj_2d'] = (float(np.percentile(u_o, 5)), float(np.percentile(u_o, 95)))
    return res


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('dataset', type=Path)
    p.add_argument('training', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--preview', type=Path, default=None)
    p.add_argument('--device', default='0')
    p.add_argument('--conf', type=float, default=0.25)
    args = p.parse_args()

    heads = json.loads((args.training / 'heads.json').read_text())
    manifest = json.loads((args.dataset / 'manifest.json').read_text())
    val_rows = [r for r in manifest['scenes'] if r['split'] == 'val']
    if len(val_rows) != 40:
        raise RuntimeError(f'expected 40 val rows, got {len(val_rows)}')

    import_paths = sorted((WORK / 'artifacts/sim/20261204-office-formal-w4qhhu83/historical').glob('attempts/*/*/*/import.json'))
    profile = json.loads((import_paths[0].parent.parent / 'fixed_wrist/robot_profile.json').read_text())
    geometry = geometry_from_spec(profile['gripper_geometry'])

    detector = YoloSegDetector(
        heads['task_checkpoint'],
        general_weights=heads['general_checkpoint'],
        gripper_weights=heads.get('gripper_checkpoint'),
        device=args.device,
        input_profile='task',
    )
    detector.warmup(2)

    records = []
    preview_candidates = []
    for row in val_rows:
        stem = f'{row["id"]}-base'
        with np.load(args.dataset / 'sensor/val' / f'{stem}.npz', allow_pickle=False) as raw:
            packet = {k: raw[k] for k in raw.files}
        with np.load(args.dataset / 'scorer/val' / f'{stem}.npz', allow_pickle=False) as raw:
            gt_obj = raw['obj_mask'].astype(bool)
            gt_left = raw['left_mask'].astype(bool)
            gt_right = raw['right_mask'].astype(bool)

        rgb = packet['rgb']
        g_cands = [
            c for c in detector.candidates(rgb, 'cup', target_classes=['gripper_left', 'gripper_right'])
            if float(c['confidence']) >= args.conf
        ]
        pred_left_c = max((c for c in g_cands if c['label'] == 'gripper_left'), key=lambda c: c['confidence'], default=None)
        pred_right_c = max((c for c in g_cands if c['label'] == 'gripper_right'), key=lambda c: c['confidence'], default=None)
        pred_left = pred_left_c['mask'] if pred_left_c is not None else None
        pred_right = pred_right_c['mask'] if pred_right_c is not None else None

        # Verify GRIPPER_LABELS are excluded when target_classes=None
        raw_obj_cands = detector.candidates(rgb, row['category'])
        if any(c['label'] in ('gripper_left', 'gripper_right') for c in raw_obj_cands):
            raise RuntimeError(f'GRIPPER_LABELS leaked into class-agnostic query on {stem}')
        o_cands = dedup_overlapping_masks([c for c in raw_obj_cands if float(c['confidence']) >= args.conf])
        pred_obj_c = max(o_cands, key=lambda c: _mask_iou(c['mask'], gt_obj) or 0.0, default=None)
        pred_obj = pred_obj_c['mask'] if pred_obj_c is not None else None

        iou_left = _mask_iou(pred_left, gt_left)
        iou_right = _mask_iou(pred_right, gt_right)
        iou_obj = _mask_iou(pred_obj, gt_obj)

        tcp_xyz = packet['tcp_xyz']
        heading = float(packet['heading_rad'])
        true_width_m = float(packet['true_width_m'])

        gt_e = _extract_edges(packet, gt_left, gt_right, gt_obj, tcp_xyz, heading, geometry)
        pr_e = _extract_edges(packet, pred_left, pred_right, pred_obj, tcp_xyz, heading, geometry)

        rec = dict(
            id=row['id'],
            phase=row['phase'],
            category=row['category'],
            asset_id=row['asset_id'],
            true_width_mm=true_width_m * 1000.0,
            detected_left=pred_left is not None,
            detected_right=pred_right is not None,
            detected_both=bool(pred_left is not None and pred_right is not None),
            detected_obj=pred_obj is not None,
            conf_left=float(pred_left_c['confidence']) if pred_left_c else None,
            conf_right=float(pred_right_c['confidence']) if pred_right_c else None,
            obj_label=pred_obj_c['label'] if pred_obj_c else None,
            iou_left=iou_left,
            iou_right=iou_right,
            iou_obj=iou_obj,
        )
        if gt_e is not None and pr_e is not None:
            rec.update(
                gt_outer_span_mm=gt_e['outer_span_m'] * 1000.0,
                pred_outer_span_mm=pr_e['outer_span_m'] * 1000.0,
                outer_span_err_mm=abs(pr_e['outer_span_m'] - gt_e['outer_span_m']) * 1000.0,
                outer_span_signed_mm=(pr_e['outer_span_m'] - gt_e['outer_span_m']) * 1000.0,
                inner_gap_err_mm=abs(pr_e['inner_gap_m'] - gt_e['inner_gap_m']) * 1000.0,
                inner_gap_signed_mm=(pr_e['inner_gap_m'] - gt_e['inner_gap_m']) * 1000.0,
                px_left_outer_err=abs(pr_e['img_left_outer_u'] - gt_e['img_left_outer_u']),
                px_left_inner_err=abs(pr_e['img_left_inner_u'] - gt_e['img_left_inner_u']),
                px_right_inner_err=abs(pr_e['img_right_inner_u'] - gt_e['img_right_inner_u']),
                px_right_outer_err=abs(pr_e['img_right_outer_u'] - gt_e['img_right_outer_u']),
            )
            if gt_e['obj_2d'] and pr_e['obj_2d']:
                rec['px_obj_left_err'] = abs(pr_e['obj_2d'][0] - gt_e['obj_2d'][0])
                rec['px_obj_right_err'] = abs(pr_e['obj_2d'][1] - gt_e['obj_2d'][1])
            if gt_e['clearance_pos_m'] is not None and pr_e['clearance_pos_m'] is not None:
                rec['clearance_pos_err_mm'] = abs(pr_e['clearance_pos_m'] - gt_e['clearance_pos_m']) * 1000.0
                rec['clearance_neg_err_mm'] = abs(pr_e['clearance_neg_m'] - gt_e['clearance_neg_m']) * 1000.0
        records.append(rec)

        if args.preview is not None:
            vis = rgb[:, :, ::-1].copy()
            for mask, col in ((gt_left, (180, 180, 180)), (gt_right, (180, 180, 180)), (gt_obj, (140, 200, 140))):
                cnt, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(vis, cnt, -1, col, 1)
            for mask, col in ((pred_left, (255, 0, 255)), (pred_right, (255, 220, 0)), (pred_obj, (0, 215, 255))):
                if mask is not None:
                    cnt, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                    cv2.drawContours(vis, cnt, -1, col, 2)
            span_txt = f'span_err={rec["outer_span_err_mm"]:.1f}mm' if 'outer_span_err_mm' in rec else 'NO_EDGE'
            cv2.putText(vis, f'{row["id"]} {row["phase"]}', (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)
            cv2.putText(vis, span_txt, (10, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 255), 2)
            preview_candidates.append((row['phase'], row['id'], vis))

    def summarize(items: list[dict]) -> dict:
        n = len(items)
        return dict(
            count=n,
            left_recall=sum(r['detected_left'] for r in items) / n if n else None,
            right_recall=sum(r['detected_right'] for r in items) / n if n else None,
            both_recall=sum(r['detected_both'] for r in items) / n if n else None,
            obj_recall=sum(r['detected_obj'] for r in items) / n if n else None,
            iou_left=_safe_stats([r['iou_left'] for r in items if r['iou_left'] is not None]),
            iou_right=_safe_stats([r['iou_right'] for r in items if r['iou_right'] is not None]),
            iou_obj=_safe_stats([r['iou_obj'] for r in items if r['iou_obj'] is not None]),
            outer_span_err_mm=_safe_stats([r['outer_span_err_mm'] for r in items if 'outer_span_err_mm' in r]),
            outer_span_signed_mm=_safe_stats([r['outer_span_signed_mm'] for r in items if 'outer_span_signed_mm' in r]),
            inner_gap_err_mm=_safe_stats([r['inner_gap_err_mm'] for r in items if 'inner_gap_err_mm' in r]),
            inner_gap_signed_mm=_safe_stats([r['inner_gap_signed_mm'] for r in items if 'inner_gap_signed_mm' in r]),
            clearance_err_mm=_safe_stats(
                [r[k] for r in items for k in ('clearance_pos_err_mm', 'clearance_neg_err_mm') if k in r]
            ),
            px_left_outer_err=_safe_stats([r['px_left_outer_err'] for r in items if 'px_left_outer_err' in r]),
            px_left_inner_err=_safe_stats([r['px_left_inner_err'] for r in items if 'px_left_inner_err' in r]),
            px_right_inner_err=_safe_stats([r['px_right_inner_err'] for r in items if 'px_right_inner_err' in r]),
            px_right_outer_err=_safe_stats([r['px_right_outer_err'] for r in items if 'px_right_outer_err' in r]),
            px_obj_edge_err=_safe_stats(
                [r[k] for r in items for k in ('px_obj_left_err', 'px_obj_right_err') if k in r]
            ),
        )

    by_phase = defaultdict(list)
    for r in records:
        by_phase[r['phase']].append(r)

    report = dict(
        val_frames=len(records),
        conf_threshold=args.conf,
        overall=summarize(records),
        by_phase={phase: summarize(items) for phase, items in by_phase.items()},
        frames=records,
    )
    args.output.mkdir(parents=True, exist_ok=True)
    out_json = args.output / 'edge-audit.json'
    out_json.write_text(json.dumps(report, indent=2, allow_nan=False))

    if args.preview is not None and preview_candidates:
        priority = {'tight_touch': 0, 'pre_lift_occluded': 1, 'mid_close': 2, 'descend_open': 3, 'coarse_hover': 4}
        ordered = sorted(preview_candidates, key=lambda t: (priority.get(t[0], 9), t[1]))
        # Pick 2 per hardest phase + remaining to fill 8 tiles (2x4)
        chosen = []
        for ph in ('tight_touch', 'pre_lift_occluded', 'mid_close', 'descend_open'):
            chosen.extend([t[2] for t in ordered if t[0] == ph][:2])
        while len(chosen) < 8 and len(chosen) < len(ordered):
            chosen.append(ordered[len(chosen)][2])
        rows_img = [np.hstack(chosen[:4]), np.hstack(chosen[4:8])]
        args.preview.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(args.preview), np.vstack(rows_img))

    ov = report['overall']
    print(
        f"VAL AUDIT: left_rec={ov['left_recall']:.3f}, right_rec={ov['right_recall']:.3f}, "
        f"obj_rec={ov['obj_recall']:.3f}, outer_span_p50={ov['outer_span_err_mm']['p50']:.2f}mm "
        f"(p90={ov['outer_span_err_mm']['p90']:.2f}mm), inner_gap_p50={ov['inner_gap_err_mm']['p50']:.2f}mm",
        flush=True,
    )


if __name__ == '__main__':
    main()
