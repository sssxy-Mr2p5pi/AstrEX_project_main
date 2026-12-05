"""Score instance masks against separate, visible renderer labels after prediction."""
from collections import defaultdict
import numpy as np


def visible_masks(labels, scene):
    return [(i, obj['category'], labels == i)
            for i, obj in enumerate(scene['instances'], 1) if np.count_nonzero(labels == i) >= 12]


def score_masks(labels, scene, masks, selection):
    if not 0 <= selection + 1 <= len(masks):
        raise ValueError('invalid selected mask index')
    visible = visible_masks(labels, scene)
    identities = [i for i, _, _ in visible]
    requested = {i for i, name, _ in visible if name == scene['requested_class']}
    overlaps = np.zeros((len(masks), len(visible)), dtype=float)
    intersections = np.zeros(overlaps.shape, dtype=int)
    for n, prediction in enumerate(masks):
        if prediction.shape != labels.shape:
            raise ValueError('score mask resolution differs from RGB')
        for j, (_, _, mask) in enumerate(visible):
            intersections[n,j] = np.count_nonzero(prediction & mask)
            overlaps[n, j] = intersections[n,j] / np.count_nonzero(prediction | mask)
    # Match each physical instance at most once. Every visible requested object contributes to IoU.
    ordered = sorted(((overlaps[n,j], n, j) for n in range(len(masks))
                      for j in range(len(visible)) if identities[j] in requested), reverse=True)
    used_masks, assigned = set(), {}
    for value, n, j in ordered:
        if value > 0 and n not in used_masks and identities[j] not in assigned:
            assigned[identities[j]] = float(value)
            used_masks.add(n)
    ious = [assigned.get(i, 0.) for i in sorted(requested)]
    candidate_ids = [None] * len(masks)
    purities = [None] * len(masks)
    if visible:
        for n, mask in enumerate(masks):
            j = int(np.argmax(intersections[n]))
            purities[n] = float(intersections[n,j] / max(1, np.count_nonzero(mask)))
            if intersections[n,j] >= 12 and purities[n] > .5:
                candidate_ids[n] = identities[j]
    selected_id = candidate_ids[selection] if selection >= 0 else None
    matched = sum(iou >= .5 for iou in ious)
    return dict(visible_target_ids=sorted(requested), matched=matched, ious=ious,
                missed=len(requested)-matched, candidate_count=len(masks),
                background_fp=sum(not len(row) or float(np.max(row)) < .1 for row in overlaps),
                false_positives=len(masks)-matched, selected_index=selection, selected_id=selected_id,
                candidate_ids=candidate_ids, selected_pixel_purity=purities[selection] if selection >= 0 else None,
                correct_single_selection=bool(scene['kind']=='single' and selected_id in requested))


def rejection_decision(scene, outcome, masks):
    """Credit a refusal only when the accepted evidence supports the stated reason."""
    if not masks:
        return 'other_no_descent'
    last = masks[-1]
    if scene['kind'] == 'absent':
        empty = all(m['selected_index'] < 0 and not m['visible_target_ids'] and
                    m['reason'] in ('no_detection', 'no_spatially_supported_target') for m in masks)
        return 'correct_absence_rejection' if outcome == 'PRELIFT_TARGET_NOT_VISIBLE' and empty else 'other_no_descent'
    if scene['kind'] == 'ambiguous':
        confirmed = (last['reason'] == 'ambiguous_detections' and last['selected_index'] < 0 and
                     len(set(last['eligible_ids']).intersection(last['visible_target_ids'])) >= 2)
        return 'correct_ambiguity_rejection' if confirmed else 'ambiguity_withheld_unresolved'
    if outcome == 'OBJECT_WIDER_THAN_GRIPPER':
        if scene['role'] == 'oversize' and last['correct_single_selection']:
            return 'correct_width_rejection'
        return 'unconfirmed_width_rejection'
    if outcome in ('PRELIFT_TARGET_NOT_VISIBLE', 'WRIST_TARGET_OBSERVATION_INSUFFICIENT',
                   'WRIST_OCCLUDED', 'DEPTH_GATE_FAIL', 'DEPTH_CLEARANCE_FAIL', 'SERVO_NOT_CONVERGED'):
        return 'visual_rejection'
    return 'other_no_descent'


def group_mask_scores(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row['policy'], row['camera'], row['category']].append(row)
    out = []
    for (policy, camera, category), group in sorted(groups.items()):
        ious = [iou for r in group for iou in r['ious']]
        singles = [r for r in group if r['kind']=='single' and r['visible_target_ids']]
        errors = [r['center_error_mm'] for r in singles
                  if r['correct_single_selection'] and r.get('center_error_mm') is not None]
        out.append(dict(policy=policy, camera=camera, category=category, frames=len(group),
            visible_instances=len(ious), matched_iou50=sum(r['matched'] for r in group),
            mean_mask_iou=float(np.mean(ious)) if ious else None,
            median_mask_iou=float(np.median(ious)) if ious else None,
            center_samples=len(errors), center_median_mm=float(np.median(errors)) if errors else None,
            center_p95_mm=float(np.percentile(errors, 95)) if errors else None,
            visible_single_frames=len(singles), correct_selected=sum(r['correct_single_selection'] for r in singles),
            misses=sum(r['missed'] for r in group), background_fp=sum(r['background_fp'] for r in group),
            false_positives=sum(r['false_positives'] for r in group)))
    return out
