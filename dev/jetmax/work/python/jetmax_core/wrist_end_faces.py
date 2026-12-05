"""Infer each visible finger's inner edge from its calibrated, coloured end face."""
import cv2
import numpy as np

from .visual_grasp_perception import GraspRejected


def _marker_candidates(rgb, side):
    red, green, blue = np.moveaxis(rgb.astype(float), -1, 0)
    if side == 'left':
        mask = (blue > 80) & (blue > 1.45 * green) & (blue > 1.45 * red)
    else:
        mask = ((red > 80) & (green > 80) & (red > 1.45 * blue) & (green > 1.45 * blue)
                & (red < 2 * green) & (green < 1.6 * red))
    n, _, boxes, centers = cv2.connectedComponentsWithStats(mask.astype('uint8'), 8)
    for idx in range(1, n):
        x, y, width, height, count = boxes[idx]
        if count >= 6 and 0 < x < x + width < rgb.shape[1] and 0 < y < y + height < rgb.shape[0]:
            yield centers[idx], int(count)


def measured_pad_edges(packet, profile):
    rgb = packet['rgb']
    if (list(rgb.shape[:2]) != profile['shape_hw'] or
            not np.allclose(packet['K'], profile['K'], rtol=0., atol=.1)):
        raise GraspRejected('WRIST_END_FACE_CALIBRATION_MISMATCH')
    samples = profile['samples']
    widths = np.array([r['width'] for r in samples])
    edges, evidence = [], {}
    for side, sign in (('left', -1), ('right', 1)):
        rows = [r[side] for r in samples]
        centers = np.array([r['end_xy'] for r in rows])
        xs = sign * centers[:, 0]
        counts = np.array([r['count'] for r in rows])
        ys = np.array([r['y_span'] for r in rows])
        if (len(rows) < 3 or np.any(np.diff(xs) <= 0) or np.any(np.diff(widths) <= 0)
                or not np.isfinite(centers).all() or np.any(counts < 6)):
            raise GraspRejected('WRIST_END_FACE_CALIBRATION_INVALID')
        matches = []
        for center, count in _marker_candidates(rgb, side):
            x = sign * center[0]
            if not xs[0] <= x <= xs[-1]:
                continue
            area_ratio = count / np.interp(x, xs, counts)
            y_error = abs(center[1] - np.interp(x, xs, centers[:, 1]))
            if .5 <= area_ratio <= 2. and y_error <= 3.:
                matches.append((x, center, count, y_error))
        if len(matches) != 1:
            raise GraspRejected('WRIST_END_FACE_NOT_RESOLVED', side=side, candidates=len(matches))
        x, center, count, residual = matches[0]
        edge_x = np.interp(x, xs, [r['inner_x'] for r in rows])
        # Each side is recovered solely from that finger's visible end face.
        edges.append(np.array([[edge_x, np.interp(x, xs, ys[:, j])] for j in (0, 1)]))
        evidence[side] = dict(pixel=center.tolist(), pixels=count, vertical_error_px=float(residual),
                              reference_width_m=float(np.interp(x, xs, widths)))
    if abs(evidence['left']['reference_width_m'] - evidence['right']['reference_width_m']) > .004:
        raise GraspRejected('WRIST_END_FACES_DISAGREE')
    return edges, evidence
