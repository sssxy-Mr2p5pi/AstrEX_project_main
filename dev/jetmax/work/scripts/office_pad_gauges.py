"""Measure the unloaded two-pad image scale in the same Isaac scene as the office dataset."""
import hashlib
import json

import numpy as np

GAUGES_MM = (0, 12, 30, 50, 75, 95, 110)


def gauge_scenes(template):
    fixture = dict(template['instances'][0], xy=[2.4, 2.4], offstage=True)
    return [dict(template, id=f'G{mm:03}', instances=[fixture], occlusion='hover', gauge_m=mm / 1000.)
            for mm in GAUGES_MM]


def save_gauge(folder, gap, rgb, k, pose, index):
    np.savez_compressed(folder/f'gauge-{round(gap * 1000):03}.npz', rgb=rgb, K=k,
                        base_from_optical=pose, width_m=gap, camera='wrist',
                        frame_id=index + 1, sim_time=(index + 1) / 30.)


def finish_gauges(folder, config):
    from jetmax_core.visual_grasp_perception import region

    reference = json.loads((config/'fixed_wrist_end_faces.json').read_text())
    lut = json.loads((config/'fixed_wrist_strategy.json').read_text())['strategy']['gap_width_calibration']
    rows = []
    for path in sorted(folder.glob('gauge-*.npz')):
        with np.load(path, allow_pickle=False) as raw:
            packet = dict(raw)
        if (list(packet['rgb'].shape[:2]) != reference['shape_hw'] or
                not np.allclose(packet['K'], reference['K'], atol=.1, rtol=0.)):
            raise ValueError(f'wrist gauge optics differ from the calibrated lens at {path}')
        left, right = [np.argwhere(region(packet, color, 'PRELIFT_PAD_NOT_VISIBLE'))[:, ::-1]
                       for color in ('cyan', 'magenta')]
        axis = right.mean(0) - left.mean(0)
        separation = np.linalg.norm(axis)
        if not np.isfinite(separation) or separation < 1:
            raise ValueError(f'unresolved pad centers at {path}')
        axis /= separation
        gap = float(max(0., np.percentile(right @ axis, 5) - np.percentile(left @ axis, 95)))
        width = float(packet['width_m'])
        expected = float(np.interp(width, lut['width_m'], lut['gap_px']))
        rows.append(dict(file=path.name, width_m=width, gap_px=gap, previous_gap_px=expected, delta_px=gap-expected,
                         left_pixels=len(left), right_pixels=len(right),
                         left_center_uv=left.mean(0).tolist(), right_center_uv=right.mean(0).tolist(),
                         sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    gaps = np.array([r['gap_px'] for r in rows])
    report = dict(source='Isaac unloaded fixed wrist', real_pad_measurement=None, shape_hw=reference['shape_hw'],
                  usable=[r['width_m'] for r in rows] == [mm / 1000 for mm in GAUGES_MM]
                  and bool(np.all(np.isfinite(gaps)) and np.all(np.diff(gaps)>0)), rows=rows)
    (folder/'readback.json').write_text(json.dumps(report, indent=2, allow_nan=False))
    if not report['usable']:
        raise ValueError('wrist unloaded gauge scale did not increase with aperture')


def load_gauge_calibration(path):
    raw = path.read_bytes()
    record = json.loads(raw)
    if not record['usable'] or record['source'] != 'Isaac unloaded fixed wrist':
        raise ValueError('office control requires measured simulation gauges')
    widths, gaps = [], []
    for mm, row in zip(GAUGES_MM, record['rows'], strict=True):
        measurement = path.with_name(f'gauge-{mm:03}.npz')
        if (row['file'] != measurement.name or row['width_m'] != mm / 1000 or
                row['sha256'] != hashlib.sha256(measurement.read_bytes()).hexdigest()):
            raise ValueError(f'office gauge evidence changed at {mm} mm')
        widths.append(row['width_m'])
        gaps.append(row['gap_px'])
    if not np.all(np.isfinite(gaps)) or not np.all(np.diff(gaps) > 0):
        raise ValueError('invalid measured gap curve')
    return dict(source=record['source'], sha256=hashlib.sha256(raw).hexdigest(),
                width_m=widths, gap_px=gaps)
