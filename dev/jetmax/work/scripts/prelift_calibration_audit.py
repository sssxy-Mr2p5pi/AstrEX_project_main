#!/usr/bin/env python3
"""Compare frozen simulated wrist gauges with timestamp-aligned Isaac samples.

Read-only inspection of engine files. Physical width is an evaluation reference,
not a sensor input or proof that a real PWM2 servo can report its position.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'python'))
from jetmax_core.prelift_vision import observe_wrist
from jetmax_core.visual_grasp_perception import region
from prelift_eval import load_packet


def digest(raw):return hashlib.sha256(raw).hexdigest()


def audit(calibration, matrices, output):
    calibration=Path(calibration).resolve(strict=True)
    raw=calibration.read_bytes();cal=json.loads(raw)
    rows=[];sources=[]
    for matrix in matrices:
        for case in sorted(path for path in Path(matrix).iterdir() if path.is_dir()):
            path=case/'physical_samples.jsonl'
            if not path.is_file():continue
            source=path.read_bytes();physical=[]
            for line in source.splitlines():
                try:physical.append(json.loads(line))
                except ValueError:pass  # An active run may end on an unfinished line.
            if not physical:continue
            sources.append(dict(path=str(path.resolve()),snapshot_bytes=len(source),snapshot_sha256=digest(source),
                final_result_present=(case/'result.json').is_file()))
            stamps=np.array([v['source_stamp'] for v in physical])
            widths=np.array([v['gripper_width_m'] for v in physical])
            seen=set()
            for frame in sorted((case/'vision').glob('*.npz')):
                packet=load_packet(frame)
                if packet['camera']!='wrist' or packet['frame_id'] in seen:continue
                seen.add(packet['frame_id'])
                index=int(np.argmin(abs(stamps-packet['sim_time'])))
                near=physical[index];skew=float(stamps[index]-packet['sim_time'])
                row=dict(matrix=Path(matrix).name,case=case.name,frame=packet['reference'],truth_skew_s=skew,
                    physical_reference=dict(source_stamp=near['source_stamp'],gripper_width_m=near['gripper_width_m'],
                        joint_positions={k:v for k,v in near['joint_positions'].items() if 'gripper' in k},
                        joint_velocities={k:v for k,v in near['joint_velocities'].items() if 'gripper' in k}))
                if abs(skew)>.03:
                    row.update(accepted_alignment=False,reason='no_near_synchronous_physical_sample');rows.append(row);continue
                try:
                    observation=observe_wrist(packet)
                    gap=observation['gap_px']
                    within=cal['gap_px'][0]<=gap<=cal['gap_px'][-1]
                    estimate=float(np.interp(gap,cal['gap_px'],cal['width_m'])) if within else None
                    interpolated=float(np.interp(packet['sim_time'],stamps,widths))
                    local=widths[abs(stamps-packet['sim_time'])<=.03]
                    markers={}
                    for color in ('cyan','magenta'):
                        y,x=np.nonzero(region(packet,color,'not_visible'))
                        markers[color]=dict(pixels=len(x),bbox_xyxy=[int(x.min()),int(y.min()),int(x.max()+1),int(y.max()+1)],
                            centroid_uv=[float(x.mean()),float(y.mean())],x_95_percentile=float(np.percentile(x,95)))
                    row.update(accepted_alignment=True,gap_px=gap,within_calibration_range=within,
                        calibrated_width_m=estimate,physical_interpolated_width_m=interpolated,
                        error_mm=(estimate-interpolated)*1000 if estimate is not None else None,
                        local_physical_width_span_mm=float(np.ptp(local)*1000) if len(local) else None,
                        markers=markers,between_pads=observation['between_pads'])
                except Exception as exc:
                    row.update(accepted_alignment=True,reason=getattr(exc,'code',type(exc).__name__))
                rows.append(row)
    errors=np.array([r['error_mm'] for r in rows if r.get('error_mm') is not None])
    summary=dict(n_packets=len(rows),n_in_range=len(errors),median_error_mm=float(np.median(errors)) if len(errors) else None,
        p95_absolute_error_mm=float(np.percentile(abs(errors),95)) if len(errors) else None,
        maximum_absolute_error_mm=float(abs(errors).max()) if len(errors) else None,
        n_absolute_error_over_2mm=int((abs(errors)>2).sum()))
    report=dict(schema='jetmax.wrist_calibration_cross_engine_audit.v1',calibration_path=str(calibration),
        calibration_sha256=digest(raw),calibration_status={k:cal.get(k) for k in ('source','usable','empty_gap_px')},
        calibration_point_count=len(cal['gap_px']),physical_sources=sources,summary=summary,rows=rows,
        limitations=['Simulated gauge-to-Isaac consistency only; no real PWM2 position feedback.',
            'Calibration is not accepted here; reflectance/occlusion may bias marker edges.',
            'Physical references are retained only for independent evaluation, never control decisions.'])
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    (output/'comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(summary))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--calibration',type=Path,required=True);p.add_argument('--matrix',type=Path,action='append',required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();audit(a.calibration,a.matrix,a.output)
