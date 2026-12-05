"""Calibrate the rendered wrist-marker gap at known unloaded jaw gauges."""
import argparse
import json
from pathlib import Path
import sys

WORK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(WORK/'python'))


def capture(out):
    import mujoco
    import numpy as np
    from jetmax_mujoco.camera import CameraRig
    from jetmax_core import geometry_from_spec
    from mujoco_matrix_model import make_model
    from fixed_wrist_model import fixed_profile
    from grasp_strategy_matrix import load_matrix,engine_task
    matrix=load_matrix(WORK/'config/fixed_wrist_strategy.json')
    scene,_=engine_task(matrix,matrix['cases'][0])
    profile=json.loads(fixed_profile(WORK/'config/robot_profile.json',matrix['strategy']))
    out.mkdir(parents=True,exist_ok=False)
    model,data=make_model(WORK,out,scene,profile)
    geometry=geometry_from_spec(profile['gripper_geometry'])
    rig=CameraRig(model)
    try:
        for i,mm in enumerate((0,5,12,20,25,30,35,40,45,50,60,65,75,85,95,110)):
            q=geometry.width_to_joint(mm/1000)
            for joint,position in [('gripper_drive',q),('gripper_opposite',-q)]:
                data.qpos[model.joint(joint).qposadr[0]]=position
            mujoco.mj_forward(model,data)
            frame=rig.capture(data,'wrist',frame_id=i+1)
            np.savez_compressed(out/f'gauge-{mm:03d}.npz',width_m=mm/1000,
                **{name:frame[name] for name in ('rgb','camera','K','base_from_optical','frame_id')})
    finally:
        rig.close()


def measure(out):
    import numpy as np
    from jetmax_core.prelift_vision import observe_wrist
    from jetmax_core.visual_grasp_perception import GraspRejected
    widths,pixels,failures=[],[],[]
    empty_measurement=None
    for p in sorted(out.glob('gauge-*.npz')):
        with np.load(p,allow_pickle=False) as values:
            packet=dict(values)
            packet.update(camera='wrist',sim_time=0.,capture_monotonic=0.)
            w=float(packet.pop('width_m'))
            try:
                gap=float(observe_wrist(packet)['gap_px'])
            except GraspRejected as exc:
                if w!=0 or exc.code!='PRELIFT_PAD_GAP_INVALID':
                    failures.append(dict(width_m=w,reason=exc.code))
                    continue
                # Both marked edges remain visible at the independently set zero gauge.
                from jetmax_core.visual_grasp_perception import region
                left,right=[np.argwhere(region(packet,color,'MISSING_MARKER'))[:,::-1] for color in ('cyan','magenta')]
                axis=right.mean(0)-left.mean(0)
                norm=float(np.linalg.norm(axis))
                if norm<=0:
                    raise ValueError('Unobservable empty gauge')
                axis/=norm
                signed=float(np.percentile(right@axis,5)-np.percentile(left@axis,95))
                if signed>0:
                    raise ValueError('Expected overlapping marker edges on the empty gauge')
                gap=0.
                empty_measurement=dict(signed_px=signed,color_pixel_counts=[len(left),len(right)])
        widths.append(w)
        pixels.append(gap)
    usable=(len(widths)>=3 and widths[0]==0 and all(x<y for x,y in zip(pixels,pixels[1:])))
    record=dict(source='sim_mujoco_unloaded_static_gauges',width_m=widths,gap_px=pixels,
                empty_measurement=empty_measurement,empty_gap_px=pixels[0] if widths and widths[0]==0 else None,usable=usable,rejections=failures)
    if usable:
        # Held-out interior knots: predict each width by interpolation from its neighbors.
        record['loo_error_m']=[float(abs(np.interp(pixels[i],[pixels[i-1],pixels[i+1]],[widths[i-1],widths[i+1]])-widths[i])) for i in range(1,len(widths)-1)]
        record['usable']=max(record['loo_error_m'],default=1.)<=.0015
    (out/'gap-calibration.json').write_text(json.dumps(record,indent=2)+'\n')
    print(json.dumps(record))
    return record

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=('capture','measure'));p.add_argument('out',type=Path)
    a=p.parse_args()
    if a.mode=='capture':
        capture(a.out)
    else:
        measure(a.out)
