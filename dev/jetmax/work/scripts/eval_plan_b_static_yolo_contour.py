"""Calibrate two external review cameras on separate gauges, then score 30 saved JPEGs."""
import argparse
import json
from pathlib import Path
import sys
import time

import cv2
import numpy as np

WORK=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(WORK/"python"))
from jetmax_core.yolo_contour_geometry import classify_jaw_state_contour


def marks(bgr):
    h,s,v=cv2.split(cv2.cvtColor(bgr,cv2.COLOR_BGR2HSV))
    regions=[(h>=83)&(h<=100)&(s>115)&(v>60),(h>=142)&(h<=163)&(s>115)&(v>65)]
    points=[]
    for mask in regions:
        n,labels,stats,_=cv2.connectedComponentsWithStats(mask.astype("uint8"),8)
        if n<2 or max(stats[1:,4])<8: raise ValueError("pad_not_visible")
        ys,xs=np.nonzero(labels==1+np.argmax(stats[1:,4]))
        points.append(np.column_stack((xs,ys)))
    return points


def separation(points):
    return abs(float(np.median(points[1][:,0])-np.median(points[0][:,0])))


def gauges(args):
    sys.path.insert(0,str(args.search_sim.resolve()))
    from qwen_joint_vision import GAPS_M,POSES,JetMaxEnv,render
    import mujoco
    calibration={}
    with JetMaxEnv(lock_base=True) as env,mujoco.Renderer(env.model,height=480,width=640) as renderer:
        for camera in POSES:
            rows=[]
            for mm in [0,5,12,20,35,45,55,70,85]:
                GAPS_M["unloaded_gauge"]=mm/1000
                distances=[]
                for repeat in (-2,8):
                    jpeg=render(renderer,env,camera,"unloaded_gauge",repeat)
                    bgr=cv2.imdecode(np.frombuffer(jpeg,np.uint8),1)
                    distances.append(separation(marks(bgr)))
                rows.append([float(np.mean(distances)),mm/1000])
            if np.any(np.diff(np.array(rows)[:,0])<=0):
                raise ValueError(f"non-monotone gauge for {camera}: {rows}")
            calibration[camera]=rows
    args.output.write_text(json.dumps(calibration,indent=2))


def score(args):
    from jetmax_core.prelift_models import YoloSegDetector
    net=YoloSegDetector(args.weights,device=args.device)
    net(np.zeros((480,640,3),np.uint8),"box")
    calibration=json.loads(args.gauges.read_text())
    rows=[]
    for path in sorted((args.archive/"final").glob("*.jpg")):
        camera=path.name.split("-")[0]
        bgr=cv2.imread(str(path))
        start=time.perf_counter()
        try:
            points=marks(bgr)
            x,width=np.array(calibration[camera]).T
            span=separation(points)
            if span<x[0]-3 or span>x[-1]+3: raise ValueError("outside_gauge")
            width=float(np.interp(span,x,width))
            result=net(cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB),"box")
            ratio=0.
            if result is not None:
                yy,xx=np.nonzero(result["mask"])
                mids=[np.median(p,axis=0) for p in points]
                left,right=sorted([m[0] for m in mids])
                # Both projected fingers bound the horizontal corridor. Only inspect
                # the contact-height slice witnessed by both pads in this external view.
                lo=min(np.percentile(p[:,1],5) for p in points)
                hi=max(np.percentile(p[:,1],95) for p in points)
                band=(lo<=yy)&(yy<=hi)
                if np.any(band) and band.sum()>=.12*len(xx):
                    ratio=float(np.mean((left-2<=xx[band])&(xx[band]<=right+2)))
            state=classify_jaw_state_contour(dict(width_m=width,overlap_ratio=ratio))
            detail=dict(span_px=span,width_m=width,overlap_ratio=ratio,model=net.last)
        except ValueError as exc:
            state=classify_jaw_state_contour({})
            detail=dict(error=str(exc))
        rows.append(dict(frame=path.name,**state,detail=detail,elapsed_ms=(time.perf_counter()-start)*1000))
    # Labels are loaded only after every pixel-only prediction is frozen.
    labels=json.loads((args.archive/"sim-labels.json").read_text())["labels"]
    for row in rows:
        row["truth"]=labels[row["frame"].split("-")[1]]
    args.output.write_text(json.dumps(rows,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest="op",required=True)
    cal=sub.add_parser("gauges")
    cal.add_argument("search_sim",type=Path)
    test=sub.add_parser("score")
    for name in ("weights","gauges","archive"):
        test.add_argument(name,type=Path)
    test.add_argument("--device",default="cpu")
    for cmd in (cal,test): cmd.add_argument("output",type=Path)
    args=p.parse_args()
    (gauges if args.op=="gauges" else score)(args)

