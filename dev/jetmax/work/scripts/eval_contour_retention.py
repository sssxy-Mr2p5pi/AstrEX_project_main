"""Compare unchanged and transferred classifiers on identically decoded office frames."""
import argparse
import hashlib
import json
from pathlib import Path

import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'python'))
from jetmax_core.contour_candidates import predict_options

import cv2
import numpy as np
from ultralytics import YOLO

LABELS = ("cup", "keyboard", "tv", "chair")


def predict(yolo,bgr,device,head='historical_retention'):
    result = yolo.predict(bgr,device=device,**predict_options(head),verbose=False)[0]
    return [(result.names[int(box.cls.item())],float(box.conf.item()),mask.cpu().numpy().astype(bool))
            for box,mask in zip(result.boxes,result.masks.data if result.masks else ())]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("original","candidate","video","dataset","output"):
        p.add_argument(name,type=Path)
    p.add_argument("--device",default="0")
    p.add_argument('--general-head',type=Path,help='Preserved general checkpoint from the exported pair')
    args = p.parse_args()
    orig, candidate = YOLO(args.original),YOLO(args.candidate)
    general = YOLO(args.general_head) if args.general_head else candidate
    video = cv2.VideoCapture(str(args.video))
    size = int(video.get(cv2.CAP_PROP_FRAME_COUNT))
    frames, paired = [], {name:[] for name in LABELS}
    for idx in np.linspace(0,size-1,20,dtype=int):
        video.set(cv2.CAP_PROP_POS_FRAMES,int(idx))
        ok,bgr = video.read()
        if not ok: raise ValueError(f"missing frame {idx}")
        before, after = (predict(m,bgr,args.device) for m in (orig,general))
        frames.append(dict(frame=int(idx),sha256=hashlib.sha256(bgr.tobytes()).hexdigest()))
        used=set()
        for name,conf,mask in sorted(before,key=lambda v:-v[1]):
            if name not in paired: continue
            matches=[(np.count_nonzero(mask & other)/max(1,np.count_nonzero(mask | other)),i,c)
                     for i,(label,c,other) in enumerate(after) if label==name and i not in used]
            iou,i,c=max(matches,default=(0,-1,0))
            if iou>=.5: used.add(i)
            paired[name].append(dict(frame=int(idx),original=conf,candidate=c if iou>=.5 else 0.,iou=iou))
    video.release()
    scores={}
    for name,rows in paired.items():
        ratio=sum(r["candidate"] for r in rows)/sum(r["original"] for r in rows) if rows else None
        scores[name]=dict(baseline=len(rows),matched=sum(r["iou"]>=.5 for r in rows),confidence_ratio=ratio)
    passed=all(s["matched"]==s["baseline"] and s["baseline"] and s["confidence_ratio"]>=.95 for s in scores.values())
    simulation=[]
    for scene in json.loads((args.dataset/"manifest.json").read_text())["scenes"]:
        if scene["split"]!="val": continue
        for camera,view in scene["views"].items():
            p=Path(view["image"])
            bgr=cv2.imread(str(args.dataset/p))
            label="sim_cylinder" if scene["stage"]=="cylinder" else "sim_block"
            expected=cv2.imread(str(args.dataset/"masks"/"val"/p.name),0)>0
            out=predict(candidate,bgr,args.device,'task')
            matches=[np.count_nonzero(m & expected)/max(1,np.count_nonzero(m | expected)) for n,c,m in out if n==label and c>=.25]
            simulation.append(dict(group=scene["group"],stage=scene["stage"],hover=scene["hover"],camera=camera,
                target=bool(expected.any()),matches=len(matches),iou=max(matches,default=0.)))
    from run_fixed_wrist_campaign import atomic_json
    atomic_json(args.output,dict(original_sha256=hashlib.sha256(args.original.read_bytes()).hexdigest(),
        candidate_sha256=hashlib.sha256(args.candidate.read_bytes()).hexdigest(),frames=frames,matched_instances=paired,
        retention=scores,retention_pass=passed,general_sha256=hashlib.sha256((args.general_head or args.candidate).read_bytes()).hexdigest(),
        route_general="original" if args.general_head or not passed else "candidate",
        route_simulation="candidate",simulation=simulation))
    print(scores,passed)


if __name__=="__main__":
    main()


