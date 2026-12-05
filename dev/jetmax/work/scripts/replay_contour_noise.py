"""Replay each frozen v4 pair with clean and independently perturbed images; score after inference."""
import argparse
from collections import Counter
import functools
import hashlib
import json
from pathlib import Path
import sys

import cv2

WORK = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(WORK/"python"))
from jetmax_core.prelift_models import YoloSegDetector
from jetmax_core.prelift_vision import GraspRejected, compare_observations, inject_noise, summarize_frames
from prelift_eval import load_packet, independent_truth


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("archive","weights","output"):
        p.add_argument(name,type=Path)
    args=p.parse_args()
    cv2.setNumThreads(1)
    import torch
    torch.set_num_threads(2)
    net=YoloSegDetector(args.weights,device="0")
    config=json.loads((WORK/"config/fixed_wrist_strategy.json").read_text())["strategy"]
    signature=hashlib.sha256(b"".join(p.read_bytes() for p in
        [Path(__file__),WORK/"python/jetmax_core/prelift_vision.py",WORK/"python/jetmax_core/prelift_models.py",
         WORK/"python/jetmax_core/yolo_contour_geometry.py",args.weights,WORK/"config/fixed_wrist_strategy.json"])).hexdigest()
    args.output.mkdir(parents=True,exist_ok=True)
    paths=sorted(args.archive.glob("*/*/manifest.json"))
    if len(paths)!=316: raise ValueError(f"expected 316 manifests, found {len(paths)}")
    total=Counter()
    for index,path in enumerate(paths):
        out=args.output/(path.parent.parent.name+"-"+path.parent.name+".json")
        if out.is_file():
            report=json.loads(out.read_text())
            if report["signature"]!=signature: raise ValueError("replay source changed")
        else:
            sample,=json.loads(path.read_text())["samples"]
            cfg={**sample["config"],**config,"shape":sample["config"]["shape"]}
            raw={p:{c:[load_packet((path.parent/v).resolve()) for v in sample[p][c]] for c in ("base","wrist")}
                 for p in ("t0","t1")}
            cache={}
            def detect(rgb,shape):
                key=(shape,hashlib.sha256(memoryview(rgb).tobytes()).digest())
                if key not in cache: cache[key]=net(rgb,shape)
                return cache[key]
            rows=[]
            for level in ("clean","nominal","stress"):
                for seed in range(1 if level=="clean" else 10):
                    try:
                        batches=[]
                        for pi,phase in enumerate(("t0","t1")):
                            groups=[[inject_noise(pkt,level,1000*seed+100*pi+10*ci+i) for i,pkt in enumerate(raw[phase][camera])]
                                    for ci,camera in enumerate(("base","wrist"))]
                            batches.append(summarize_frames(*groups,cfg,detect))
                        decision=compare_observations(*batches,sample["lift_m"],cfg)
                        accepted,reason=decision["accepted"],decision["reason"]
                    except GraspRejected as ex:
                        accepted,reason=False,ex.code
                    rows.append(dict(level=level,seed=seed,accepted=accepted,reason=reason))
            refs=[dict(frames={k:[v["reference"] for v in packets] for k,packets in raw[phase].items()}) for phase in ("t0","t1")]
            truth=independent_truth(path.parent/sample["physical_samples"],*refs,sample["lift_m"])
            report=dict(signature=signature,source=str(path),truth=truth,rows=rows)
            tmp=out.with_suffix(".tmp")
            tmp.write_text(json.dumps(report))
            tmp.replace(out)
        for row in report["rows"]:
            total[(report["truth"]["status"],row["level"],row["accepted"])]+=1
        if (index+1)%10==0: print(index+1,len(paths),flush=True)
    (args.output/"summary.json").write_text(json.dumps([dict(truth=t,level=n,accepted=a,count=v) for (t,n,a),v in total.items()],indent=2))


if __name__=="__main__":
    main()

