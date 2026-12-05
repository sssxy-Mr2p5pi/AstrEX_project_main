"""Freeze and run the fixed-wrist A1/A2/A3 experiment with native per-attempt receipts."""
import argparse
from copy import deepcopy
from itertools import product
import json
import os
from pathlib import Path

from grasp_strategy_matrix import load_matrix
from run_fixed_wrist_campaign import (WORK,make_selection,create_campaign,snapshot_sources,run_campaign,
                                      load_campaign,summary,atomic_json)


def designs(matrix):
    original={c["id"]:c for c in matrix["cases"]}
    cells=[]
    for parent in ("M04","M05","M01","M02"):
        rect=parent in ("M04","M05")
        for yaw,mass,mu in product(([30,0,15,40] if rect else [45,0,15,30]),
                                   ([120,25,60] if rect else [120,60]),(.65,.45)):
            c=deepcopy(original[parent])
            c.update(parent=parent,yaw_deg=yaw,physics=dict(mu=mu,mass_kg=mass/1000),
                     id=f"{parent}-y{yaw}-g{mass}-f{mu:.2f}",expected="GRASP_PASS")
            cells.append(c)
    cells[1:1]=[deepcopy(original[n]) for n in ("S-EMPTY-1","S-SLIP-1","M09")]
    cases=[]
    for cell in cells:
        for group,effort,relief in (("A1",.30,False),("A2",.30,True),("A3lo",.45,True),("A3hi",.55,True)):
            cases.append(dict(cell,id=f"{group}-{cell['id']}",ablation=group,close_effort_nm=effort,
                              enable_relief_reclamp=relief,preload_m=.004 if relief else .003))
    return cases


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("command",choices=("prepare","run","status"))
    p.add_argument("root",type=Path)
    args=p.parse_args()
    root=args.root.resolve()
    if not root.is_relative_to(WORK/"artifacts/sim"): raise ValueError("simulation evidence directory required")
    if args.command=="prepare":
        matrix=load_matrix(WORK/"config/fixed_wrist_strategy.json")
        matrix["cases"]=designs(matrix)
        variants=[make_selection(matrix,[engine],[hz]) for engine,hz in (("mujoco",120),("isaac",120),("isaac",240))]
        selection=[]
        for group in zip(*variants):
            for task in group:
                task["index"]=len(selection)
                selection.append(task)
        extras=[WORK/matrix["strategy"][k] for k in ("contour_weights","retention_report")]
        extras+=[Path(os.environ["JETMAX_SIM_APPROVAL"]),Path(os.environ["JETMAX_SIM_DDS_PROFILE"]),
                 Path(os.environ["JETMAX_COCO_WEIGHTS"])]
        create_campaign(root,matrix,selection,snapshot_sources(extra=extras),max_infra_retries=1)
    elif args.command=="run":
        while True:
            status=run_campaign(root)
            if status["complete"]: break
            _,checkpoint=load_campaign(root)
            completed=[s["attempts"][-1] for s in checkpoint["tasks"].values() if s["attempts"]]
            if any(a.get("fault",{}).get("kind")=="integrity" for a in completed):
                raise RuntimeError("source or receipt integrity error")
    manifest,checkpoint=load_campaign(root,verify_sources=False)
    print(summary(manifest,checkpoint),flush=True)


if __name__=="__main__":
    main()

