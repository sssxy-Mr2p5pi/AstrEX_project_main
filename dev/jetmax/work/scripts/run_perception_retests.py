"""Run the frozen historical failures through the native controllers and original engine settings."""
import argparse
import hashlib
import json
import os
from pathlib import Path

from grasp_strategy_matrix import load_matrix
from run_fixed_wrist_campaign import WORK, create_campaign, load_campaign, make_selection, run_campaign, snapshot_sources, summary

COCO=Path('/home/sssxy/Projects/AstrbotEX/plugins/vision/yolo/models/yolov8n-seg.pt')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('stage',choices=('smoke','phase1','historical'))
    parser.add_argument('--status',action='store_true')
    args=parser.parse_args()
    run=args.run.resolve()
    if not run.is_relative_to(WORK/'artifacts/sim'):
        raise ValueError("simulation evidence directory required")
    frozen=run/'selection-review.json'
    audit=json.loads(frozen.read_text())
    old=Path(audit['source'])
    os.environ.update(JETMAX_SIM_APPROVAL=str(old/'simulation-approval.json'),JETMAX_SIM_DDS_PROFILE=str(old/'localhost-dds.xml'),
                      JETMAX_COCO_WEIGHTS=str(COCO),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
    root=run/args.stage
    if not root.exists() and not args.status:
        base=json.loads((old/'ablation/manifest.json').read_text())
        matrix,selection=base['matrix'],audit['selection']
        if args.stage=='historical':
            matrix=load_matrix(old/'office-v2/office.json')
            selection=make_selection(matrix,['isaac'],[120],cases=[c['case'] for c in audit['historical_office']])
        elif args.stage=='smoke':
            keys=('00035-isaac-120-A3hi-M04-y30-g60-f0.45','00000-mujoco-120-A1-M04-y30-g120-f0.65')
            selection=[next(t for t in selection if t['task_id']==key) for key in keys]
        if matrix['strategy']['qwen_verify_mode']!='off' or matrix['strategy']['allow_red_fallback']:
            raise ValueError("expected local segmenter only")
        extra=[*map(Path,base['additional_inputs']),frozen]
        create_campaign(root,matrix,selection,snapshot_sources(extra=extra))
    if not args.status:
        while True:
            status=run_campaign(root)
            if status['complete']:
                break
            _,checkpoint=load_campaign(root)
            if any(s['status']=='exhausted' for s in checkpoint['tasks'].values()):
                raise RuntimeError("infrastructure retries exhausted; inspect before resuming")
    print(summary(*load_campaign(root,verify_sources=False)),flush=True)


if __name__=='__main__':
    main()
