"""Run both input sizes on the exact first immutable base frame of each reviewed task."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from grasp_strategy_matrix import engine_task
from static_session import WORK

sys.path.insert(0,str(WORK/'python'))
from jetmax_core.prelift_models import YoloSegDetector
from jetmax_core.contour_candidates import select_candidates


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('run',type=Path)
    cli.add_argument('--device',default='cpu')
    args=cli.parse_args()
    review=json.loads((args.run/'selection-review.json').read_text())
    old=Path(review['source'])
    matrix=json.loads((old/'ablation/manifest.json').read_text())['matrix']
    detector=YoloSegDetector(WORK/matrix['strategy']['contour_weights'],device=args.device)
    support=next(x for x in json.loads((WORK/'config/ros_static_vision.json').read_text())['static_objects_base'] if x['id']=='table')
    receipts={r['task']:r for r in review['review']}
    with (args.run/'size-replay.jsonl').open('x') as stream:
        for task in review['selection']:
            terminal=old/receipts[task['task_id']]['receipt']
            result=json.loads((terminal.parent/task['case']['id']/'result.json').read_text())
            frame=next(f for f in result['frames'] if f['camera']=='base')
            path=Path(frame['path'])
            if hashlib.sha256(path.read_bytes()).hexdigest()!=frame['sha256']:
                raise ValueError("archived frame hash changed")
            with np.load(path,allow_pickle=False) as data:
                packet=dict(data,camera='base')
            row=dict(task=task['task_id'],frame=frame['sha256'],weights=detector.identity['sha256'],sizes={})
            for size in (416,640):
                candidates=detector.candidates(packet['rgb'],task['case']['shape'],size=size)
                selected,diagnostics=select_candidates(packet,candidates,support)
                row['sizes'][size]=dict(candidates=diagnostics,selected=selected is not None,
                                        ms=1000*detector.last['elapsed_s'])
            stream.write(json.dumps(row,allow_nan=False)+'\n')
            stream.flush()


if __name__=='__main__':
    main()
