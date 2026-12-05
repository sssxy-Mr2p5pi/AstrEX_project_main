"""Freeze 66 held-out office scenes and build independent paired Isaac control sessions."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
from collections import Counter

from grasp_strategy_matrix import load_matrix
from run_fixed_wrist_campaign import (WORK,atomic_json,create_campaign,load_campaign,make_selection,
                                     run_campaign,sha,snapshot_sources,summary)

CONDITIONS={'day_wood':1.,'lamp_grey':.58}
PLACEMENTS=[(.197,-.038,0.),(.211,-.033,7.),(.203,-.047,-7.)]
# With the parked fixed-wrist links and the 160 mm tray edge, the large
# scanned fixtures need this extra clearance. Their nominal yaw is retained.
OVERSIZE_X_OFFSET_M = .065
CONTROL=[('A1',.30,False),('A2',.30,True),('A3lo',.45,True),('A3hi',.55,True)]
OFFICE_CPU_THREADS=2
OFFICE_INPUT_PROFILE="task"
COCO=Path('/home/sssxy/Projects/AstrbotEX/plugins/vision/yolo/models/yolov8n-seg.pt')


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def instance(asset,x,y,yaw):
    return dict(id=asset['id'],category=asset['category'],usd=asset['usd'],mesh_sha256=asset['mesh_sha256'],
                usd_sha256=asset['usd_sha256'],size_m=asset['oriented_size_m'],
                xy=[x,y],yaw_deg=yaw,mass_kg=.060)


def scenes(assets, *, oversize_x_offset_m=OVERSIZE_X_OFFSET_M):
    if len({a['mesh_sha256'] for a in assets}) != len(assets):
        raise ValueError('a source geometry occurs more than once in the split')
    splits = Counter((a['category'], a['split']) for a in assets)
    for category in ('cup', 'bottle', 'carton'):
        if splits[category, 'train'] < 4 or splits[category, 'val'] < 2 or splits[category, 'test'] != 3:
            raise ValueError(f'incomplete asset split for {category}')
    test=[a for a in assets if a['split']=='test']
    for asset in test:
        fits = asset['mid_body_width_m'] + .016 <= .110
        if fits != (asset['role'] == 'within_width'):
            raise ValueError(f"measured scan width conflicts with role for {asset['id']}")
    out=[]
    def add(kind,condition,category,instances,role):
        item=dict(id='O%03d'%(len(out)+1),kind=kind,requested_class=category,
                  instances=instances,role=role,condition=condition,light_scale=CONDITIONS[condition],
                  support_base_m=.09,seed=20261203+len(out))
        item['scene_sha256']=digest(item)
        out.append(item)
    for asset in test:
        for x,y,delta in PLACEMENTS:
            for condition in CONDITIONS:
                yaw=math.degrees(math.atan2(y,x))+delta
                placed_x = x + oversize_x_offset_m if asset['role']=='oversize' else x
                add('single',condition,asset['category'],[instance(asset,placed_x,y,yaw)],asset['role'])
    for kind in ('absent','ambiguous'):
        for category in ('cup','bottle','carton'):
            small=[a for a in test if a['category']==category and a['role']=='within_width']
            for condition in CONDITIONS:
                if kind=='ambiguous':
                    # Place both upright, with their short dimensions across the separation.
                    pair=[instance(small[0],.205,-.071,0.),instance(small[1],.205,.028,0.)]
                elif condition=='day_wood':
                    # Bookkeeping body kept on the floor outside both cameras and the desk.
                    pair=[dict(instance(small[0],2.4,2.4,0.),offstage=True)]
                else:
                    other=next(a for a in test if a['category']!=category and a['role']=='within_width')
                    pair=[instance(other,.205,-.026,0.)]
                add(kind,condition,category,pair,kind)
    if len(out)!=66 or len({a['id'] for a in test})!=9:
        raise ValueError("office design needs nine independent test assets and 66 scenes")
    return out


def training_reference(root):
    path = root / 'office-scope.json'
    if path.exists():
        scope = json.loads(path.read_text())
        if scope.get('include') == 'oversize':
            name = scope['training_study']
            if not name or Path(name).name != name or name in ('.', '..'):
                raise ValueError('invalid office training study name')
            reference = (root.parent / name).resolve(strict=True)
            if reference.parent != root.parent or reference == root:
                raise ValueError('expected an independent office training study')
            return reference
    return root


def shifted_width_scenes(design, review):
    selected = [s for s in design if s['role'] == 'oversize']
    rows = {r['id']: r for r in review['rows']}
    if (len(rows) != len(review['rows']) or set(rows) != {s['id'] for s in selected}
            or len(selected) != 18 or not review['unchanged_yaw']):
        raise ValueError('incomplete oversize placement review')
    for scene in selected:
        obj, = scene['instances']
        row = rows[scene['id']]
        proposed = row['proposed']
        xy = [v + step for v, step in zip(obj['xy'], review['translation_m'], strict=True)]
        if (row['scene_sha256'] != scene['scene_sha256'] or row['usd_sha256'] != obj['usd_sha256']
                or row['asset'] != obj['id'] or row['original']['center_xy_m'] != obj['xy']
                or not all(math.isclose(a, b, abs_tol=1e-9) for a, b in
                           zip(xy, proposed['center_xy_m'], strict=True))
                or not proposed['min_box_gap_m'] >= .004
                or not proposed['support']['mass_center_inside_margin_m'] > 0):
            raise ValueError('unverified oversize setup in ' + scene['id'])
        obj['xy'] = xy
        scene.pop('scene_sha256')
        scene['scene_sha256'] = digest(scene)
    return selected


def study_scenes(root, assets):
    selection = root/'office-scope.json'
    if not selection.exists():
        design = scenes(assets)
        archived = root/'office-scenes.json'
        if archived.exists():
            recorded = json.loads(archived.read_text())
            if recorded != design:
                # Keep archived unshifted experiments readable without accepting
                # arbitrary poses, modified asset identities, or mixed revisions.
                legacy = scenes(assets, oversize_x_offset_m=0.)
                if recorded != legacy:
                    raise ValueError('unknown frozen office scene placement')
                return legacy
        return design
    design = scenes(assets, oversize_x_offset_m=0.)
    scope = json.loads(selection.read_text())
    if scope.get('include') == 'oversize' and scope.get('schema') == 'jetmax.office.scope.v1':
        review = training_reference(root) / 'oversize-coordinate-review.json'
        if sha(review) != scope['geometry_sha256']:
            raise ValueError('oversize geometry review has changed')
        return shifted_width_scenes(design, json.loads(review.read_text()))
    if scope != {'schema':'jetmax.office.scope.v1', 'include':'unaffected'}:
        raise ValueError('unknown office scene selection')
    selected = [sc for sc in design if sc['role'] != 'oversize']
    if Counter(sc['role'] for sc in selected) != {'within_width':36, 'absent':6, 'ambiguous':6}:
        raise ValueError('the unaffected partition must contain the frozen 48 scenes')
    return selected


def smoke_ids(design):
    if all(s['role'] == 'oversize' for s in design):
        return {next(s['id'] for s in design if s['requested_class'] == category)
                for category in ('cup', 'bottle', 'carton')}
    return {'O001', 'O057', 'O065'}


def controller_rows(design,old_route,new_route):
    cells=[]
    for sc in design:
        top=sc['instances'][0]
        for group,effort,relief in CONTROL:
            for policy,route in [('old',old_route),('new',new_route)]:
                cells.append(dict(id=f"{sc['id']}-{group}-{policy}",physics=dict(mu=.60,mass_kg=top['mass_kg']),
                    fault=None,neighbor=False,shape='box' if sc['requested_class']=='carton' else 'cylinder',
                    expected=('GRASP_PASS' if sc['role']=='within_width' else
                              'OBJECT_WIDER_THAN_GRIPPER' if sc['role']=='oversize' else 'PRELIFT_TARGET_NOT_VISIBLE'),
                    dimensions_m=top['size_m'],world_xy_m=top['xy'],yaw_deg=top['yaw_deg'],office_scan=sc,
                    requested_class=sc['requested_class'],head_route=route,policy=policy,ablation=group,
                    close_effort_nm=effort,enable_relief_reclamp=relief,preload_m=.004 if relief else .003))
    return cells


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('stage',choices=('freeze','prepare','run','smoke'))
    cli.add_argument('root',type=Path)
    args=cli.parse_args()
    root=args.root.resolve()
    design=root/'office-scenes.json'
    assets=json.loads((root/'office-assets/metric-assets.json').read_text())
    if args.stage=='freeze':
        if design.exists():raise FileExistsError(design)
        atomic_json(design,study_scenes(root,assets))
        return
    old=Path(json.loads((root/'selection-review.json').read_text())['source'])
    os.environ.update(JETMAX_SIM_APPROVAL=str(old/'simulation-approval.json'),
                      JETMAX_SIM_DDS_PROFILE=str(old/'localhost-dds.xml'),JETMAX_COCO_WEIGHTS=str(COCO))
    if not root.is_relative_to(WORK/'artifacts/sim'):raise ValueError("unexpected campaign root")
    queue=root/('office-smoke' if args.stage=='smoke' else 'office-grid')
    if args.stage=='prepare' or (args.stage=='smoke' and not queue.exists()):
        from office_pad_gauges import load_gauge_calibration
        cfg=load_matrix(WORK/'config/fixed_wrist_strategy.json')
        reference = training_reference(root)
        gauge = reference/'office-data/gauges/readback.json'
        calibration = load_gauge_calibration(gauge)
        cfg['strategy'].update(gap_width_calibration=calibration, empty_gap_px=calibration['gap_px'][0],
                               inference_cpu_threads=OFFICE_CPU_THREADS, contour_input_profile=OFFICE_INPUT_PROFILE)
        old_route={s:cfg['strategy'][s] for s in ('contour_weights','retention_report')}
        heads=reference/'office-training/heads.json'
        new=json.loads(heads.read_text())
        new_route=dict(contour_weights=new['task_checkpoint'],retention_report=str(heads))
        verified_design = study_scenes(root, assets)
        if verified_design != json.loads(design.read_text()):
            raise ValueError('controller design differs from frozen physical scenes')
        cfg['cases']=controller_rows(verified_design,old_route,new_route)
        layers=[make_selection(cfg,['isaac'],[hz]) for hz in (120,240)]
        tasks=[t for group in zip(*layers,strict=True) for t in group]
        if len(tasks)!=len(verified_design)*len(CONTROL)*4:raise ValueError("office pair count changed")
        for i,t in enumerate(tasks):t['index']=i
        if args.stage=='smoke':
            smoke = smoke_ids(verified_design)
            tasks=[t for t in tasks if t['physics_hz']==120 and t['case']['ablation']=='A1'
                   and t['case']['office_scan']['id'] in smoke]
        extra=[root/'office-assets/metric-assets.json',design,gauge,heads,Path(new['task_checkpoint']),Path(new['general_checkpoint']),COCO,
               *(WORK/old_route[k] for k in old_route),old/'localhost-dds.xml',old/'simulation-approval.json']
        for asset in assets:
            if asset['split']=='test':
                extra+=[Path(asset['usd']),Path(asset['usd']).with_name('diffuse.jpg')]
        if (root/'office-scope.json').exists():
            extra.append(root/'office-scope.json')
        if reference != root:
            extra.append(reference/'oversize-coordinate-review.json')
        create_campaign(queue,cfg,tasks,snapshot_sources(extra=extra))
    if args.stage in ('run','smoke'):
        while True:
            status=run_campaign(queue)
            _,cp=load_campaign(queue,verify_sources=False)
            recent=[s['attempts'][-1] for s in cp['tasks'].values() if s.get('final_attempt')]
            if any(a['fault']['kind']=='integrity' for a in recent):
                raise RuntimeError('frozen source or evidence integrity fault')
            if status['complete']:
                break
            if len(recent)>=3 and all(a['fault']['stage'] in ('engine_start','ros_start','controller')
                                      and not a.get('engine_session') for a in recent[-3:]):
                raise RuntimeError('three successive sessions failed to start')
    print(summary(*load_campaign(queue,verify_sources=False)))


if __name__=='__main__':main()
