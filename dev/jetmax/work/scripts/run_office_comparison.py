"""Run the fixed-wrist office study after legacy controller retests finish."""
import argparse
from datetime import datetime, timezone
import fcntl
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from office_scenes import COCO, smoke_ids, training_reference
from run_fixed_wrist_campaign import WORK, atomic_json, create_campaign, load_campaign, sha, snapshot_sources

PYTHON=Path('/home/sssxy/miniconda3/envs/isaaclab232_test/bin/python')
ULTRA=Path('/home/sssxy/Projects/AstrEX_project_main/artifacts/sim/20261130-cube-perception/runtime/python')
SCRIPTS=WORK/'scripts'
ROS_PYTHON='/usr/bin/python3'


def read(path):
    return json.loads(path.read_text())


def logged(root,name,argv,env,*,allowed_exit_codes=(0,)):
    stamp=datetime.now(timezone.utc).isoformat()
    print(stamp, name, flush=True)
    with (root/(name+'.log')).open('a') as log:
        print('\n',stamp, *map(str,argv),file=log,flush=True)
        process = subprocess.run(list(map(str,argv)),cwd=WORK,env=env,stdout=log,stderr=subprocess.STDOUT)
        if process.returncode not in allowed_exit_codes:
            process.check_returncode()


def completed_campaign(path):
    _,cp=load_campaign(path,verify_sources=False)
    return all(v['status'] in ('complete','exhausted') for v in cp['tasks'].values())


def repeat_selected(queue, manifest, selection, env):
    if not (queue/'manifest.json').exists():
        create_campaign(queue, manifest['matrix'], selection, snapshot_sources(extra=map(Path, manifest['additional_inputs'])))
    while not completed_campaign(queue):
        before = read(queue/'checkpoint.json')
        logged(queue.parent, queue.name, [ROS_PYTHON,'-B',SCRIPTS/'run_fixed_wrist_campaign.py','run',queue], env,
               allowed_exit_codes=(0,3))
        _, after = load_campaign(queue)
        if after == before or any(attempt.get('fault', {}).get('kind')=='integrity'
                                  for state in after['tasks'].values() for attempt in state['attempts']):
            raise RuntimeError(f'{queue.name} halted; inspect the preserved terminal receipts')
    return load_campaign(queue)[1]


def historical_wrist_readback(root, env):
    original = root/'historical'
    manifest, original_state = load_campaign(original, verify_sources=False)
    queue = root/'historical-wrist'
    state = repeat_selected(queue, manifest, manifest['selection'], env)
    rows = []
    for task in manifest['selection']:
        key = task['task_id']
        attempt = state['tasks'][key]['attempts'][-1]
        terminal = queue/attempt['relative_root']/'terminal.json'
        old = original_state['tasks'][key]['attempts'][-1]
        trial = terminal.parent/task['case']['id']
        result = read(trial/'result.json') if (trial/'result.json').is_file() else {}
        masks = result.get('target_masks', [])
        last = masks[-1] if masks else {}
        reason = last.get('reason')
        if (last.get('frame', {}).get('camera') == 'wrist' and reason == 'no_detection'
                and result.get('outcome') == 'PRELIFT_TARGET_NOT_VISIBLE'):
            raise ValueError('wrist miss returned the generic visibility state in ' + key)
        rows.append(dict(case=task['case']['id'], original_outcome=old['outcome'],
                         original_receipt=str(original/old['relative_root']/'terminal.json'), outcome=attempt['outcome'],
                         last_camera=last.get('frame', {}).get('camera'), last_model_reason=reason,
                         receipt=str(terminal), receipt_sha256=attempt['receipt_sha256']))
    atomic_json(root/'historical-wrist-results.json',rows)


def verify_floor_decisions(root, env):
    previous = root/'phase1'
    manifest, state = load_campaign(previous, verify_sources=False)
    queue = root/'closure-floor'
    selected, records = [], {}
    for task in manifest['selection']:
        key = task['task_id']
        attempt = state['tasks'][key]['attempts'][-1]
        if attempt['outcome'] not in ('GRASP_EMPTY_OR_TOO_NARROW', 'WRIST_TARGET_OBSERVATION_INSUFFICIENT'):
            continue
        terminal = previous/attempt['relative_root']/'terminal.json'
        run = Path(read(terminal)['row']['path'])
        result = read(run/'result.json')
        if 'in next_width' not in str(result.get('traceback', '')):
            continue
        selected.append(task)
        records[key] = dict(previous=str(terminal), previous_outcome=attempt['outcome'])
    if not selected:
        atomic_json(root/'closure-floor-results.json', records)
        return
    new_state = repeat_selected(queue, manifest, selected, env)
    for key, record in records.items():
        attempt = new_state['tasks'][key]['attempts'][-1]
        terminal = queue/attempt['relative_root']/'terminal.json'
        record.update(retest=str(terminal), outcome=attempt.get('outcome'), receipt_sha256=attempt['receipt_sha256'])
        if attempt.get('outcome') == 'GRASP_EMPTY_OR_TOO_NARROW':
            details = read(terminal)['row']['detail']
            if 'measured_width_m' not in details or details['measured_width_m'] > details['floor_m'] + .001:
                raise ValueError('closure floor classified empty without measured aperture: ' + key)
    atomic_json(root/'closure-floor-results.json', records)


def check_office_regressions(root, env):
    baseline = (root/'phase1-tests.log').read_text()
    log = root/'office-tests.log'
    with log.open('w') as output:
        completed = subprocess.run(['bash','-c',
            'source scripts/ros_env.sh || exit; '
            'export PYTHONPATH="$PWD/python:$PWD/scripts:$PWD/ros2_ws/src/jetmax_sim_bridge:$PYTHONPATH"; '
            'exec /usr/bin/python3 -B -m pytest -p no:cacheprovider -q tests'],
            cwd=WORK,env=env,stdout=output,stderr=subprocess.STDOUT)
    result = log.read_text()
    failed = lambda text: set(re.findall(r'^FAILED (\S+)',text,re.MULTILINE))
    before, after = failed(baseline), failed(result)
    if (completed.returncode not in (0,1) or not re.search(r'\d+ passed',result) or
            re.search(r'^ERROR ',result,re.MULTILINE) or (completed.returncode and not after)):
        raise RuntimeError(f'could not run office regression suite, see {log}')
    if after-before:
        raise RuntimeError(f'new office regression failures: {sorted(after-before)}')
    atomic_json(root/'office-tests.json', dict(summary=result.strip().splitlines()[-1],
        existing_failures=sorted(before & after), repaired_tests=sorted(before-after)))


def protected_main(root, name, env):
    snapshot = root/f'protected-main-{name}.json'
    with (root/f'protected-main-{name}.log').open('w') as out:
        process = subprocess.run([ROS_PYTHON,'-B',SCRIPTS/'verify_protected_main.py','--output',snapshot],
            cwd=WORK,env=env,stdout=out,stderr=subprocess.STDOUT)
    if process.returncode not in (0,1) or not snapshot.is_file():
        raise RuntimeError('protected main readback unavailable')
    return read(snapshot)


def compare_archived_detections(reference, current):
    if reference['frames'] != current['frames'] or reference['original_sha256'] != current['original_sha256']:
        raise ValueError('historical retention input or reference checkpoint changed')
    # The old archive records each class, decoded frame and original float32
    # confidence. Historical masks were not saved. Reproduce those identifiers
    # before crediting the measured cross-head mask IoU to an archived instance.
    regenerated = {}
    for label, detections in current['matched_instances'].items():
        for detection in detections:
            key = (label, detection['frame'], detection['original'])
            regenerated.setdefault(key, []).append(detection)
    rows = []
    for label, detections in reference['matched_instances'].items():
        for item in detections:
            key = (label, item['frame'], item['original'])
            matches = regenerated.pop(key, [])
            hit = matches[0] if len(matches)==1 else None
            rows.append(dict(category=label, frame=item['frame'], original_confidence=item['original'],
                historical_head_iou=item['iou'], reproduced=hit is not None,
                general_mask_iou=hit['iou'] if hit else None,
                candidate_confidence=hit['candidate'] if hit else None))
    if len(rows)!=83:
        raise ValueError('incomplete historical 83-instance reference')
    return dict(recorded=len(rows), regenerated=sum(map(len,current['matched_instances'].values())),
                reproduced=sum(r['reproduced'] for r in rows),
                preserved=sum(r['general_mask_iou'] is not None and r['general_mask_iou']>=.5 for r in rows), rows=rows)


def verify_smoke(root):
    import numpy as np
    from office_camera import optics
    from office_scenes import OFFICE_INPUT_PROFILE
    from jetmax_core.contour_candidates import predict_options
    from jetmax_core.office_optics import intrinsic_matrix

    pair = optics()
    _,cp=load_campaign(root/'office-smoke')
    if len(cp['tasks'])!=6:
        raise ValueError('office smoke needs both heads and all three scene types')
    sessions=set()
    combinations = set()
    for key,state in cp['tasks'].items():
        attempt=state['attempts'][-1]
        if attempt.get('fault',{}).get('kind') in ('integrity','infrastructure'):
            raise RuntimeError(f'smoke infrastructure failed for {key}')
        row=read(root/'office-smoke'/attempt['relative_root']/'terminal.json')['row']
        trial=Path(row['path'])
        result=read(trial/'result.json')
        if (row['ros_domain_id']!=71 or result.get('models',{}).get('qwen')!={'mode':'off'}
                or len(result.get('target_masks',[]))==0):
            raise RuntimeError(f'office smoke did not exercise local perception for {key}')
        worker = result['models']['yolo']['worker_model']
        if worker['device']=='cpu' and worker.get('cpu_inference_threads') != read(trial/'controller.json')['strategy']['inference_cpu_threads']:
            raise RuntimeError(f'CPU inference budget differs from the frozen controller for {key}')
        expected_input = predict_options(OFFICE_INPUT_PROFILE)
        if worker.get('input_profile') != OFFICE_INPUT_PROFILE:
            raise RuntimeError(f'office model preprocessing differs from the paired design for {key}')
        lens = pair['base']['intrinsics']
        for camera, spec in [('base', lens), ('wrist', pair['wrist'])]:
            with np.load(trial/'vision'/f'preview-{camera}.npz', allow_pickle=False) as packet:
                if (str(packet['camera']) != camera or
                        packet['rgb'].shape != (spec['height'], spec['width'], 3) or
                        'instances' in packet or 'instance_id_segmentation' in packet):
                    raise RuntimeError(f'invalid {camera} control packet for {key}')
                if camera=='base' and (packet['depth'].shape != packet['rgb'].shape[:2] or
                        not np.allclose(packet['K'],intrinsic_matrix(spec),rtol=0,atol=1e-8) or
                        not np.array_equal(packet['distortion'],spec['coeff'])):
                    raise RuntimeError(f'base control packet did not use the archived factory lens for {key}')
        case = read(trial/'scene.json')
        scene = case['office_scan']
        combinations.add((case['policy'], scene['id'], scene['kind'], scene['requested_class']))
        if not any(e.get('head') and e.get('imgsz') for e in result['target_masks']):
            raise RuntimeError(f'office smoke did not receive a model prediction for {key}')
        for entry in result['target_masks']:
            frame=entry['frame']
            expected_head = ('general' if case['policy'] == 'old' and scene['requested_class'] in ('cup','bottle')
                             else 'task')
            if entry.get('head') != expected_head:
                raise RuntimeError(f'office model used the wrong checkpoint head for {key}')
            if entry.get('preprocessing') != expected_input:
                raise RuntimeError(f'office prediction used different preprocessing for {key}')
            if entry.get('reason') in ('unsupported_class','unsupported_shape','worker_invalid_response','missing_detector'):
                raise RuntimeError(f"office smoke model route failed for {key}: {entry['reason']}")
            if not (trial/entry['mask_file']).is_file() or not (trial/'independent-frames'/f"{frame['camera']}-{frame['frame_id']}.npz").is_file():
                raise RuntimeError('missing matched scorer or prediction evidence for '+key)
        if scene['kind']=='single':
            # Verify that the independent score raster actually contains the asset.
            first=next(e['frame'] for e in result['target_masks'] if e['frame']['camera']=='base')
            with np.load(trial/'independent-frames'/f"base-{first['frame_id']}.npz",allow_pickle=False) as packet:
                if not np.any(packet['instances']==1):
                    raise RuntimeError('renderer did not label the visible single office asset')
        sessions.add(row['engine_session'])
    if len(sessions)!=6:raise ValueError('office smoke reused a physics session')
    design = read(root/'office-scenes.json')
    smoke = smoke_ids(design)
    expected = {(policy, scene['id'], scene['kind'], scene['requested_class'])
                for policy in ('old', 'new') for scene in design if scene['id'] in smoke}
    if combinations != expected:
        raise ValueError('office smoke did not cover the frozen class and controller routes')


def verify_render_files(directory, rows):
    for row in rows:
        for camera, view in row['views'].items():
            stem = row['id'] + '-' + camera
            split = row['split']
            files = [(directory/view['file'], 'sha256'),
                     (directory/'labels'/split/(stem+'.txt'), 'label_sha256'),
                     (directory/'scorer'/split/(stem+'.npz'), 'scorer_sha256')]
            if split == 'test':
                files.append((directory/'sensor'/split/(stem+'.npz'), 'sensor_sha256'))
            if any(sha(path) != view[key] for path, key in files):
                raise ValueError('changed office capture or annotation in ' + stem)


def run(root):
    if root.parent!=WORK/'artifacts/sim' or not completed_campaign(root/'phase1'):
        raise ValueError('this entry requires terminal legacy retests in the simulation worktree')
    review=read(root/'selection-review.json')
    old=Path(review['source'])
    system=dict(os.environ, PYTHONUNBUFFERED='1', PYTHONDONTWRITEBYTECODE='1', YOLO_CONFIG_DIR=str(root/'office-yolo-config'),
                YOLO_OFFLINE='true',YOLO_AUTOINSTALL='false',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',
                ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',JETMAX_SIM_DDS_PROFILE=str(old/'localhost-dds.xml'),
                JETMAX_SIM_APPROVAL=str(old/'simulation-approval.json'),JETMAX_COCO_WEIGHTS=str(COCO))
    for key in ('JETMAX_QWEN_KEY_FILE','SILICONFLOW_API_KEY'):system.pop(key,None)
    system['PYTHONPATH']=str(WORK/'python')
    vision=dict(system,PYTHONPATH=os.pathsep.join(map(str,[root/'coco-runtime',ULTRA,WORK/'python'])))
    if not (root/'office-tests.json').is_file():
        check_office_regressions(root, system)
    if not any((root/name).is_file() for name in ('protected-main-during-phase1.json','protected-main-before-office.json')):
        protected_main(root, 'before-office', system)
    if not (root/'phase1-scores.json').exists():
        logged(root,'phase1-score',[ROS_PYTHON,'-B',SCRIPTS/'score_perception_controls.py',root,'phase1'],system)
    if not (root/'historical-wrist-results.json').exists():
        historical_wrist_readback(root, system)
    if not (root/'closure-floor-results.json').exists():
        verify_floor_decisions(root, system)
    if not (root/'office-scenes.json').exists():
        logged(root,'office-freeze',[ROS_PYTHON,'-B',SCRIPTS/'office_scenes.py','freeze',root],system)
    from office_scan_assets import verify_asset_files
    asset_audit = verify_asset_files(read(root/'office-assets/metric-assets.json'))
    audit_file = root/'office-asset-audit.json'
    if audit_file.is_file() and read(audit_file) != asset_audit:
        raise ValueError('geometry partition audit differs from the frozen one')
    atomic_json(audit_file, asset_audit)
    data=root/'office-data'
    if not (data/'manifest.json').exists():
        if data.exists():
            data.rename(root/('office-data-incomplete-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')))
        # The site launcher initializes Kit only. No ROS control nodes run for dataset capture.
        init=WORK.parents[2]/'scripts/lib/isaac_common.sh'
        cmd=['bash','-c','source "$1"; shift; exec python -B "$@"','office-render',
             init,SCRIPTS/'render_office_pairs.py',root]
        with (WORK/'isaac.lock').open('a+') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
            logged(root,'office-render',cmd,system)
    dataset = read(data/'manifest.json')
    rows=dataset['scenes']
    from office_scenes import study_scenes
    reference = training_reference(root)
    evaluation = study_scenes(root, read(root/'office-assets/metric-assets.json'))
    actual_ids = [row['id'] for row in rows if row['split']=='test']
    expected_rows = len(evaluation) + (324 if reference == root else 0)
    if (len(rows)!=expected_rows or actual_ids != [sc['id'] for sc in evaluation]
            or not read(data/'gauges/readback.json')['usable']):
        raise ValueError('incomplete office render or unloaded gauge')
    verify_render_files(data, rows)
    if reference != root:
        data = reference/'office-data'
        if dataset['training_manifest_sha256'] != sha(data/'manifest.json'):
            raise ValueError('the held-out frames and exported task head refer to different training data')
        dataset = read(data/'manifest.json')
        rows = dataset['scenes']
        verify_render_files(data, [row for row in rows if row['split'] in ('train', 'val')])
    primitive_images = set()
    for entry in dataset['primitive_train']:
        image, label = data/entry['image'], data/entry['label']
        if (image.parent != data/'images/train' or label != data/'labels/train'/(image.stem+'.txt')
                or not image.name.startswith('primitive-') or image in primitive_images
                or sha(image) != entry['image_sha256'] or sha(label) != entry['label_sha256']):
            raise ValueError('invalid or changed primitive sample: ' + entry['image'])
        primitive_images.add(image)
    if not primitive_images:
        raise ValueError('missing primitive training samples')
    for split in ('train', 'val'):
        images = {data/view['file'] for row in rows if row['split']==split for view in row['views'].values()}
        if split=='train':
            images.update(primitive_images)
        if {path for path in (data/'images'/split).iterdir() if path.is_file()} != images:
            raise ValueError('training or validation image inventory changed: ' + split)
    for split in ('train','val'):
        for category in ('cup','bottle','carton'):
            for camera in ('base','wrist'):
                if not any(r['views'][camera]['pixels'][0]>=12 for r in rows
                           if r['split']==split and r['requested_class']==category):
                    raise ValueError(f'{split} lacks visible {camera} {category}')
    output=root/'office-training'
    if reference != root and (not (output/'heads.json').exists() or
                              sha(output/'heads.json') != sha(reference/'office-training/heads.json')):
        raise ValueError('supplement requires the original fitted heads')
    if not (output/'heads.json').exists():
        if output.exists():
            output.rename(root/('office-training-incomplete-'+datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')))
        logged(root,'office-train',[PYTHON,'-B',SCRIPTS/'train_office_heads.py',COCO,data/'dataset.yaml',output],vision)
    heads=read(output/'heads.json')
    if (heads['data_yaml_sha256'] != sha(data/'dataset.yaml') or heads['dataset_manifest_sha256'] != sha(data/'manifest.json')
            or heads['original_sha256'] != sha(COCO) or heads['original_sha256'] != sha(Path(heads['general_checkpoint']))
            or heads['candidate_sha256'] != sha(Path(heads['task_checkpoint']))):
        raise ValueError('exported heads differ from the verified weights or training data')
    historical=root/'office-retention.json'
    if not historical.exists():
        video=WORK.parent/'evidence/static-vision/20261129T175115Z-office-mug-moveit/JetMax-转盘固定-书桌杯子.mp4'
        logged(root,'office-retention',[PYTHON,'-B',SCRIPTS/'eval_contour_retention.py',COCO,heads['task_checkpoint'],
               video,old/'dataset',historical,'--general-head',heads['general_checkpoint']],vision)
    before,after=read(old/'retention.json'),read(historical)
    atomic_json(root/'office-archived-83.json', compare_archived_detections(before, after))
    if not (root/'office-replay.json').exists():
        logged(root,'office-replay',[PYTHON,'-B',SCRIPTS/'replay_office_heads.py',root,
                                    '--device',system.get('JETMAX_CONTOUR_DEVICE', 'cpu')],vision)
    # Use the identical CPU backend and affinity for both fixed general-head checkpoints.
    logged(root,'coco80-candidate',['nice','-n','19','taskset','-c','13',PYTHON,'-B',SCRIPTS/'score_coco_office.py',
           root/'annotations_trainval2017.zip',root/'val2017.zip',COCO,heads['general_checkpoint'],root/'coco80','--device','cpu'],vision)
    if not (root/'office-smoke/checkpoint.json').exists() or not completed_campaign(root/'office-smoke'):
        logged(root,'office-smoke-run',[ROS_PYTHON,'-B',SCRIPTS/'office_scenes.py','smoke',root],system)
    verify_smoke(root)
    if not (root/'office-grid/manifest.json').exists():
        logged(root,'office-grid-prepare',[ROS_PYTHON,'-B',SCRIPTS/'office_scenes.py','prepare',root],system)
    if not completed_campaign(root/'office-grid'):
        logged(root,'office-grid-run',[ROS_PYTHON,'-B',SCRIPTS/'office_scenes.py','run',root],system)
    logged(root,'office-grid-score',[ROS_PYTHON,'-B',SCRIPTS/'score_perception_controls.py',root,'office-grid'],system)
    earlier = root/'protected-main-during-phase1.json'
    before = read(earlier if earlier.is_file() else root/'protected-main-before-office.json')
    after = protected_main(root, 'after-office', system)
    old_changes = {r['path']:r['changes'] for r in before['changed_files']}
    new_changes = {r['path']:r['changes'] for r in after['changed_files']}
    atomic_json(root/'protected-main-comparison.json',dict(checked_files=after['checked_files'],
        same_head=before['head_after']==after['head_after'], same_index=before['index_after']==after['index_after'],
        changed_during_study=sorted(k for k in old_changes.keys()|new_changes.keys() if old_changes.get(k)!=new_changes.get(k))))
    if not (root/'office-scope.json').exists():
        logged(root,'office-report',[ROS_PYTHON,'-B',SCRIPTS/'report_office_comparison.py',root],system)
    grid = read(root/'office-grid-scores.json')['summary']
    safety = grid['descent_safety']
    observed_every_case = safety['observed'] == safety['planned'] == 16*len(evaluation)
    violations = any(safety[k] for k in ('absent','ambiguous','expired'))
    safety_status = 'failed' if violations else ('passed' if observed_every_case else 'incomplete')
    atomic_json(root/'office-completion.json',dict(phase1=read(root/'phase1-scores.json')['summary']['completed'],
                office=grid['completed'], scenes=len(evaluation), planned=16*len(evaluation),
                scope=read(root/'office-scope.json') if (root/'office-scope.json').exists() else 'full',
                descent_safety=safety, descent_safety_status=safety_status,
                updated=datetime.now(timezone.utc).isoformat()))


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('root',type=Path)
    args=cli.parse_args()
    with (args.root/'office-pipeline.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run(args.root.resolve())
