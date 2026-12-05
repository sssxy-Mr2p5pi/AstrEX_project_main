"""Audit paired controller receipts and independently score the physical and vision recordings."""
import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
import re
from pathlib import Path
import sys

import numpy as np

from office_mask_scores import group_mask_scores, rejection_decision, score_masks
from run_fixed_wrist_campaign import WORK, atomic_json, load_campaign

sys.path.insert(0,str(WORK/'python'))


def read(path):
    return json.loads(path.read_text())


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def accepted_commands(run, result):
    """Read all accepted Goal IDs from this independent session, including shutdown."""
    file = run/'gateway/gateway.jsonl'
    audit = result.get('audit') or {}
    commands = {c['command_id']: c for c in result['commands']}
    if not file.is_file() or 'accepted_actions' not in audit:
        return [], dict(complete=False, reason='missing_gateway_evidence', ledger_sha256=None)
    with file.open() as stream:
        events = [e for e in map(json.loads, filter(str.strip, stream)) if e.get('event') == 'action_accepted']
    accepted = [commands[e['command_id']] for e in events if e.get('command_id') in commands]
    ids = [e['ros_goal_uuid'] for e in events]
    complete = (events == audit['accepted_actions'] and len(accepted) == len(events)
                and len(ids) == len(set(ids)) and not audit.get('unexpected_actions'))
    return accepted, dict(complete=complete, reason=None if complete else 'unreconciled_gateway_goals',
                          ledger_sha256=digest(file), recorded_goals=len(ids))


def frame_latency(result):
    """Measure all inferred frames, including observations rejected before a Goal."""
    rows = []
    for observed in result.get('target_masks', []):
        frame = observed['frame']
        capture = frame['capture_monotonic']
        dequeue = frame['dequeued_monotonic']
        received = frame['received_monotonic']
        start = observed['inference_start_monotonic']
        end = observed['inference_end_monotonic']
        filtered = observed['geometry_end_monotonic']
        stamps = [capture, dequeue, received, start, end, filtered]
        if not all(map(math.isfinite, stamps)) or stamps != sorted(stamps):
            raise ValueError('invalid observation timing for ' + frame['sha256'])
        rows.append(dict(camera=frame['camera'], frame_id=frame['frame_id'], sha256=frame['sha256'],
                         capture_to_dequeue_ms=1000*(dequeue-capture), decode_ms=1000*(received-dequeue),
                         inference_wait_ms=1000*(start-received), inference_ms=1000*(end-start),
                         candidate_geometry_ms=1000*(filtered-end), age_after_filter_ms=1000*(filtered-capture)))
    return rows


def pressure_status(result):
    cutoffs = [e for e in result.get('pressure_events', []) if e['event'] == 'watchdog_release']
    timed_out = bool(cutoffs or 'HOLD_TIMEOUT' in str(result['outcome']))
    return dict(pressure_timeout=timed_out, watchdog_releases=len(cutoffs))


def geometry_error(result, samples):
    prediction = result.get('coarse')
    frames = [m['frame'] for m in result.get('target_masks', [])
              if m['frame']['camera']=='base' and m.get('reason')=='detected']
    if not prediction or not frames or not samples:
        return None
    # The first successfully acquired coarse observation is indexed by the open command
    # when the freshness gate required an additional capture.
    submits = [c for c in result.get('commands',[]) if c['phase']=='open' and c.get('frame_sha256')]
    if result.get('coarse_frame'):
        frames = [f for f in frames if f['sha256'] == result['coarse_frame']['sha256']]
    elif submits:
        frames = [f for f in frames if f['sha256']==submits[0]['frame_sha256']]
    if not frames:
        return None
    sample = min(samples,key=lambda item:abs(item['t']-frames[0]['sim_time']))
    if abs(sample['t']-frames[0]['sim_time']) > .03:
        return None
    target = np.asarray(sample['obj']) - [0.,0.,.005]
    center = [*prediction['center_xy'],(prediction['table_m']+prediction['top_m'])/2]
    return float(np.linalg.norm(target-center)*1000)


def score_recorded_masks(run, scene, policy, result):
    from jetmax_core.contour_candidates import select_candidates
    from jetmax_core.visual_grasp_perception import GraspRejected, estimate_object_obb_rgbd
    from office_scene import fixtures
    table=next(item for item in fixtures(scene['support_base_m']) if item['id']=='table')
    rows=[]
    for entry in result.get('target_masks',[]):
        frame=entry['frame']
        camera=frame['camera']
        if digest(Path(frame['path'])) != frame['sha256']:
            raise ValueError('controller frame bytes no longer match the receipt')
        with np.load(run/'independent-frames'/f"{camera}-{frame['frame_id']}.npz",allow_pickle=False) as raw:
            if int(raw['frame_id'])!=frame['frame_id'] or not math.isclose(float(raw['sim_time']),frame['sim_time'],abs_tol=1e-8):
                raise ValueError('scorer and measured frame IDs or times differ')
            truth=raw['instances']
        with np.load(run/entry['mask_file'],allow_pickle=False) as raw:
            if tuple(raw['hw'])!=truth.shape:raise ValueError('mask and label shape mismatch')
            masks=[np.unpackbits(packed,count=truth.size).reshape(truth.shape).astype(bool) for packed in raw['masks']]
            score=score_masks(truth,scene,masks,int(raw['selected']))
            candidates = entry['candidates']
            if [c['index'] for c in candidates] != list(range(len(masks))):
                raise ValueError('stored mask order differs from the scored candidate order')
            score['eligible_ids'] = [identity for c, identity in zip(candidates, score['candidate_ids'], strict=True)
                                     if c['eligible'] and identity is not None]
        score['reference_mask_supported']=None
        if (scene['kind']=='single' and score['visible_target_ids']==[1] and score['selected_index']<0):
            # Scorer-only substitution checks whether the missed instance meets the same
            # depth/workspace or projected-pad requirements on the actual acquired frame.
            with np.load(frame['path'],allow_pickle=False) as raw:
                packet=dict(raw,camera=camera)
            mask=truth==1
            yy,xx=np.nonzero(mask)
            reference=dict(mask=mask,label='scoring_reference',confidence=1.,
                           bbox_xyxy=[int(xx.min()),int(yy.min()),int(xx.max()+1),int(yy.max()+1)])
            chosen,_=select_candidates(packet,[reference],table,entry.get('prior_observed_object'))
            score['reference_mask_supported']=chosen is not None
            if chosen is not None and camera=='base':
                try:
                    estimate_object_obb_rgbd(packet,'box' if scene['requested_class']=='carton' else 'cylinder',
                                             scene['support_base_m'],target_mask=mask)
                except GraspRejected:
                    score['reference_mask_supported']=False
        rows.append(dict(scene=scene['id'],kind=scene['kind'],category=scene['requested_class'],policy=policy,
                         camera=camera,frame_id=frame['frame_id'],sha256=frame['sha256'],
                         reason=entry['reason'],inference_ms=1000*(entry['inference_end_monotonic']-entry['inference_start_monotonic']),
                         **score))
    return rows


def engine_faults(queue, state, case_id):
    failures = []
    for attempt in state['attempts']:
        trial = queue/attempt['relative_root']/case_id
        file = trial/'physics_failure.json'
        if not file.is_file():
            continue
        event = read(file)
        fault = dict(attempt_id=attempt['attempt_id'], receipt=str(file), sha256=digest(file),
                     sim_time=event['time'], error=event['error'], kind='physics_guard')
        if 'Mimic relation not maintained:' in event['error']:
            offsets = {joint:float(value) for joint, value in
                       re.findall(r"'([a-zA-Z_0-9]+)': ([-+0-9.eE]+)", event['error'])}
            if offsets:
                joint = max(offsets, key=lambda name: abs(offsets[name]))
                fault.update(kind='mimic_joint_error', joint=joint, error_rad=offsets[joint])
        result = trial/'result.json'
        commands = read(result).get('commands',[]) if result.is_file() else []
        fault['last_command_phase'] = commands[-1]['phase'] if commands else None
        failures.append(fault)
    return failures


def paired_inputs(run, samples):
    """Compare the actual engine and control inputs, allowing only the checkpoint route to differ."""
    pin = read(run/'freeze.json')
    if (pin['backend'] != 'isaac' or pin['ros_domain_id'] != 71 or
            digest(run/'scene.json') != pin['scene_sha256'] or
            digest(run/'controller.json') != pin['controller_sha256']):
        raise ValueError('office control inputs changed after the session was frozen')
    scene = read(run/'scene.json')
    controller = read(run/'controller.json')
    for key in ('id', 'policy', 'head_route'):
        del scene[key]
    for key in ('contour_weights', 'retention_report'):
        del controller['strategy'][key]
    material = run/'material-readback.json'
    physics = read(material) if material.is_file() else None
    def identity(value):
        return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                         allow_nan=False).encode()).hexdigest()
    return dict(scene_sha256=identity(scene), control_sha256=identity(controller),
                material_sha256=identity(physics) if physics is not None else None,
                first_sample=dict(sim_time=samples[0]['t'], object_m=samples[0]['obj'],
                                  tcp_m=samples[0]['tcp']) if samples else None)


def score_run(root, task, attempt, review):
    from summarize_study import clock_anchors, independent_physics, physical_samples, pressure_episodes

    terminal=root/attempt['relative_root']/'terminal.json'
    record=read(terminal)
    run=terminal.parent/task['case']['id']
    row=record['row']
    case=task['case']
    basic=dict(task=task['task_id'],backend=task['backend'],hz=task['physics_hz'],group=case['ablation'],
               terminal=str(terminal),receipt_sha256=attempt['receipt_sha256'],outcome=row['outcome'],
               engine_session=row.get('engine_session'),scope='office' if 'office_scan' in case else 'repair')
    if 'office_scan' in case:
        sc=case['office_scan']
        basic.update(scene=sc['id'],scene_sha256=sc['scene_sha256'],category=sc['requested_class'],role=sc['role'],
                     kind=sc['kind'],policy=case['policy'])
    else:
        previous=review[task['task_id']]
        basic.update(original_outcome=previous['outcome'],original_receipt=previous['receipt'],
                     original_receipt_sha256=previous['receipt_sha256'],selection_reason=previous['reason'])
    if not (run/'result.json').is_file():
        return dict(**basic,telemetry_valid=False,reason='missing_controller_result'), []
    result=read(run/'result.json')
    samples,quality=physical_samples(run/'physical_samples.jsonl')
    valid=(bool(samples) and not quality['error_count'] and quality['sessions']==[row.get('engine_session')]
           and not quality['changing_during_read'])
    stops=[read(p) for p in (run/'gateway').glob('stop_*.json')]
    arrived=run/'arrived-at-grasp.json'
    physics=independent_physics(samples,result,read(run/'scene.json'),read(arrived) if arrived.exists() else {},stops)
    anchors,_=clock_anchors(result,stops,samples)
    episodes=pressure_episodes(samples,anchors,{'max_hold_wall_s':14.8})['episodes']
    commands=result['commands']
    accepted, goal_audit = accepted_commands(run, result)
    # Publish attempts and accepted ROS Goals are different denominators.
    all_aged=[c for c in commands if 'frame_age_s' in c]
    desc=[c for c in accepted if c['phase']=='descend']
    if any(not c.get('frame_sha256') for c in desc):
        raise ValueError('descent has no referenced observation')
    masks=[]; classified=None; false_visual_rejection=False
    if 'office_scan' in case:
        basic['paired_inputs'] = paired_inputs(run, samples)
        masks=score_recorded_masks(run,sc,case['policy'],result)
        desc_hash={c['frame_sha256'] for c in desc}
        selected=[m for m in masks if m['sha256'] in desc_hash]
        if {m['sha256'] for m in selected} != desc_hash:
            raise ValueError('cannot attribute descent to exact frame')
        if not goal_audit['complete']:
            classified = 'unverified_gateway_actions'
        elif desc:
            classified=('wrong_target_descent' if not all(m['correct_single_selection'] for m in selected) else
                        'oversize_descent' if sc['role']=='oversize' else 'correct_descent')
        else:
            classified = rejection_decision(sc, result['outcome'], masks)
            false_visual_rejection = bool(classified == 'visual_rejection' and sc['role']=='within_width' and
                result['outcome'] in ('PRELIFT_TARGET_NOT_VISIBLE','WRIST_TARGET_OBSERVATION_INSUFFICIENT')
                and masks[-1]['reference_mask_supported'] is True)
    hold=physics.get('full_lift_valid_hold_s',0.)
    center_error = geometry_error(result, samples)
    if masks and result.get('coarse_frame'):
        coarse = result['coarse_frame']['sha256']
        for measurement in masks:
            if measurement['sha256'] == coarse and measurement['correct_single_selection']:
                measurement['center_error_mm'] = center_error
    return dict(**basic,telemetry_valid=valid,telemetry_sha256=quality['sha256'],
        controller_outcome=result['outcome'],infra_healthy=record['fault']['infrastructure_healthy'],
        physical_hold_pass=physics['B_physical_lift'] if valid else None,hold_s=hold,
        object_rise_m=physics.get('maximum_object_rise_m'),tcp_rise_m=physics.get('maximum_tcp_rise_m'),
        center_error_mm=center_error,descent_goals=len(desc),goal_audit=goal_audit,decision=classified,
        confirmed_visual_false_rejection=false_visual_rejection,
        **pressure_status(result), inference_frames=frame_latency(result),
        load_episodes=episodes,goals_by_phase=dict(Counter(c['phase'] for c in accepted)),
        frame_ages_ms=[1000*c['frame_age_s'] for c in all_aged],
        frame_commands=[dict(phase=c['phase'],camera=c['camera'],frame=c['frame_sha256'],age_ms=1000*c['frame_age_s'])
                        for c in all_aged],
        expired_publishes=sum(c['frame_age_s']>.2 for c in all_aged),
        expired_descents=sum(c['frame_age_s']>.2 for c in desc),stale_attempts=len(result.get('stale_frames',[])),
        vision_counts=dict(Counter(m['reason'] for m in result.get('target_masks',[]))),
        qwen_mode=result.get('models',{}).get('qwen',{}).get('mode'),
        qwen_calls=int(result.get('models',{}).get('qwen_last') is not None)), masks


def percentile(values,p):
    return float(np.percentile(values,p)) if values else None


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    parser.add_argument('stage',choices=('phase1','office-grid'))
    parser.add_argument('--partial',action='store_true')
    args=parser.parse_args()
    root=args.root.resolve()
    audit=read(root/'selection-review.json')
    sys.path.insert(0,str(root.parent/'20261202-fixed-strategy-study/analysis'))
    manifest,checkpoint=load_campaign(root/args.stage,verify_sources=False)
    review={r['task']:r for r in audit['review']}
    rows=[]; frames=[]
    for task in manifest['selection']:
        state=checkpoint['tasks'][task['task_id']]
        if state['status'] not in ('complete','exhausted'):
            if not args.partial:raise ValueError(f'nonterminal {task["task_id"]}: {state["status"]}')
            continue
        attempt=next(a for a in state['attempts'] if a['attempt_id']==state['final_attempt'])
        row,measurements=score_run(root/args.stage,task,attempt,review)
        row['attempt_status']=state['status']
        row['engine_faults'] = engine_faults(root/args.stage, state, task['case']['id'])
        rows.append(row)
        frames.extend(measurements)
    available=[r for r in rows if 'expired_publishes' in r]
    measured=[r for r in available if r['telemetry_valid']]
    summary=dict(planned=len(manifest['selection']),completed=len(rows),telemetry_valid=len(measured),
        attempt_status=dict(Counter(r['attempt_status'] for r in rows)),
        physical_hold_pass=sum(r['physical_hold_pass'] is True for r in measured),
        distinct_sessions=len({r['engine_session'] for r in measured}),
        frame_age_p95_ms=percentile([a for r in available for a in r['frame_ages_ms']],95),
        expired_publishes=sum(r['expired_publishes'] for r in available),
        expired_descents=sum(r['expired_descents'] for r in available),
        pressure_timeouts=sum(r['pressure_timeout'] for r in available),
        qwen_calls=sum(r['qwen_calls'] for r in available),outcomes=dict(Counter(r['outcome'] for r in rows)))
    summary['engine_faults'] = dict(Counter(f['kind'] for r in rows for f in r['engine_faults']))
    if args.stage=='phase1':
        with (Path(audit['source'])/'physical-telemetry.tsv').open() as stream:
            historical={r['task']:r for r in csv.DictReader(stream,delimiter='\t')}
        for r in rows:
            r['original_physical_hold_pass']=historical[r['task']]['physical_readback_04s']=='True'
        summary['transitions']=dict(Counter(r['original_outcome']+' => '+r['outcome'] for r in rows))
        summary['physical_transitions']=dict(Counter(f"{r['original_physical_hold_pass']} => {r['physical_hold_pass']}" for r in measured))
    else:
        by_pair=defaultdict(dict)
        for r in rows:
            by_pair[r['scene'],r['hz'],r['group']][r['policy']]=r
        pairs=[]
        for key,policies in by_pair.items():
            if len(policies)!=2:continue
            a,b=policies['old'],policies['new']
            if a['scene_sha256']!=b['scene_sha256'] or (a['engine_session'] and a['engine_session']==b['engine_session']):
                raise ValueError('mismatched physical pairing')
            inputs_a, inputs_b = a.get('paired_inputs'), b.get('paired_inputs')
            startup = None
            if inputs_a and inputs_b:
                for field in ('scene_sha256','control_sha256','material_sha256'):
                    if inputs_a[field] and inputs_b[field] and inputs_a[field] != inputs_b[field]:
                        raise ValueError('paired session input differs: ' + str(key) + ' ' + field)
                left, right = inputs_a['first_sample'], inputs_b['first_sample']
                if left and right:
                    startup = {field:float(np.linalg.norm(np.array(left[field])-right[field])*1000)
                               for field in ('object_m','tcp_m')}
            def passed(r):
                if not r.get('paired_inputs',{}).get('material_sha256'):return None
                if not r['telemetry_valid'] or not r['infra_healthy'] or not r['goal_audit']['complete']:return None
                if r['role']=='within_width':return r['physical_hold_pass'] and r['decision']=='correct_descent'
                return r['decision'] in ('correct_width_rejection','correct_absence_rejection','correct_ambiguity_rejection')
            pa,pb=passed(a),passed(b)
            pairs.append(dict(scene=key[0],hz=key[1],group=key[2],category=a['category'],role=a['role'],
                old=pa,new=pb,old_outcome=a['outcome'],new_outcome=b['outcome'],
                old_receipt=a['terminal'],new_receipt=b['terminal'],
                first_sample_delta_mm=None if startup is None else dict(object=startup['object_m'],tcp=startup['tcp_m'])))
        summary['paired']=dict(Counter(f"{p['old']} => {p['new']}" for p in pairs))
        summary['decisions']=dict(Counter(str(r.get('decision')) for r in rows))
        summary['confirmed_visual_false_rejections']=sum(r['confirmed_visual_false_rejection'] for r in available)
        summary['prohibited_descent_goals']=sum(r['descent_goals'] for r in available if r['kind'] in ('absent','ambiguous'))
        summary['descent_safety'] = dict(
            absent=sum(r['descent_goals'] for r in available if r['kind']=='absent'),
            ambiguous=sum(r['descent_goals'] for r in available if r['kind']=='ambiguous'),
            expired=summary['expired_descents'],
            observed=sum(r['goal_audit']['complete'] for r in available), planned=len(manifest['selection']))
        summary['mask_metrics']=group_mask_scores(frames)
        timing=defaultdict(list)
        for r in available:
            for c in r['frame_commands']:timing[r['policy'],r['category'],c['camera']].append(c['age_ms'])
        summary['timing']=[dict(policy=k[0],category=k[1],camera=k[2],count=len(ages),p95_ms=percentile(ages,95))
                           for k,ages in sorted(timing.items())]
        name='office-pairs' + ('-partial' if args.partial else '')
        atomic_json(root/(name+'.json'),pairs)
    groups = defaultdict(list)
    for row in available:
        for frame in row['inference_frames']:
            groups[row['backend'], row.get('policy', 'old'), frame['camera']].append(frame)
    summary['inference_latency'] = []
    for (backend, policy, camera), items in sorted(groups.items()):
        times = {key: percentile([f[key] for f in items], 95) for key in
                 ('capture_to_dequeue_ms','decode_ms','inference_wait_ms','inference_ms',
                  'candidate_geometry_ms','age_after_filter_ms')}
        summary['inference_latency'].append(dict(backend=backend, policy=policy, camera=camera,
            samples=len(items), over_200ms_after_filter=sum(f['age_after_filter_ms'] > 200 for f in items),
            p95_ms=times))
    summary['repeated_frame_inferences'] = sum(len(r['inference_frames']) -
        len({(f['camera'], f['frame_id']) for f in r['inference_frames']}) for r in available)
    summary['watchdog_releases'] = sum(r['watchdog_releases'] for r in available)
    name=args.stage+('-partial' if args.partial else '-scores')
    atomic_json(root/(name+'.json'),dict(summary=summary,cases=rows,frames=frames))
    print(json.dumps({k:v for k,v in summary.items() if k not in ('timing','mask_metrics','transitions')},ensure_ascii=False))


if __name__=='__main__':
    main()
