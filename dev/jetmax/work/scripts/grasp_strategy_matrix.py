"""Expand a frozen strategy specification into scene fixtures and controller input."""
from copy import deepcopy
from itertools import product
import hashlib
import json
from pathlib import Path


def load_matrix(path, envelope=False):
    spec=json.loads(Path(path).read_text())
    if spec.get('schema')!='jetmax.sim.fixed_wrist_strategy.v1':
        if envelope:
            raise ValueError('Select the stepped strategy matrix for an envelope sweep')
        return spec
    matrix=json.loads((Path(path).parent/spec['base_matrix']).read_text())
    matrix.update(physics=spec['physics'],strategy=spec['strategy'],envelope=spec['envelope'])
    if spec.get('end_face_profile'):
        folder=Path(path).parent
        profile=json.loads((folder/spec['end_face_profile']).read_text())
        if profile.get('schema')!='jetmax.sim.wrist_end_faces.v1':
            raise ValueError('Unknown wrist end-face calibration')
        mount=json.loads((folder/'ros_static_vision.json').read_text())['camera_mounts']['wrist']
        marker_sha=hashlib.sha256((folder/'visual_grasp_markers.json').read_bytes()).hexdigest()
        if mount!=profile['wrist_mount'] or marker_sha!=profile['marker_definition_sha256']:
            raise ValueError('Wrist camera or marker definition changed since gauge calibration')
        matrix['strategy']['wrist_end_faces']=profile
    originals={v['id']:v for v in matrix['cases']}
    for case in matrix['cases']:
        if case['id'] in ('M05','M06','M07','M08'):
            case['expected']='REQUIRES_BASE_REPOSITION'
        if case['id']=='M10':
            case['expected']='DEPTH_CLEARANCE_FAIL'
    for update in spec['cases']:
        case=deepcopy(originals[update['parent']])
        case.update(update)
        matrix['cases'].append(case)
    if envelope:
        scan=spec['envelope']
        matrix['cases']=[]
        for parent,mu,mass,angle,offset in product(scan['parents'],scan['mu'],scan['mass_kg'],scan['yaw_deg'],scan['pose_offsets_m']):
            case=deepcopy(originals[parent])
            case.update(id=f"{parent}-f{mu:.2f}-g{mass*1000:.0f}-a{angle}-p{scan['pose_offsets_m'].index(offset)}",
                parent=parent,physics={'mu':mu,'mass_kg':mass},yaw_deg=angle,offset_m=offset,
                world_xy_m=[a+b for a,b in zip(case['world_xy_m'],offset)])
            matrix['cases'].append(case)
    return matrix


def engine_task(matrix,case):
    task=dict(shape=case['shape'],fault=case['fault'],close_effort_nm=case.get('close_effort_nm',matrix['close_effort_nm']),
              fixed_fixtures=['table','test_obstacle'] if case['neighbor'] else ['table'],
              hover_above_top_m=matrix['hover_above_top_m'],max_servo_observations=matrix['max_servo_observations'])
    scene=dict(case,physics={**matrix['physics'],**case.get('physics',{})})
    if 'strategy' in matrix:
        from grasp_strategy_physics import validate_physics
        validate_physics(scene['physics'])
        task['strategy']={**matrix['strategy'],**{k:case[k] for k in ('preload_m','stall_source','gap_width_calibration','empty_gap_px') if k in case}}
    if 'enable_relief_reclamp' in case:
        task['strategy']['enable_relief_reclamp']=case['enable_relief_reclamp']
        task['strategy']['max_preload_count']=2 if case['enable_relief_reclamp'] else 1
    if case.get('office_mug'):
        from office_mug_blind_test import fixtures
        task.update(table_m=.150,fixture_boxes=fixtures(),fixed_fixtures=[b['id'] for b in fixtures()])
    if 'office_scan' in case:
        from office_scene import fixtures as office_fixtures
        support=case['office_scan']['support_base_m']
        boxes=office_fixtures(support)
        task.update(table_m=support,fixture_boxes=boxes,fixed_fixtures=[box['id'] for box in boxes])
        task['strategy'].update(target_class=case['requested_class'],prelift_pairs_on_demand=True,**case['head_route'],
                                save_instance_masks=True,qwen_verify_mode='off',allow_red_fallback=False)
    return scene,task


def strategy_assessment(run, result, expected, counts, model_audit):
    """A uses planner/vision evidence, B uses only the independent physical evaluator."""
    columns=result.get('columns',{})
    physical=result.get('physical',{})
    a=columns.get('planning_gate_pass') is True and bool(result.get('prelift',{}).get('decision'))
    lift=physical.get('lift') or {}
    b=(set(lift.get('contacts',[]))=={'left','right'} and lift.get('lift_m',0)>=.04
       and 0<=lift.get('relative_slip_m',float('inf'))<=.02)
    faults={'LEASE_EXPIRED','TRIAL_CANCEL','STOP_NOT_PROVEN','RAW_STATE_STALE','COMMAND_DEADLINE',
            'LOCAL_JOINT_LIMIT','FINAL_NO_LEASE','ACTION_ACK_TIMEOUT','SIM_LONG_FRAME','SIM_CLOCK_FROZEN'}
    infra_errors=[]
    for line in (run/'gateway/gateway.jsonl').open():
        row=json.loads(line)
        if row.get('event') in ('stop_requested','result','final_fault','feedback'):
            reason=str(row.get('reason',''))
            if any(code in reason for code in faults):
                infra_errors.append(reason)
    detail=json.dumps(result.get('details',{}))+' '+str(result.get('outcome',''))
    c=(model_audit['passed'] and columns.get('infra_healthy') is not False and not infra_errors
       and 'outside [' not in detail)
    record=dict(A_planning_and_verify=bool(a),B_physical_lift=bool(b),C_infrastructure=bool(c),
                infra_reasons=sorted(set(infra_errors)),controller_columns=columns)
    outcome=result['outcome']
    if expected=='GRASP_PASS':
        passed=(outcome==expected and a and b and c and counts['pre_lift']==counts['lift']==1 and counts['release']==1)
    elif expected=='GRASP_SLIP_OR_DROP_AT_PRELIFT':
        passed=(outcome==expected and c and counts['pre_lift']==1 and counts['lift']==0 and counts['recovery_release']>=1)
    elif expected=='GRASP_EMPTY_OR_TOO_NARROW':
        passed=(outcome==expected and c and counts['pre_lift']==counts['lift']==0 and counts['recovery_release']>=1)
    else:
        passed=(outcome==expected and c and counts['descend']==counts['lift']==counts['stepped_close']==0)
    return record, bool(passed)


