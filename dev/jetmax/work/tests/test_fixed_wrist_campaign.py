"""Campaign resume/retry tests use fake executions and never start physics or ROS."""
import copy
import json
from pathlib import Path
import sys
import uuid

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import run_fixed_wrist_campaign as campaign
from grasp_strategy_matrix import load_matrix


def fixture_campaign(tmp_path, count=1, retries=1):
    source = tmp_path / 'source.py'; source.write_text('frozen = True\n')
    matrix = {'physics': {'step_hz':120}, 'cases': [dict(id=f'M{i+1:02d}', expected='GRASP_PASS') for i in range(count)]}
    selection = campaign.make_selection(matrix, ['isaac'], [120])
    root = tmp_path / 'campaign'
    campaign.create_campaign(root, matrix, selection, {str(source):campaign.sha(source)},
        max_infra_retries=retries, work=tmp_path, inventory=False)
    return root, source


def test_relative_campaign_sends_absolute_paths_to_child_processes(tmp_path, monkeypatch):
    root, _ = fixture_campaign(tmp_path)
    monkeypatch.chdir(tmp_path)
    def execute(task, attempt_path, sessions):
        assert attempt_path.is_absolute() and attempt_path.is_relative_to(root)
        return row()
    assert campaign.run_campaign(Path(root.name), executor=execute)['complete']


def row(*, passed=True, infrastructure=False, safety=False, session=None):
    outcome = 'GRIPPER_HOLD_TIMEOUT' if safety else 'INFRASTRUCTURE_FAILURE' if infrastructure else 'GRASP_PASS'
    return dict(outcome=outcome, controller_outcome=outcome, expected='GRASP_PASS', passed=passed,
        classification='infrastructure_failure' if infrastructure else 'physical_pass' if passed else 'unexpected_result',
        engine_session=session or uuid.uuid4().hex,
        detail={'stage':'engine_start','error':'startup timed out'} if infrastructure else None,
        model_audit={'strategy_columns':dict(A_planning_and_verify=not infrastructure,
            B_physical_lift=passed, C_infrastructure=not infrastructure,infra_reasons=[])})


def state(root):
    return campaign.read(root / 'checkpoint.json')


def test_resume_skips_complete_cases_and_never_reuses_attempt_root(tmp_path):
    root, _ = fixture_campaign(tmp_path, count=2)
    paths=[]
    def execute(task,path,sessions):
        paths.append(path); return row()
    first=campaign.run_campaign(root,executor=execute,max_cases=1)
    assert not first['complete'] and len(paths)==1
    second=campaign.run_campaign(root,executor=execute)
    assert second['complete'] and len(paths)==len(set(paths))==2
    assert second['distinct_engine_sessions']==2
    campaign.run_campaign(root,executor=lambda *a:pytest.fail('completed cases reran'))


def test_retry_is_bounded_and_failed_attempt_is_preserved_across_resume(tmp_path):
    root,_=fixture_campaign(tmp_path)
    calls=[]
    def execute(task,path,sessions):
        calls.append(path); return row(passed=False,infrastructure=True)
    first=campaign.run_campaign(root,executor=execute,max_cases=1)
    assert first['task_status']=={'pending':1}
    last=campaign.run_campaign(root,executor=execute)
    assert last['task_status']=={'exhausted':1} and len(calls)==2
    assert all((p/'terminal.json').is_file() for p in calls)
    campaign.run_campaign(root,executor=lambda *a:pytest.fail('retry ceiling bypassed'))


@pytest.mark.parametrize('result',[row(passed=False),row(passed=False,safety=True),
    {**row(passed=False,infrastructure=True),'detail':{'stage':'evidence_audit','error':'source mismatch'}}])
def test_physics_safety_and_integrity_failures_are_never_retried(tmp_path,result):
    root,_=fixture_campaign(tmp_path,retries=3)
    calls=[]
    campaign.run_campaign(root,executor=lambda *a:(calls.append(a) or copy.deepcopy(result)))
    assert len(calls)==1
    receipt=campaign.read(calls[0][1]/'terminal.json')
    assert not receipt['fault']['retryable']


def test_recorded_isaac_linkage_guard_ends_the_case_without_retry(tmp_path):
    root, _ = fixture_campaign(tmp_path, retries=3)
    def execute(task, folder, sessions):
        trial = folder/task['case']['id']
        trial.mkdir()
        campaign.atomic_json(trial/'physics_failure.json', dict(time=2., error="Mimic relation not maintained: {'shoulder_level': -0.03036}"))
        return dict(row(passed=False, infrastructure=True), detail=dict(stage='controller', error='engine exited'))
    summary = campaign.run_campaign(root, executor=execute)
    assert summary['attempts'] == 1 and summary['complete']
    receipt, = root.glob('attempts/*/*/terminal.json')
    recorded = campaign.read(receipt)
    assert recorded['fault']['kind'] == 'physics' and not recorded['fault']['retryable']
    assert recorded['row']['outcome'] == 'PHYSICS_CONSTRAINT_INTERRUPTED'
    assert recorded['row']['adapter_outcome'] == 'INFRASTRUCTURE_FAILURE'
    assert recorded['row']['physics_guard']['sha256'] == campaign.sha(recorded['row']['physics_guard']['file'])


def test_completed_receipt_recovers_checkpoint_crash_without_new_execution(tmp_path,monkeypatch):
    root,_=fixture_campaign(tmp_path)
    original=campaign.apply_receipt
    monkeypatch.setattr(campaign,'apply_receipt',lambda *a:(_ for _ in ()).throw(KeyboardInterrupt()))
    with pytest.raises(KeyboardInterrupt):campaign.run_campaign(root,executor=lambda *a:row())
    assert next(iter(state(root)['tasks'].values()))['status']=='running'
    monkeypatch.setattr(campaign,'apply_receipt',original)
    result=campaign.run_campaign(root,executor=lambda *a:pytest.fail('receipt replay launched physics'))
    assert result['complete'] and result['attempts']==1


def test_interruption_without_result_is_recorded_then_bounded_retry(tmp_path):
    root,_=fixture_campaign(tmp_path)
    with pytest.raises(KeyboardInterrupt):
        campaign.run_campaign(root,executor=lambda *a:(_ for _ in ()).throw(KeyboardInterrupt()))
    result=campaign.run_campaign(root,executor=lambda *a:row())
    assert result['complete'] and result['attempts']==2
    first=next(iter(state(root)['tasks'].values()))['attempts'][0]
    assert first['outcome']=='CAMPAIGN_INTERRUPTED'
    assert campaign.read(root/first['relative_root']/'terminal.json')['recovered']


def test_completed_physical_failure_after_crash_is_audited_not_retried(tmp_path):
    root,_=fixture_campaign(tmp_path)
    def interrupted(task,path,sessions):
        target=path/task['case']['id'];target.mkdir();(target/'result.json').write_text('{}')
        raise KeyboardInterrupt
    with pytest.raises(KeyboardInterrupt):campaign.run_campaign(root,executor=interrupted)
    result=campaign.run_campaign(root,executor=lambda *a:pytest.fail('physical failure retried'),
        recover_result=lambda *a:row(passed=False))
    assert result['attempts']==1 and result['complete']


def test_source_change_before_resume_refuses_execution(tmp_path):
    root,source=fixture_campaign(tmp_path)
    source.write_text('changed')
    with pytest.raises(campaign.CampaignError,match='SOURCE_PIN_CHANGED'):
        campaign.run_campaign(root,executor=lambda *a:pytest.fail('changed source executed'))


def test_extra_backend_library_is_pinned_alongside_watched_directories(tmp_path):
    scripts = tmp_path/'scripts'
    scripts.mkdir()
    (scripts/'entry.py').write_text('# physics')
    compiled = tmp_path/'backend.so'
    compiled.write_bytes(b'frozen')
    pins = campaign.snapshot_sources(tmp_path, [compiled])
    root = tmp_path/'run'
    campaign.create_campaign(root, {}, [], pins, work=tmp_path)
    manifest, _ = campaign.load_campaign(root)
    assert manifest['additional_inputs'] == [str(compiled)]
    compiled.write_bytes(b'changed')
    with pytest.raises(campaign.CampaignError, match='backend.so'):
        campaign.load_campaign(root)
    compiled.write_bytes(b'frozen')
    (scripts/'new.py').touch()
    with pytest.raises(campaign.CampaignError, match='new.py'):
        campaign.load_campaign(root)


def test_source_drift_during_attempt_is_durable_integrity_failure(tmp_path):
    root,source=fixture_campaign(tmp_path)
    def execute(*args):
        source.write_text('changed during motion');return row()
    campaign.run_campaign(root,executor=execute)
    task=next(iter(state(root)['tasks'].values()))
    assert task['attempts'][0]['outcome']=='SOURCE_PIN_CHANGED_DURING_ATTEMPT'
    assert task['attempts'][0]['fault']['kind']=='integrity'
    assert not task['attempts'][0]['fault']['retryable']


def test_live_owned_orphan_prevents_resume_and_is_not_killed(tmp_path):
    import os
    root,_=fixture_campaign(tmp_path)
    def interrupted(task,path,sessions):
        campaign.atomic_json(path/'processes/x.launch.json',{'token':'x'})
        campaign.atomic_json(path/'processes/x.pid.json',campaign.process_identity(os.getpid()))
        raise KeyboardInterrupt
    with pytest.raises(KeyboardInterrupt):campaign.run_campaign(root,executor=interrupted)
    with pytest.raises(campaign.CampaignError,match='OWNED_PROCESS_STILL_RUNNING'):
        campaign.run_campaign(root,executor=lambda *a:pytest.fail('overlapped orphan'))


def test_manifest_and_receipt_tampering_are_detected(tmp_path):
    root,_=fixture_campaign(tmp_path)
    campaign.run_campaign(root,executor=lambda *a:row())
    attempt=next(iter(state(root)['tasks'].values()))['attempts'][0]
    (root/attempt['relative_root']/'terminal.json').write_text('{}')
    with pytest.raises(campaign.CampaignError,match='TERMINAL_RECEIPT_CHANGED'):campaign.load_campaign(root)


def test_engine_session_reuse_is_rejected(tmp_path):
    root,_=fixture_campaign(tmp_path,count=2)
    with pytest.raises(campaign.CampaignError,match='DUPLICATE_ENGINE_SESSION'):
        campaign.run_campaign(root,executor=lambda *a:row(session='same-session'))


def test_full_frozen_grid_is_432_per_engine_rate():
    matrix=load_matrix(Path(__file__).resolve().parents[1]/'config/fixed_wrist_strategy.json',True)
    assert len(matrix['cases'])==432
    assert len(campaign.make_selection(matrix,['isaac'],[120]))==432
    assert len(campaign.make_selection(matrix,['isaac','mujoco','gazebo'],[120,240]))==2592


def test_process_identity_rejects_pid_reuse():
    import os
    actual=campaign.process_identity(os.getpid())
    assert campaign.process_is_alive(actual)
    assert not campaign.process_is_alive({**actual,'start_ticks':actual['start_ticks']-1})


def test_different_campaigns_share_one_dispatch_lock(tmp_path):
    first=tmp_path/'first';second=tmp_path/'second';first.mkdir();second.mkdir()
    with campaign.campaign_lock(first,tmp_path):
        with pytest.raises(campaign.CampaignError,match='ANOTHER_CAMPAIGN'):
            with campaign.campaign_lock(second,tmp_path):pytest.fail('parallel dispatch admitted')
