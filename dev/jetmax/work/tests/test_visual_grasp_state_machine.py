"""Offline control sequencing tests. No simulator truth enters grasp decisions."""
import json,math,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest
from jetmax_core import GearedJawGeometry
from jetmax_core.visual_grasp_perception import GraspRejected
from jetmax_sim_bridge.visual_grasp_controller import VisualGrasp


def fake_trial(tmp_path, *, obstruction_width_m=.032):
    geometry=GearedJawGeometry()
    fake=SimpleNamespace(strategy={'step_m':.004,'pre_lift_m':.015,'stall_source':'joint'},run_dir=tmp_path,
        geometry=geometry,object=dict(shape='box',width_m=.032,length_m=.062,yaw_rad=0.,top_m=.2,table_m=.145),
        evidence=dict(requested_open_m=.07,physical={},commands=[]),
        q={'gripper_drive':geometry.width_to_joint(.07)},commanded_width_m=.07,stamp=1.,closure=None,
        close_target_q=None,pressure_deadline=None,pose=np.array([.255,0.,.17]),calls=[],final_gate_status={},started=0.,
        latest_wrist=dict(between_pads=True,gap_px=32.,confidence=None),recovering=False,
        profile=SimpleNamespace(raw={'gripper_geometry_metadata':{'pad_size_m':[.052,.002,.012]}}),
        scorer=SimpleNamespace(begin=lambda phase:None))
    (tmp_path/'grasp-injection-ack.json').write_text('{}')
    fake.tcp=lambda:fake.pose.copy()
    fake.heading=lambda *a:0.
    fake.pressure_guard=lambda **kw:None
    fake.confirm_watchdog_open=lambda *args,**kwargs:{'source_stamp':fake.stamp,'measured':True}
    fake.spin=lambda seconds=0.:None
    fake.observe_closure=lambda:VisualGrasp.observe_closure(fake)
    def wrist():
        fake.stamp+=.01
        fake.latest_wrist={**fake.latest_wrist,'target_q':fake.close_target_q,'frame':dict(
            camera='wrist',frame_id=int(round(fake.stamp*1000)),sim_time=fake.stamp,
            capture_monotonic=time.monotonic())}
        if fake.closure and fake.close_target_q is not None: fake.observe_closure()
        return fake.latest_wrist
    fake.closure_wrist=wrist
    def grip(phase,width):
        fake.calls.append(phase)
        fake.commanded_width_m=float(width)
        fake.q['gripper_drive']=geometry.width_to_joint(max(obstruction_width_m,width))
    fake.grip=grip
    def settle(seconds):
        if fake.closure:
            for _ in range(6):
                fake.stamp+=.1
                fake.observe_closure()
    fake.wait_settle=settle
    fake.closure_window=lambda start:settle(max(0.,.45-(fake.stamp-start)))
    fake.rig=SimpleNamespace(timeout_s=20.)
    fake.visual_step=lambda phase,op:VisualGrasp.visual_step(fake,phase,op)
    fake.planner=SimpleNamespace(assert_fresh=lambda packets:None)
    def sample(label):
        sample={'label':label,'_latest_pair':[{'capture_monotonic':time.monotonic()}]}
        fake.evidence.setdefault('prelift',{})[label]=sample
        return sample
    fake.sample_prelift=sample
    def vertical(phase,z,packet=None):
        fake.calls.append(phase);fake.pose[2]=z
    fake.vertical=vertical
    return fake


def test_verified_grasp_continues_full_lift_return_release_even_if_physics_score_false(tmp_path):
    fake=fake_trial(tmp_path)
    with patch('jetmax_core.prelift_vision.verify_prelift',return_value={'accepted':True,'tier':'fast_pass'}):
        VisualGrasp.execute_progressive(fake,{'grasp_z_m':.172})
    assert fake.calls.count('preload')==1
    assert fake.calls[-4:]==['pre_lift','lift','place_return','release']
    assert fake.evidence['columns']['planning_gate_pass']
    assert not fake.evidence['columns']['physics_lift_pass']
    assert fake.evidence['released']
    assert fake.pose[2]==pytest.approx(.172) and fake.grasp_origin[2]==pytest.approx(.17)
    assert (tmp_path/'arrived-at-grasp.json').is_file()


def test_negative_prelift_never_full_lifts_and_recovers_down_then_open(tmp_path):
    fake=fake_trial(tmp_path)
    with patch('jetmax_core.prelift_vision.verify_prelift',return_value={'accepted':False,'tier':'fast_fail'}):
        with pytest.raises(GraspRejected,match='SLIP_OR_DROP'):
            VisualGrasp.execute_progressive(fake,{'grasp_z_m':.172})
    assert 'lift' not in fake.calls
    VisualGrasp.recover(fake)
    assert fake.calls[-2:]==['recovery_lower','recovery_release']
    assert fake.evidence['released']


def test_empty_target_never_preloads_or_lifts_and_releases(tmp_path):
    fake=fake_trial(tmp_path, obstruction_width_m=0.)
    fake.latest_wrist['between_pads']=False
    with pytest.raises(GraspRejected,match='EMPTY'):
        VisualGrasp.execute_progressive(fake,{'grasp_z_m':.172})
    VisualGrasp.recover(fake)
    assert 'preload' not in fake.calls and 'pre_lift' not in fake.calls
    assert fake.calls[-1]=='recovery_release'


def test_stalled_jaws_succeed_even_when_wrist_foreground_unavailable(tmp_path):
    fake = fake_trial(tmp_path, obstruction_width_m=.032)
    fake.latest_wrist['between_pads'] = None
    with patch('jetmax_core.prelift_vision.verify_prelift', return_value={'accepted': True}):
        VisualGrasp.execute_progressive(fake, {'grasp_z_m': .172})
    assert 'preload' in fake.calls and 'lift' in fake.calls


def test_ik_selects_only_branch_with_002_rad_margin():
    from jetmax_sim_bridge.core import JointLimit
    fake=SimpleNamespace(strategy={'ik_margin_rad':.02},mount=np.zeros(3),names=['a','b','c'],
        profile=SimpleNamespace(joint_limits={n:JointLimit(-1.,1.,1.,1.,1.) for n in 'abc'}),
        state=lambda:[0.,.999,0.],planner=SimpleNamespace(ik=SimpleNamespace(
            inverse_all=lambda xyz:[(0.,.999,0.),(0.,.97,0.)])))
    assert VisualGrasp.ik(fake,[.1,0.,.2])['b']==.97
    fake.planner.ik.inverse_all=lambda xyz:[(0.,.999,0.)]
    with pytest.raises(GraspRejected,match='UNREACHABLE_IK'):
        VisualGrasp.ik(fake,[.1,0.,.2])


def test_controller_remembers_cutoff_after_opening_and_reason_change():
    fake=SimpleNamespace(strategy={},recovering=False,pressure_deadline=None,started=1.,
        final_gate_status={'reason':'CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',
            'pressure_events':[dict(event='watchdog_release',monotonic=2.)]})
    fake.strategy={'max_hold_s':15.}
    with pytest.raises(GraspRejected,match='GRIPPER_HOLD_TIMEOUT'):
        VisualGrasp.pressure_guard(fake)


def test_gateway_downgrades_pending_success_when_hold_watchdog_trips():
    from std_msgs.msg import String
    from jetmax_sim_bridge.gateway import Gateway
    from jetmax_sim_bridge.core import SCHEMA
    command=dict(command_id='test',ex_session='trial',goal_revision=1,execution_epoch=1)
    calls=[]
    fake=SimpleNamespace(final_state={},ledger=SimpleNamespace(current=lambda:{'command':command}),
        phase='stopping',session='gateway',begin_stop=lambda *a:calls.append(a),log=lambda *a,**kw:None)
    value=dict(schema=SCHEMA,**command,source_stamp=1.,execution_session='gateway',
        reason='CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',pressure_expired=True,active=False)
    Gateway.final_status(fake,String(data=json.dumps(value)))
    assert calls==[('failed','FINAL_GATE:GRIPPER_HOLD_TIMEOUT')]


def stream_raw_joints(fake):
    fake.profile.stop_velocity=.01;fake.profile.state_age=.5
    fake.received=time.monotonic();fake.stable_since=None
    stamp=fake.stamp+.01
    msg=SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
        sec=int(stamp),nanosec=round((stamp-int(stamp))*1e9))),
        name=['gripper_drive'],position=[fake.q['gripper_drive']],velocity=[0.])
    VisualGrasp.joints(fake,msg)


def test_joint_callbacks_during_preload_and_release_have_retired_observer(tmp_path):
    fake=fake_trial(tmp_path);original=fake.grip;streamed=[]
    def grip(phase,width):
        original(phase,width)
        if phase in ('preload','release'):
            assert fake.closure is None and fake.close_target_q is None
            stream_raw_joints(fake);streamed.append(phase)
    fake.grip=grip
    with patch('jetmax_core.prelift_vision.verify_prelift',return_value={'accepted':True}):
        VisualGrasp.execute_progressive(fake,{'grasp_z_m':.172})
    assert streamed==['preload','release']


def test_fault_recovery_retires_observer_before_streaming_release(tmp_path):
    fake=fake_trial(tmp_path, obstruction_width_m=0.)
    fake.latest_wrist['between_pads']=False
    with pytest.raises(GraspRejected,match='EMPTY'):
        VisualGrasp.execute_progressive(fake,{'grasp_z_m':.172})
    assert fake.closure is not None
    original=fake.grip;streamed=[]
    def grip(phase,width):
        assert fake.closure is None and fake.close_target_q is None
        original(phase,width);stream_raw_joints(fake);streamed.append(phase)
    fake.grip=grip
    VisualGrasp.recover(fake)
    assert streamed==['recovery_release']


@pytest.mark.parametrize('actual_open,matching_session,confirmed', [
    (True,True,True), (False,True,False), (True,False,False)])
def test_rejected_release_requires_new_open_readback_from_cutoff_session(tmp_path, actual_open, matching_session, confirmed):
    fake=fake_trial(tmp_path)
    fake.grasp_origin=fake.pose.copy(); fake.place_z_m=fake.pose[2]
    fake.started=4.; fake.received=4.; fake.profile.state_age=.2
    fake.final_gate_status={'engine_session':'current','source_stamp':fake.stamp}
    fake.confirm_watchdog_open=lambda *args,**kwargs:VisualGrasp.confirm_watchdog_open(fake,*args,**kwargs)
    clock=[5.]
    def stream(seconds):
        clock[0]+=.05
        fake.received=clock[0]; fake.stamp+=.05
        fake.q['gripper_drive']=fake.geometry.width_to_joint(.110 if actual_open else .035)
        fake.final_gate_status=dict(engine_session='current' if matching_session else 'old',
            source_stamp=fake.stamp,sample_monotonic=clock[0],pressure_expired=False,pressure_since_monotonic=None,
            pressure_events=[dict(event='watchdog_release',monotonic=4.5)])
    fake.spin=stream
    def rejected(*args):
        raise GraspRejected('CONTROL_STAGE_FAILED')
    fake.grip=rejected
    with patch('time.monotonic',side_effect=lambda:clock[0]):
        VisualGrasp.recover(fake)
    assert fake.evidence['recovery']['release_confirmed'] is confirmed
    if confirmed:
        assert fake.evidence['release_source']=='watchdog_measured_open'
        assert fake.evidence['release_observation']['width_m']==pytest.approx(.110)


def test_rejected_release_observes_existing_watchdog_deadline_beyond_three_seconds(tmp_path):
    fake=fake_trial(tmp_path)
    fake.started=0.;fake.received=5.;fake.profile.state_age=.2;fake.pressure_deadline=11.
    clock=[5.];prior=fake.stamp
    def stream(seconds):
        clock[0]+=.05;fake.received=clock[0];fake.stamp+=.01
        opened=clock[0]>=11.1
        fake.q['gripper_drive']=fake.geometry.width_to_joint(.110 if opened else .035)
        fake.final_gate_status=dict(engine_session='current',source_stamp=fake.stamp,
            sample_monotonic=clock[0],pressure_expired=not opened,
            pressure_since_monotonic=None if opened else 1.,
            pressure_events=[dict(event='watchdog_release',monotonic=11.)] if opened else [])
    fake.spin=stream
    with patch('time.monotonic',side_effect=lambda:clock[0]):
        observed=VisualGrasp.confirm_watchdog_open(fake,'current',prior,5.)
    assert observed is not None and 11.1<=clock[0]<14.


def test_recovery_does_not_close_or_lower_after_watchdog_open(tmp_path):
    fake=fake_trial(tmp_path);fake.grasp_origin=fake.pose.copy();fake.place_z_m=.16
    fake.final_gate_status={'engine_session':'current','source_stamp':fake.stamp,
        'pressure_events':[dict(event='watchdog_release',monotonic=1.)]}
    fake.q['gripper_drive']=fake.geometry.width_to_joint(.110)
    VisualGrasp.recover(fake)
    assert fake.calls==[]
    assert fake.evidence['release_source']=='watchdog_measured_open'


def test_recovery_release_target_cannot_narrow_existing_opening(tmp_path):
    fake=fake_trial(tmp_path);fake.grasp_origin=fake.pose.copy();fake.place_z_m=fake.pose[2]
    fake.q['gripper_drive']=fake.geometry.width_to_joint(.120)
    widths=[];fake.grip=lambda phase,width:widths.append(width)
    VisualGrasp.recover(fake)
    assert widths==pytest.approx([.120])


def test_controller_success_without_open_readback_is_not_release(tmp_path):
    fake=fake_trial(tmp_path);fake.grasp_origin=fake.pose.copy();fake.place_z_m=fake.pose[2]
    fake.confirm_watchdog_open=lambda *args,**kwargs:None
    VisualGrasp.recover(fake)
    assert not fake.evidence['recovery']['release_confirmed']
    assert fake.evidence['recovery']['errors']==['GRIPPER_RELEASE_UNCONFIRMED']

