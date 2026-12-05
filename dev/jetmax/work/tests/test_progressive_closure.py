import math
from pathlib import Path
import pytest
from jetmax_core import GearedJawGeometry
from jetmax_core.visual_grasp_perception import GraspRejected
from jetmax_core.progressive_closure import ProgressiveClosure as Closure,closure_limits,fixed_wrist_precheck
from jetmax_sim_bridge.core import RobotProfile,SCHEMA,envelope,Rejected
from jetmax_sim_bridge.sim_gate import JetMaxFinalGate

G=GearedJawGeometry()
OBJ=dict(shape='box',width_m=.032,length_m=.062,yaw_rad=math.radians(30))
LIMITS=closure_limits(OBJ,.057,G)
CONTACT=dict(top_m=.2,table_m=.1,pad_height_m=.012)

class ProgressiveClosure(Closure):
    def __init__(self,limits,geometry,config=None):
        cfg = {'stall_source': 'joint', **(config or {})}
        super().__init__(limits,geometry,cfg,contact_geometry=CONTACT)
    def observe(self,stamp,q,target,wrist):
        if self.command_q!=target:
            self.begin_step(target,stamp,stamp)
        frame=dict(camera='wrist',frame_id=int(stamp*1000),sim_time=stamp,capture_monotonic=stamp)
        return super().observe(stamp,q,target,{**wrist,'frame':frame,'target_q':target},
            tcp_z_m=.15,now=stamp)


def test_steps_follow_short_side_and_allow_exactly_one_preload():
    c=ProgressiveClosure(LIMITS,G)
    w=.060
    while w>.032: w=c.next_width(w)
    assert w<.057-.004  # Pass the old one-shot projected target.
    q=G.width_to_joint(.032); target=G.width_to_joint(.026)
    for stamp in (0.,.2,.4): c.observe(stamp,q,target,dict(between_pads=True))
    assert c.stalled
    preload=c.preload_width(w)
    assert preload>=LIMITS['floor_m']
    assert G.width_to_joint(w)-G.width_to_joint(preload)<=math.radians(6)
    with pytest.raises(GraspRejected): c.preload_width(w)
    with pytest.raises(GraspRejected): c.next_width(w)

@pytest.mark.parametrize('q,target,foreground',[
    (.24,.24,True),(.24,.20,False),(.0,.0,True),(.65,.61,True)])
def test_no_stall_for_reached_goal_empty_limit_or_bad_width(q,target,foreground):
    c=ProgressiveClosure(LIMITS,G)
    for stamp in (0.,.2,.4,.6): c.observe(stamp,q,target,dict(between_pads=foreground))
    # Empty/below-valid_min_m never stalls even without foreground gate.
    if target == .0 or q == target:
        assert not c.stalled

def test_micro_jitter_does_not_block_slide_window_stall():
    c=ProgressiveClosure(LIMITS,G)
    q=G.width_to_joint(.032)
    for stamp,noise in ((0.,0.),(.1,.001),(.2,-.001),(.3,.001),(.4,0.)):
        c.observe(stamp,q+noise,q-.03,dict(between_pads=True))
    assert c.stalled

def test_frozen_sensor_stamp_never_completes_window():
    c=ProgressiveClosure(LIMITS,G)
    for _ in range(30): c.observe(1.,.24,.20,dict(between_pads=True))
    assert not c.stalled

def test_empty_at_floor_raises_empty_when_no_stall():
    c=ProgressiveClosure(LIMITS,G)
    with pytest.raises(GraspRejected,match='OBSERVATION_INSUFFICIENT|EMPTY'):
        c.next_width(LIMITS['floor_m'])
    with pytest.raises(GraspRejected,match='EMPTY'):
        c.next_width(LIMITS['floor_m'],measured_initial_width=LIMITS['floor_m'])
    target=G.width_to_joint(LIMITS['floor_m'])
    for stamp in (1.,1.2,1.4):
        c.observe(stamp,target+.03,target,dict(between_pads=None))
    with pytest.raises(GraspRejected,match='OBSERVATION_INSUFFICIENT'):
        c.next_width(LIMITS['floor_m'])
    for stamp in (1.6,1.8,2.0):
        c.observe(stamp,target,target,dict(between_pads=None))
    with pytest.raises(GraspRejected,match='EMPTY'):
        c.next_width(LIMITS['floor_m'])

def test_wrist_stall_requires_calibration_and_two_inward_steps_no_encoder():
    with pytest.raises(GraspRejected,match='CALIBRATION'):
        ProgressiveClosure(LIMITS,G,dict(stall_source='wrist'))
    c=ProgressiveClosure(LIMITS,G,dict(stall_source='wrist',empty_gap_px=5.,
        gap_width_calibration=dict(gap_px=[0.,100.],width_m=[0.,.1])))
    for stamp,target in enumerate((.28,.25,.22)):
        c.observe(stamp,None,target,dict(between_pads=True,gap_px=32.))
    assert c.stalled
    c=ProgressiveClosure(LIMITS,G,c.config)
    for stamp in range(6): c.observe(stamp,None,.25,dict(between_pads=True,gap_px=32.))
    assert not c.stalled

@pytest.mark.parametrize('yaw,code',[(30,None),(45,'REQUIRES_BASE_REPOSITION'),(75,'REQUIRES_BASE_REPOSITION'),(90,'REQUIRES_BASE_REPOSITION')])
def test_fixed_wrist_precheck_from_obb(yaw,code):
    obj={**OBJ,'yaw_rad':math.radians(yaw)}
    if code:
        with pytest.raises(GraspRejected,match=code): fixed_wrist_precheck(obj,0.,G,{'friction_estimate':.5})
    else: assert fixed_wrist_precheck(obj,0.,G,{'friction_estimate':.5})['decision']=='DIRECT_GRASP'

def make_gate(limit=1.):
    p=RobotProfile.load(Path(__file__).resolve().parents[1]/'config/robot_profile.json')
    p.raw={**p.raw,'max_hold_s':limit}
    gate=JetMaxFinalGate(p)
    q={n:0. for n in p.names}; q['gripper_drive']=.3
    gate.hold=dict(q); gate.hold['gripper_drive']=.2
    return gate,q,dict.fromkeys(q,0.)

def test_pressure_deadline_survives_normal_arm_transition_and_failed_grant():
    gate,q,dq=make_gate()
    gate.tick(10.,1.,q,dq)
    assert gate.pressure_deadline==11.
    gate.active=True;gate.motion_kind='arm';gate.targets={'arm_base':.1}
    gate.stop('CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',q)
    with pytest.raises(Rejected):gate.grant({},10.1)
    for i in range(1,11): out=gate.tick(10.+i*.1,1.+i*.1,q,dq)
    assert gate.reason=='GRIPPER_HOLD_TIMEOUT'
    assert out['gripper_drive']>=gate.release_q
    assert gate.pressure_events[-1]['duration_s']==pytest.approx(1.)

def test_cancel_releases_pressure_and_does_not_reclose():
    gate,q,dq=make_gate()
    gate.tick(10.,1.,q,dq)
    gate.stop('CANCEL',q)
    out=gate.tick(10.1,1.1,q,dq)
    assert out['gripper_drive']==q['gripper_drive']
    assert gate.pressure_deadline is None

def test_watchdog_open_survives_repeated_stop_and_blocks_rearm():
    gate,q,dq=make_gate(.2)
    gate.tick(10.,1.,q,dq);gate.tick(10.1,1.1,q,dq)
    out=gate.tick(10.2,1.2,q,dq)
    gate.stop('CANCEL',q)
    assert gate.tick(10.3,1.3,q,dq)['gripper_drive']==out['gripper_drive']
    with pytest.raises(Rejected,match='RELEASE_PENDING'):
        gate.grant(dict(motion_kind='arm'),10.3)

def test_normal_stop_keeps_closing_target_with_high_instantaneous_velocity():
    gate,q,dq=make_gate()
    gate.active=True;gate.motion_kind='gripper';gate.targets={'gripper_drive':.2}
    gate.local_velocities={'gripper_drive':.05}
    gate.stop('CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',q)
    assert gate.hold['gripper_drive']==.2
    assert not gate.object_between_fingers()

def test_hard_hold_limit_cannot_be_configured_above_15_seconds():
    with pytest.raises(Rejected,match='HOLD_LIMIT'):make_gate(15.1)


def test_normal_completion_heartbeat_cannot_erase_watchdog_fault():
    gate,q,dq=make_gate(.2)
    gate.tick(10.,1.,q,dq);gate.tick(10.1,1.1,q,dq);gate.tick(10.2,1.2,q,dq)
    gate.stop('CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',q)
    assert gate.reason=='GRIPPER_HOLD_TIMEOUT'
    gate.tick(10.3,1.3,q,dq)
    assert gate.reason=='GRIPPER_HOLD_TIMEOUT'


def test_thermal_cancel_between_steps_opens_without_waiting_for_a_recovery_goal():
    gate,q,dq=make_gate()
    gate.key=('test-grasp', 1)
    gate.tick(10.,1.,q,dq,{'gripper_drive':.2})
    gate.stop('CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',q)
    gate.stop('GRIPPER_HOLD_TIMEOUT',q)
    gate.stop('CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',q)
    out=gate.tick(10.99,1.05,q,dq,{'gripper_drive':.2})
    assert out['gripper_drive']>=gate.release_q
    assert gate.pressure_deadline==11.
    gate.tick(11.01,1.07,q,dq,{'gripper_drive':gate.release_q})
    assert gate.pressure_deadline is None and gate.pressure_expired
    assert sum(r['event']=='watchdog_release' for r in gate.pressure_events)==1
    q['gripper_drive']=gate.release_q
    gate.tick(11.03,1.09,q,dq,{'gripper_drive':gate.release_q})
    assert not gate.pressure_expired


def test_rate_limited_drive_records_load_until_outward_target_is_applied():
    gate,q,dq=make_gate(.3)
    gate.tick(1.,1.,q,dq,{'gripper_drive':.2})
    gate.stop('CANCEL',q)
    gate.tick(1.1,1.1,q,dq,{'gripper_drive':.2})
    assert gate.pressure_deadline==1.3
    output=gate.tick(1.31,1.2,q,dq,{'gripper_drive':.2})
    assert output['gripper_drive']>=gate.release_q
    assert gate.pressure_since==1.
    gate.tick(1.35,1.3,q,dq,{'gripper_drive':gate.release_q})
    assert gate.pressure_since is None
