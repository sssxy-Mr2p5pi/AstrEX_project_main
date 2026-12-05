import math
import pytest
from jetmax_core import GearedJawGeometry
from jetmax_core.progressive_closure import ProgressiveClosure,contact_height_gap,closure_limits
from jetmax_core.visual_grasp_perception import GraspRejected

G=GearedJawGeometry()
CONTACT=dict(top_m=.24,table_m=.145,pad_height_m=.012)
LIMITS=closure_limits(dict(width_m=.051),.051,G)

def closure(source='joint',contact=None):
    config=dict(stall_source=source)
    if source=='wrist':config.update(empty_gap_px=5.,gap_width_calibration=dict(gap_px=[0.,132.],width_m=[0.,.132]))
    return ProgressiveClosure(LIMITS,G,config,contact_geometry=contact or CONTACT)

def image(i,stamp,now,q,foreground=True):
    return dict(between_pads=foreground,gap_px=58.,target_q=q,frame=dict(
        camera='wrist',frame_id=i,sim_time=stamp,capture_monotonic=now))

def feed(c,stamp,q,target,w=None,now=None,tcp=.19):
    return c.observe(stamp,q,target,w or {},tcp_z_m=tcp,now=stamp if now is None else now)

def buffer(c,q,target):
    c.begin_step(target,0.,0.)
    for i in range(5): feed(c,i*.1,q,target)

@pytest.mark.parametrize('q',[0.,.2,.45,.8])
def test_full_overlap_uses_upper_inner_face(q):
    w=G.joint_to_width(q);out=contact_height_gap(w,G,.19,CONTACT)
    assert out['contact_gap_m']==pytest.approx(w-.012*math.sin(q))
    assert out['overlap_m']==pytest.approx(.012*math.cos(q))

@pytest.mark.parametrize('top_delta,table_delta',[(.002,-.1),(.1,.001)])
def test_span_clips_at_actual_object_boundary(top_delta,table_delta):
    q=.4;w=G.joint_to_width(q);zref=.19+G.tcp_down-G.contact_reference_down(q)
    out=contact_height_gap(w,G,.19,dict(CONTACT,top_m=zref+top_delta,table_m=zref+table_delta))
    assert out['overlap_high_m']==pytest.approx(min(zref+top_delta,zref+.006*math.cos(q)))
    assert out['overlap_low_m']==pytest.approx(max(zref+table_delta,zref-.006*math.cos(q)))
    assert out['contact_gap_m']==pytest.approx(w-2*(out['overlap_high_m']-zref)*math.tan(q))

def test_joint_lag_suffices_without_valid_max_or_foreground():
    c=closure();q=G.width_to_joint(.058);target=q-.04;buffer(c,q,target)
    assert feed(c,.4,q,target,image(2,.4,.4,target),tcp=.19)
    assert c.last_proof['lag_rad'] >= .025

@pytest.mark.parametrize('change',[dict(top_m=float('nan')),dict(table_m=.3),dict(pad_height_m=0),dict(pad_height_m=float('inf'))])
def test_invalid_geometry_fails_closed(change):
    with pytest.raises(GraspRejected,match='GEOMETRY'):
        contact_height_gap(.058,G,.19,dict(CONTACT,**change))

def test_valid_max_m_unbounded_allows_flared_rims():
    c=closure();q=G.width_to_joint(.0583);target=q-.04;buffer(c,q,target)
    assert LIMITS['valid_min_m']<=.0583<=LIMITS['valid_max_m']
    assert feed(c,.4,q,target,image(1,.3,.3,target))
    assert c.last_gap['contact_gap_m']<LIMITS['valid_max_m']
    assert c.last_proof['span_s']==pytest.approx(.4)

def test_joint_window_no_longer_requires_wrist_foreground():
    c=closure();q=G.width_to_joint(.058);target=q-.04;buffer(c,q,target)
    assert feed(c,.4,q,target)
    c=closure();c.begin_step(target,0.,0.)
    for i in range(10): assert not feed(c,.1,q,target)
    assert len(c.samples)==1

@pytest.mark.parametrize('kind',['no_lag','too_narrow'])
def test_lag_and_min_width_remain_required(kind):
    c=closure();q=G.width_to_joint(.058);target=q-.04
    if kind=='no_lag':target=q-.02
    if kind=='too_narrow':q=G.width_to_joint(.015);target=q-.04
    buffer(c,q,target)
    assert not feed(c,.4,q,target)

def test_target_change_cannot_reuse_pair_or_joint_samples():
    c=closure();q=G.width_to_joint(.058);target=q-.02;buffer(c,q,target)
    feed(c,.4,q,target,image(1,.3,.3,target));feed(c,.4,q,target,image(2,.4,.4,target))
    target-=.02;c.begin_step(target,.4,.4)
    assert not feed(c,.5,q,target,image(2,.4,.4,target))
    assert len(c.foreground_frames)==0 and len(c.samples)==1
    with pytest.raises(GraspRejected,match='COMMAND_MISMATCH'):feed(c,.6,q,target-.01)

def test_wrist_geometry_ignores_any_encoder_and_uses_calibrated_width():
    class Forbidden:
        def __float__(self):raise AssertionError('encoder used')
    c=closure('wrist')
    for i,target in enumerate((.43,.40,.37)):
        c.begin_step(target,float(i),float(i))
        result=feed(c,i+.1,Forbidden(),target,image(i+1,i+.1,i+.1,target))
    assert result and c.reference_width(Forbidden(),dict(gap_px=58.))==pytest.approx(.058)
    assert c.last_gap['joint_rad']==pytest.approx(G.width_to_joint(.058))
    assert c.last_gap['reference_width_m']==pytest.approx(.058)

def test_wrist_same_capture_cannot_prove_three_issued_steps():
    c=closure('wrist')
    for target in (.43,.40,.37):
        c.begin_step(target,0.,0.)
        assert not feed(c,.1,None,target,image(1,.1,.1,target))
    assert len(c.wrist_steps)==1

def test_floor_limits_and_one_preload_are_unchanged():
    assert LIMITS==dict(short_m=.051,projected_m=.051,rim_m=.051,floor_m=.051-.009,
        valid_min_m=.051-.006,valid_max_m=G.max_width)
    c=closure();q=G.width_to_joint(.058);target=q-.04;buffer(c,q,target)
    feed(c,.4,q,target,image(1,.3,.3,target));feed(c,.4,q,target,image(2,.4,.4,target))
    previous=G.joint_to_width(target);width=c.preload_width(previous)
    assert width>=LIMITS['floor_m'] and previous-width<=.003+1e-12
    with pytest.raises(GraspRejected,match='PRELOAD'):c.preload_width(previous)
