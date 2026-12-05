from pathlib import Path
import numpy as np
import pytest
from jetmax_sim_bridge.core import RobotProfile, Rejected
from jetmax_sim_bridge.bounded import validate_arm_payload
from jetmax_sim_bridge.waypoints import interpolate_waypoints

profile=RobotProfile.load(Path(__file__).resolve().parents[1]/'config/robot_profile.json')
def q(x):
    return dict(zip(profile.arm_joint_names,[x,0.,0.,0.]))

@pytest.mark.parametrize('payload',[
    {'joint_waypoints':[q(0)]}, {'joint_waypoints':[q(0)]*65},
    {'joint_waypoints':[q(0),q(.26)]}, {'joint_waypoints':[q(0),q(float('nan'))]},
    {'joint_waypoints':[q(0),q(.1)],'joint_targets':q(0)},
    {'joint_waypoints':[q(0),q(.1)],'allow_terminal_object_contact':1},
    {'joint_waypoints':[q(0),q(.1)],'cartesian':True}])
def test_rejections(payload):
    with pytest.raises(Rejected):
        validate_arm_payload(payload,profile)

def test_continuous_checked_path():
    targets=[q(.06),q(.12),q(.19)]
    validate_arm_payload({'joint_waypoints':targets},profile)
    rows=interpolate_waypoints(q(0),targets,profile)
    assert rows[0][1]==[0.]*4 and rows[-1][1]==[.19,0,0,0]
    assert np.max(np.abs(np.diff([r[1] for r in rows],axis=0)))<=.02
    assert all(np.allclose(rows[i][j],0) for i in (0,-1) for j in (2,3))
    for x in (.06,.12):
        knot=next(r for r in rows if abs(r[1][0]-x)<1e-12)
        assert knot[2][0]>0
    with pytest.raises(Rejected,match='STEP_LIMIT'):
        interpolate_waypoints(q(-.22),targets,profile)


@pytest.mark.parametrize('reject_last',[False,True])
def test_service_checks_exact_trajectory_and_restores_contacts(reject_last):
    from types import SimpleNamespace
    from test_bridge_ros_adapters import Node
    from jetmax_sim_bridge.moveit_adapter import MoveItAdapter

    node=Node()
    node.get_logger=lambda:SimpleNamespace(warning=lambda msg:None)
    adapter=MoveItAdapter(node,profile)
    scene_changes=[]
    def apply(scene, callback):
        scene_changes.append(scene)
        callback({'scene_ack':True},None)
    adapter._apply_scene=apply
    payload={'joint_waypoints':[q(.04),q(.08)],'allow_terminal_object_contact':True,
             'scene':{'objects':[{'id':'red_cube'}], 'support_contacts':[dict(object_id='red_cube',support_id='table',allowed=True)]}}
    state=SimpleNamespace(positions=dict(profile.raw['initial_joint_positions']),stamp=1.)
    completed=[]
    adapter.plan(payload,state,lambda result,error:completed.append((result,error)))
    checked=[]
    while not completed:
        request=adapter.validity.calls[-1]
        joints=request.robot_state.joint_state
        checked.append([joints.position[joints.name.index(name)] for name in profile.arm_joint_names])
        allowed=scene_changes[-1].get('allow_contacts',[{'allowed':False}])[0]['allowed']
        valid=not (allowed and reject_last)
        adapter.validity.future.callback(SimpleNamespace(result=lambda:SimpleNamespace(valid=valid,contacts=[])))
    result,error=completed[0]
    assert not adapter.inflight
    assert [row['allow_contacts'][0]['allowed'] for row in scene_changes if 'allow_contacts' in row]==[False,True,False]
    assert all(scene.get('support_contacts')==payload['scene']['support_contacts'] for scene in scene_changes)
    if reject_last:
        assert result is None and error.startswith('WAYPOINT_COLLISION_AT_INDEX:')
    else:
        assert error is None
        assert checked==[point['positions'] for point in result['summary']['points']]


def test_prelift_speed_factor_scales_checked_and_executed_motion():
    normal=interpolate_waypoints(q(0),[q(.04),q(.08)],profile)
    slow=interpolate_waypoints(q(0),[q(.04),q(.08)],profile,.3)
    assert slow[-1][0]>normal[-1][0]
    assert np.max(np.abs([r[2] for r in slow]))<=.3*profile.velocity_scale*.6+1e-9
    with pytest.raises(Rejected,match='SPEED_SCALE'):
        validate_arm_payload({'joint_waypoints':[q(.04),q(.08)],'speed_scale':1.1},profile)

def test_exact_peak_retiming_respects_continuous_velocity_and_acceleration():
    from scipy.interpolate import BPoly
    from jetmax_sim_bridge.waypoints import peak_ratio
    curve=BPoly.from_derivatives([0.,.2,.9],[[[0.,0.],[0.,0.]],[[.04,.01],[.02,-.03]],[[.08,-.05],[0.,0.]]])
    times=np.linspace(0,.9,5001)
    limits=np.array([.3,.7])
    for derivative in [curve.derivative(),curve.derivative(2)]:
        dense=np.max(np.abs(derivative(times))/limits)
        assert dense-1e-10 <= peak_ratio(derivative,limits) < dense+.001
