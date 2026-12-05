"""Scheduling/readiness regressions; all deadlines are real monotonic seconds."""
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from jetmax_sim_bridge.client import GatewayClient
from jetmax_sim_bridge.sim_bridge import SimBridge
from jetmax_sim_bridge.visual_grasp_controller import VisualGrasp
from jetmax_sim_bridge.gateway import Gateway
from jetmax_sim_bridge.core import IDENTITY


@pytest.mark.parametrize('available,expected', [(0,1),(3,4),(100,32)])
def test_polling_stops_on_empty_input_and_retains_callback_bound(available,expected):
    fake=SimpleNamespace(callback_count=0)
    calls=[]
    def spin_once(timeout_sec):
        calls.append(timeout_sec)
        if len(calls)<=available:fake.callback_count+=1
    fake.executor=SimpleNamespace(spin_once=spin_once)
    with patch('jetmax_sim_bridge.sim_bridge.time.monotonic',return_value=10.):
        SimBridge.spin_pending(fake)
    assert calls==[0.]*expected


def test_busy_polling_yields_to_physics_at_wall_budget():
    fake=SimpleNamespace(callback_count=0);clock=[0.];calls=[]
    def spin_once(timeout_sec):
        calls.append(1);fake.callback_count+=1;clock[0]+=.0011
    fake.executor=SimpleNamespace(spin_once=spin_once)
    with patch('jetmax_sim_bridge.sim_bridge.time.monotonic',side_effect=lambda:clock[0]):
        SimBridge.spin_pending(fake)
    assert len(calls)==2


def test_cached_ready_status_cannot_refresh_raw_state_age():
    fake=SimpleNamespace(profile=SimpleNamespace(state_age=.2),
        command_publishers={'command':SimpleNamespace(get_subscription_count=lambda:1)},
        status={'ready_for_command':True,'raw_state_age':.01,'sample_monotonic':1.})
    clock=[2.];polls=[]
    def spin_once(node,timeout_sec):
        clock[0]+=.05;polls.append(1)
        if len(polls)==3:fake.status['sample_monotonic']=clock[0]
    with patch('jetmax_sim_bridge.client.rclpy.spin_once',side_effect=spin_once),\
            patch('jetmax_sim_bridge.client.time.monotonic',side_effect=lambda:clock[0]):
        assert GatewayClient.wait_ready(fake,timeout=1.) is fake.status
    assert len(polls)==3


def test_expired_pressure_budget_does_not_publish_new_command():
    def expired():raise RuntimeError('hold deadline')
    with pytest.raises(RuntimeError,match='hold deadline'):
        GatewayClient.execute(SimpleNamespace(),'arm',{},guard=expired)


def test_return_uses_proven_descent_xy_from_measured_current_start():
    captured=[];tcp=np.array([.253,-.039,.22]);destination=np.array([.25,-.04,.166])
    fake=SimpleNamespace(strategy=True,place_xyz_m=destination,grasp_origin=np.array([.251,-.04,.165]),
        names=['x','y','z'],mount=np.zeros(3),profile=object(),evidence={},
        tcp=lambda:tcp,ik=lambda xyz:dict(zip(['x','y','z'],xyz)),state=lambda:tcp,
        planner=SimpleNamespace(ik=SimpleNamespace(forward=lambda q:q)),scene=lambda:{},
        command=lambda phase,op,payload,packet:captured.append(payload))
    def path(start,points,profile,scale):
        return [(float(i),list(point.values())) for i,point in enumerate([start,*points])]
    with patch('jetmax_sim_bridge.waypoints.interpolate_waypoints',side_effect=path):
        VisualGrasp.vertical(fake,'place_return',destination[2])
    assert list(captured[0]['joint_waypoints'][-1].values())==pytest.approx(destination)
    assert fake.evidence['motion_timing'][0]['start_xyz_m']==pytest.approx(tcp)


@pytest.mark.parametrize('lease_seq,active,session,expected', [
    (0,False,'gateway','prior'),(1,False,'gateway','new'),
    (0,True,'gateway','new'),(0,False,'old-gateway','new')])
def test_planning_cancel_targets_only_own_inactive_unreplaced_identity(lease_seq,active,session,expected):
    new=dict(command_id='new',ex_session='trial',goal_revision=1,execution_epoch=2)
    prior=dict(new,command_id='prior',execution_epoch=1)
    calls=[]
    fake=SimpleNamespace(ledger=SimpleNamespace(current=lambda:{'command':new}),stop_requested=None,
        final_state=dict(prior,execution_session=session,active=active,isaac_session='engine'),
        session='gateway',lease_seq=lease_seq,final_seq=0,action_handle=None,
        moveit=SimpleNamespace(invalidate=lambda:None),log=lambda *a,**kw:None,
        final_stop=SimpleNamespace(publish=lambda value:calls.append(value)))
    fake.publish_stop=lambda *args:Gateway.publish_stop(fake,*args)
    Gateway.begin_stop(fake,'canceled','GRIPPER_HOLD_TIMEOUT')
    import json
    stop=json.loads(calls[0].data)
    assert stop['command_id']==expected
    assert stop['execution_session']=='gateway' and stop['isaac_session']=='engine'
    assert all(k in stop for k in IDENTITY)
