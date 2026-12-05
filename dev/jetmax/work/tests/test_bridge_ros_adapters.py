"""Offline ROS message/service tests; no Isaac process or simulated task success."""
import json,unittest
from types import SimpleNamespace
from unittest.mock import patch
from pathlib import Path
from std_msgs.msg import String
from jetmax_sim_bridge.core import SCHEMA,RobotProfile,envelope
from jetmax_sim_bridge.sim_bridge import SimBridge
from jetmax_sim_bridge.moveit_adapter import MoveItAdapter
from jetmax_sim_bridge.gateway import Gateway

PROFILE=Path(__file__).resolve().parents[1]/'config/robot_profile.json'
class Publisher:
    def __init__(self): self.messages=[]
    def publish(self,msg): self.messages.append(msg)
class Future:
    def __init__(self): self.callback=None
    def add_done_callback(self,callback): self.callback=callback
class Service:
    def __init__(self): self.future=Future(); self.calls=[]
    def service_is_ready(self): return True
    def call_async(self,req): self.calls.append(req); return self.future
class Node:
    def create_publisher(self,*a): return Publisher()
    def create_subscription(self,*a): return a
    def create_client(self,*a): return Service()

class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.profile=RobotProfile.load(str(PROFILE))
        self.q=dict(self.profile.raw['initial_joint_positions']); self.dq=dict.fromkeys(self.q,0.)

    def test_disabled_gui_gate_outputs_no_targets(self):
        bridge=SimBridge(Node(),PROFILE)
        out=bridge.sample(1.,self.q,self.dq,[0.,0.,0.],[0.,0.,0.],[0.,0.,0.])
        self.assertEqual(out['joint_targets'],{}); self.assertEqual(out['base_twist'],(0.,0.,0.))
        self.assertEqual(len(bridge.raw.messages),1)
        row=json.loads(bridge.status.messages[-1].data)
        self.assertFalse(row['control_enabled']); self.assertFalse(row['physical_complete'])
        self.assertEqual(list(bridge.raw.messages[-1].position),list(self.q.values()))

    def test_frozen_sim_time_cannot_refresh_feedback(self):
        bridge=SimBridge(Node(),PROFILE,enabled=True)
        with patch('jetmax_sim_bridge.sim_bridge.time.monotonic',return_value=10.):
            bridge.sample(1.,self.q,self.dq,[0.,0.,0.],[0.,0.,0.],[0.,0.,0.])
        with patch('jetmax_sim_bridge.sim_bridge.time.monotonic',return_value=10.3):
            bridge.sample(1.,self.q,self.dq,[0.,0.,0.],[0.,0.,0.],[0.,0.,0.])
        self.assertEqual(len(bridge.raw.messages),1); self.assertEqual(len(bridge.status.messages),1)
        self.assertIsNone(bridge.base_since)

    def test_boot_session_invalidates_old_lease(self):
        bridge=SimBridge(Node(),PROFILE,enabled=True)
        command={'schema':SCHEMA,'command_id':'x','ex_session':'x','goal_revision':1,'execution_epoch':1}
        value=envelope(command,isaac_session='previous_process',execution_session='g',seq=1,
            robot_config_hash=self.profile.profile_hash,deadline_monotonic=1e30,motion_kind='arm')
        bridge.receive('lease',String(data=json.dumps(value)))
        self.assertFalse(bridge.core.active); self.assertEqual(bridge.error,'SIM_SESSION_MISMATCH')

    def test_old_thermal_stop_cannot_cancel_a_current_lease(self):
        bridge=SimBridge(Node(),PROFILE,enabled=True)
        cmd=dict(schema=SCHEMA, command_id='live', ex_session='trial', goal_revision=1, execution_epoch=1)
        lease=envelope(cmd, isaac_session=bridge.session, execution_session='live-gateway', seq=1,
                       robot_config_hash=self.profile.profile_hash, deadline_monotonic=1e30, motion_kind='arm')
        bridge.receive('lease',String(data=json.dumps(lease)))
        self.assertTrue(bridge.core.active)
        bridge.receive('stop',String(data=json.dumps({**lease,'execution_session':'old-gateway',
                                                      'reason':'GRIPPER_HOLD_TIMEOUT'})))
        self.assertEqual(bridge.error,'STOP_IDENTITY')
        self.assertTrue(bridge.core.active)
        self.assertFalse(bridge.core.pressure_expired)
        bridge.receive('stop',String(data=json.dumps({**lease,'reason':'GRIPPER_HOLD_TIMEOUT'})))
        self.assertTrue(bridge.core.pressure_expired)
        self.assertFalse(bridge.core.active)

    def test_canceled_scene_response_never_calls_planner(self):
        adapter=MoveItAdapter(Node(),self.profile); callbacks=[]; completed=[]
        adapter._apply_scene=lambda spec,done: callbacks.append(done)
        state=SimpleNamespace(positions=self.q,stamp=1.)
        adapter.plan({'joint_targets':{n:0. for n in self.profile.arm_joint_names}},state,
                     lambda result,error: completed.append((result,error)))
        adapter.invalidate(); self.assertTrue(adapter.inflight)
        callbacks[0]({'scene_ack':True},None)
        self.assertFalse(adapter.inflight); self.assertEqual(adapter.planner.calls,[]); self.assertEqual(completed,[])

    def test_late_plan_does_not_read_or_execute_result(self):
        adapter=MoveItAdapter(Node(),self.profile); completed=[]
        adapter._apply_scene=lambda spec,done: done({'scene_ack':True},None)
        adapter.plan({'joint_targets':{n:0. for n in self.profile.arm_joint_names}},
                     SimpleNamespace(positions=self.q,stamp=1.),lambda *v:completed.append(v))
        request=adapter.planner.calls[0].motion_plan_request
        self.assertEqual(request.pipeline_id,'ompl'); self.assertEqual(len(request.goal_constraints[0].joint_constraints),4)
        adapter.invalidate()
        # This object intentionally has no result(): stale callback must not touch it.
        adapter.planner.future.callback(object())
        self.assertFalse(adapter.inflight); self.assertEqual(completed,[])

    def test_gateway_late_plan_has_no_action_submission(self):
        calls=[]
        fake=SimpleNamespace(active=lambda key:False,log=lambda *a,**kw:calls.append(a[0]))
        Gateway.plan_done(fake,('old','session',1,1),object(),None)
        self.assertEqual(calls,['late_plan_discarded'])

    def test_gateway_cancel_invalidates_planning_and_sends_stop(self):
        calls=[]; record={'command':{'command_id':'x'}}
        fake=SimpleNamespace(ledger=SimpleNamespace(current=lambda:record),stop_requested=None,
            moveit=SimpleNamespace(invalidate=lambda:calls.append('invalidate')),
            publish_stop=lambda c,r:calls.append('stop'),action_handle=None,
            log=lambda *a,**kw:None)
        Gateway.begin_stop(fake,'canceled','CANCEL')
        self.assertEqual(calls,['invalidate','stop']); self.assertEqual(fake.phase,'stopping')

class GripperGateTests(unittest.TestCase):
    def test_accepted_gripper_does_not_require_nonexistent_feedback(self):
        future=Future(); handle=SimpleNamespace(accepted=True,goal_id=SimpleNamespace(uuid=bytes(16)),get_result_async=lambda:future)
        fake=SimpleNamespace(active=lambda k:True,ledger=SimpleNamespace(current=lambda:{'command':{'op':'gripper'}}),
            state=SimpleNamespace(stamp=12.),get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=13_000_000_000)),
            log=lambda *a,**k:None,action_done=lambda *a:None,begin_stop=lambda *a:self.fail(str(a)))
        with patch('jetmax_sim_bridge.gateway.time.monotonic',return_value=20.):
            Gateway.action_accepted(fake,('x','s',1,1),SimpleNamespace(result=lambda:handle))
        self.assertEqual(fake.phase,'running'); self.assertEqual(fake.feedback_since,20.)
        self.assertEqual(fake.feedback_stamp,13.); self.assertIsNotNone(future.callback)

    def test_gripper_raw_stream_is_exact_target_and_still_stamped(self):
        from sensor_msgs.msg import JointState
        from jetmax_sim_bridge.bounded import gripper_target
        profile=RobotProfile.load(str(PROFILE)); payload={'width_m':.06,'max_effort':.3}
        command={'schema':SCHEMA,'command_id':'x','ex_session':'s','goal_revision':1,'execution_epoch':1,'op':'gripper','payload':payload}
        expected,_=gripper_target(payload,profile); publisher=Publisher(); stopped=[]
        fake=SimpleNamespace(phase='running',feedback_since=10.,stop_requested=None,feedback_stamp=12.,last_raw_stamp=-1.,
            ledger=SimpleNamespace(current=lambda:{'command':command,'lease_until':30.}),
            state=SimpleNamespace(require_fresh=lambda n:None,stamp=12.1,check_position=lambda *a:None),
            profile=profile,session='gateway',final_state={'isaac_session':'sim'},final_seq=0,
            final_command=publisher,log=lambda *a,**kw:None,begin_stop=lambda *a:stopped.append(a))
        msg=JointState();msg.name=['gripper_drive'];msg.position=[expected-.05];msg.header.stamp.sec=12;msg.header.stamp.nanosec=50_000_000
        with patch('jetmax_sim_bridge.gateway.time.monotonic',return_value=20.):
            Gateway.raw_command(fake,msg)
            self.assertEqual(publisher.messages,[])
            msg.position=[expected];msg.header.stamp.nanosec=0
            Gateway.raw_command(fake,msg)
            self.assertEqual(publisher.messages,[])
            msg.header.stamp.nanosec=50_000_000
            Gateway.raw_command(fake,msg)
        self.assertEqual(len(publisher.messages),1);self.assertEqual(stopped,[])
        self.assertEqual(fake.last_feedback,20.)

class TimingTests(unittest.TestCase):
    def test_timing_bounds_derivatives_without_changing_path(self):
        from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
        from jetmax_sim_bridge.moveit_adapter import bound_trajectory_timing
        profile=RobotProfile.load(str(PROFILE));t=JointTrajectory();t.joint_names=profile.arm_joint_names
        for i in (0,1):
            p=JointTrajectoryPoint();p.positions=[0.,.1,.1,float(i)*.2];p.velocities=[0.,0.,0.,.6];p.accelerations=[0.,0.,0.,1.6];p.time_from_start.sec=i;t.points.append(p)
        before=[list(p.positions) for p in t.points];result=bound_trajectory_timing(t,profile)
        self.assertGreater(result['uniform_time_scale'],5.);self.assertEqual(before,[list(p.positions) for p in t.points])
        self.assertLessEqual(abs(t.points[-1].velocities[-1]),.8*.15)
        self.assertLessEqual(abs(t.points[-1].accelerations[-1]),1.2*.15)
        self.assertGreaterEqual(t.points[-1].time_from_start.sec,5)

class PendingStopTests(unittest.TestCase):
    def test_cancel_interrupts_pending_normal_completion(self):
        calls=[];fake=SimpleNamespace(ledger=SimpleNamespace(current=lambda:{'command':{'command_id':'x'}}),
            stop_requested=10.,pending_outcome='succeeded',pending_reason='normal',
            publish_stop=lambda c,r:calls.append(r),log=lambda *a,**k:None)
        Gateway.begin_stop(fake,'canceled','CANCEL')
        self.assertEqual(fake.pending_outcome,'canceled');self.assertEqual(calls,['CANCEL'])

class RestartAdmissionTests(unittest.TestCase):
    def test_old_gateway_session_rejected_before_ledger_or_action(self):
        command={'schema':SCHEMA,'command_id':'old','ex_session':'s','goal_revision':1,'execution_epoch':1,'target_execution_session':'previous'}
        messages=[];fake=SimpleNamespace(session='new',ledger=SimpleNamespace(active=None),
            emit=lambda *a,**kw:messages.append(kw),log=lambda *a,**kw:None)
        Gateway.command(fake,String(data=json.dumps(command)))
        self.assertEqual(messages[0]['status'],'rejected');self.assertEqual(messages[0]['reason'],'GATEWAY_SESSION_MISMATCH')

class BaseStreamTests(unittest.TestCase):
    def test_base_phase_ignores_arm_raw_stream_before_stamp_access(self):
        fake=SimpleNamespace(phase='running',feedback_since=1.,stop_requested=None,feedback_stamp=None,
            ledger=SimpleNamespace(current=lambda:{'command':{'op':'move'}}))
        Gateway.raw_command(fake,object())

class BaseClockTests(unittest.TestCase):
    def test_slow_simulation_does_not_shorten_motion_segment(self):
        command={'schema':SCHEMA,'command_id':'c','ex_session':'s','goal_revision':1,'execution_epoch':1,'op':'move'}
        stops=[];pub=Publisher();fake=SimpleNamespace(ledger=SimpleNamespace(current=lambda:{'command':command}),
            phase='running',stop_requested=None,session='g',final_state={**command,'active':True,'execution_session':'g','source_stamp':10.,'isaac_session':'i'},
            base_sequence_started=None,base_segments=[{'duration':1.,'vx':.02,'vy':0.,'wz':0.}],
            final_seq=0,state=SimpleNamespace(stamp=10.),base_command=pub,begin_stop=lambda *a:stops.append(a))
        Gateway.advance_base(fake,100.)
        fake.final_state['source_stamp']=10.25;Gateway.advance_base(fake,102.)
        self.assertEqual(stops,[]);self.assertEqual(len(pub.messages),2)
        fake.final_state['source_stamp']=11.1;Gateway.advance_base(fake,102.1)
        self.assertEqual(stops[0][0],'succeeded')

if __name__=='__main__': unittest.main()
