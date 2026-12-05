import copy,math,unittest
from pathlib import Path
from jetmax_sim_bridge.core import (RobotProfile,StateCache,CommandLedger,Rejected,SCHEMA,envelope,identity,decode)
from jetmax_sim_bridge.sim_gate import JetMaxFinalGate
from jetmax_sim_bridge.bounded import validate_arm_payload,validate_base_sequence,gripper_target
PROFILE=Path(__file__).resolve().parents[1]/'config/robot_profile.json'

class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.profile=RobotProfile.load(str(PROFILE)); self.gate=JetMaxFinalGate(self.profile)
        self.q={n:0. for n in self.profile.names}; self.q['gripper_drive']=.65
        self.dq=dict.fromkeys(self.q,0.)
        self.command={'schema':SCHEMA,'command_id':'test','ex_session':'offline','goal_revision':1,'execution_epoch':1,
            'deadline_monotonic':15.,'robot_config_hash':self.profile.profile_hash,'op':'arm','payload':{}}
        self.lease=envelope(self.command,execution_session='gateway',seq=1,deadline_monotonic=15.,
                            robot_config_hash=self.profile.profile_hash,motion_kind='arm')
        self.gate.tick(10.,1.,self.q,self.dq)

    def grant(self,kind='arm'):
        self.lease['motion_kind']=kind; self.gate.grant(self.lease,10.)

    def target(self,**kwargs):
        return envelope(self.command,execution_session='gateway',seq=1,source_monotonic=10.,
            names=self.profile.arm_joint_names,positions=[.01,0.,0.,0.],**kwargs)

    def test_initial_hold_has_no_authorized_motion(self):
        self.assertFalse(self.gate.active); self.assertEqual(self.gate.base_twist,(0.,0.,0.))
        self.assertEqual(self.gate.tick(10.01,1.01,self.q,self.dq),self.q)

    def test_lease_required(self):
        with self.assertRaisesRegex(Rejected,'FINAL_NO_LEASE'): self.gate.receive(self.target(),10.)

    def test_identity_and_replay(self):
        self.grant(); target=self.target(); self.gate.receive(target,10.)
        with self.assertRaisesRegex(Rejected,'REPLAY'): self.gate.receive(target,10.01)
        with self.assertRaisesRegex(Rejected,'LEASE_REPLAY'): self.gate.grant(self.lease,10.01)
        target['command_id']='another'; target['seq']=2
        with self.assertRaisesRegex(Rejected,'IDENTITY'): self.gate.receive(target,10.01)

    def test_cancel_captures_measurement_closes_identity(self):
        self.grant(); self.gate.receive(self.target(),10.); self.gate.stop('CANCEL',self.q)
        self.assertEqual(self.gate.tick(10.01,1.01,self.q,self.dq),self.q)
        with self.assertRaisesRegex(Rejected,'CLOSED_COMMAND'): self.gate.grant({**self.lease,'seq':2},10.01)

    def test_stream_loss_stops_even_with_new_lease(self):
        self.grant(); self.gate.receive(self.target(),10.)
        self.gate.tick(10.15,1.15,self.q,self.dq)
        self.gate.grant({**self.lease,'seq':2},10.21)
        self.gate.tick(10.22,1.22,self.q,self.dq)
        self.assertEqual(self.gate.reason,'COMMAND_STREAM_STALE'); self.assertFalse(self.gate.active)

    def test_lease_expiry_without_planner(self):
        self.grant()
        for i in range(1,5): self.gate.tick(10.+i*.1,1.+i*.1,self.q,self.dq)
        self.gate.tick(10.51,1.51,self.q,self.dq)
        self.assertFalse(self.gate.active); self.assertEqual(self.gate.reason,'LEASE_EXPIRED')

    def test_long_frame_holds_before_next_write(self):
        self.grant(); self.gate.receive(self.target(),10.)
        output=self.gate.tick(10.3,1.3,self.q,self.dq)
        self.assertEqual(self.gate.reason,'SIM_LONG_FRAME'); self.assertEqual(output,self.q)

    def test_frozen_clock_and_reset_latch(self):
        self.grant(); self.gate.tick(10.21,1.,self.q,self.dq)
        self.assertEqual(self.gate.reason,'SIM_CLOCK_FROZEN')
        self.gate.tick(10.22,.5,self.q,self.dq)
        with self.assertRaisesRegex(Rejected,'SIM_RESET'): self.gate.grant({**self.lease,'command_id':'new','seq':2},10.22)

    def test_final_limits_and_full_group(self):
        self.grant(); msg=self.target(); msg['positions'][0]=999.
        with self.assertRaisesRegex(Rejected,'JOINT_LIMIT'): self.gate.receive(msg,10.)
        msg=self.target(); msg['names']=msg['names'][:1]; msg['positions']=msg['positions'][:1]
        with self.assertRaisesRegex(Rejected,'COMPLETE_GROUP'): self.gate.receive(msg,10.)

    def test_local_nonfinite_state_stops(self):
        self.grant(); self.q['arm_base']=math.nan
        self.gate.tick(10.01,1.01,self.q,self.dq)
        self.assertEqual(self.gate.reason,'INVALID_LOCAL_STATE'); self.assertFalse(self.gate.active)

    def test_gripper_cancel_does_not_continue_closing(self):
        self.grant('gripper'); msg=self.target(); msg['names']=['gripper_drive']; msg['positions']=[0.]
        self.gate.receive(msg,10.); self.q['gripper_drive']=.4; self.gate.stop('CANCEL',self.q)
        self.assertEqual(self.gate.tick(10.01,1.01,self.q,self.dq)['gripper_drive'],.4)

    def test_holonomic_lateral_and_rotational_command(self):
        self.grant('move'); msg=envelope(self.command,execution_session='gateway',seq=1,source_monotonic=10.,vx=0.,vy=.05,wz=.1)
        self.gate.receive_base(msg,10.); self.assertEqual(self.gate.base_twist,(0.,.05,.1))
        self.gate.stop('CANCEL',self.q); self.assertEqual(self.gate.base_twist,(0.,0.,0.))

    def test_base_vector_speed_limit(self):
        self.grant('move'); msg=envelope(self.command,execution_session='gateway',seq=1,source_monotonic=10.,vx=.1,vy=.1,wz=0.)
        with self.assertRaisesRegex(Rejected,'VELOCITY_LIMIT'): self.gate.receive_base(msg,10.)

    def test_finite_sequence_limits(self):
        good={'segments':[dict(vx=0.,vy=.05,wz=0.,duration=1.)]}
        self.assertEqual(len(validate_base_sequence(good,self.profile)),1)
        for field,value in [('duration',10.),('vx',.2),('wz',.5),('vy',math.nan)]:
            bad=copy.deepcopy(good); bad['segments'][0][field]=value
            with self.assertRaises(ValueError): validate_base_sequence(bad,self.profile)
        with self.assertRaisesRegex(Rejected,'BUDGET'):
            validate_base_sequence({'segments':[dict(vx=.1,vy=0.,wz=0.,duration=3.)]*2},self.profile)

    def test_gripper_metres_to_angle_and_no_effort_1000(self):
        q,effort=gripper_target({'width_m':.02,'max_effort':.3},self.profile)
        self.assertGreater(q,.02); self.assertLess(q,.8); self.assertEqual(effort,.3)
        with self.assertRaisesRegex(Rejected,'EFFORT_LIMIT'): gripper_target({'width_m':.02,'max_effort':1000.},self.profile)
        with self.assertRaisesRegex(Rejected,'METRES_REQUIRED'): gripper_target({'position':.02,'max_effort':.3},self.profile)

    def test_unsupported_pose_rejected(self):
        with self.assertRaisesRegex(Rejected,'NO_ARBITRARY_POSE'): validate_arm_payload({'target_pose':{}},self.profile)
        validate_arm_payload({'joint_targets':{n:0. for n in self.profile.arm_joint_names}},self.profile)

    def test_command_idempotence_conflict_and_old_epoch(self):
        ledger=CommandLedger(); a,fresh=ledger.admit(self.command,10.); self.assertTrue(fresh)
        _,fresh=ledger.admit(self.command,10.); self.assertFalse(fresh)
        with self.assertRaisesRegex(Rejected,'CONFLICT'): ledger.admit({**self.command,'payload':{'other':1}},10.)
        ledger.finish({'status':'canceled'})
        with self.assertRaisesRegex(Rejected,'OLD_EPOCH'): ledger.admit({**self.command,'command_id':'new'},10.)

    def test_lease_replay_cannot_extend_deadline(self):
        ledger=CommandLedger(); ledger.admit(self.command,10.)
        lease=envelope(self.command,seq=1); ledger.renew(lease,10.1,.5)
        deadline=ledger.current()['lease_until']
        with self.assertRaisesRegex(Rejected,'LEASE_SEQUENCE'): ledger.renew(lease,10.4,.5)
        self.assertEqual(ledger.current()['lease_until'],deadline)

    def test_frozen_raw_state_does_not_refresh_or_prove_stop(self):
        state=StateCache(self.profile); state.update(list(self.q),list(self.q.values()),list(self.dq.values()),1.,10.)
        self.assertFalse(state.update(list(self.q),list(self.q.values()),list(self.dq.values()),1.,10.3))
        with self.assertRaisesRegex(Rejected,'STALE'): state.require_fresh(10.3)
        self.assertFalse(state.stopped(10.6))

    def test_nonfinite_json_rejected(self):
        with self.assertRaises(Rejected): decode('{"schema":"astrex.mm.v1","x":NaN}')

class ContactHoldTests(unittest.TestCase):
    def test_normal_closing_preserves_pressure_independent_of_contact_jitter(self):
        from jetmax_sim_bridge.sim_gate import JetMaxFinalGate
        from pathlib import Path
        profile=RobotProfile.load(str(Path(__file__).resolve().parents[1]/'config/robot_profile.json'))
        for reason,bilateral,expected in [('CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',True,.19),('CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',False,.19),('CANCEL',True,.24),('LEASE_EXPIRED',True,.24)]:
            gate=JetMaxFinalGate(profile);gate.motion_kind='gripper';gate.active=True;gate.targets={'gripper_drive':.19};gate.local_velocities={'gripper_drive':0.}
            gate.engine_contacts=[{'body0':'/World/Task/Object','body1':'/World/JetMax/gripper_'+side+'_finger'} for side in (('left','right') if bilateral else ('left',))]
            q=dict(profile.raw['initial_joint_positions']);q['gripper_drive']=.24
            gate.stop(reason,q);self.assertAlmostEqual(gate.hold['gripper_drive'],expected)
            # Stop after normal grasp must clear pressure even while already idle.
            gate.stop('CANCEL',q);self.assertAlmostEqual(gate.hold['gripper_drive'],.24);self.assertEqual(gate.gripper_hold,{})

class PositionHoldTests(unittest.TestCase):
    def test_normal_completion_does_not_accumulate_gravity_sag(self):
        profile=RobotProfile.load(str(PROFILE));gate=JetMaxFinalGate(profile)
        q=dict(profile.raw['initial_joint_positions']);q['arm_shoulder']=.98
        gate.hold={n:q[n] for n in profile.names};gate.hold['arm_shoulder']=1.
        gate.active=True;gate.motion_kind='arm';gate.targets={n:q[n] for n in profile.arm_joint_names};gate.targets['arm_shoulder']=1.
        gate.stop('CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED',q)
        self.assertEqual(gate.hold['arm_shoulder'],1.)
        gate.stop('CANCEL',q)
        self.assertEqual(gate.hold['arm_shoulder'],.98)

class RepeatedStopTests(unittest.TestCase):
    def test_repeated_stop_does_not_follow_gravity_deflection(self):
        p=RobotProfile.load(str(PROFILE));gate=JetMaxFinalGate(p);q=dict(p.raw['initial_joint_positions'])
        gate.active=True;gate.stop('CANCEL',q)
        q['arm_elbow']=.1;gate.stop('CANCEL',q)
        self.assertEqual(gate.hold['arm_elbow'],0.)

if __name__=='__main__': unittest.main()
