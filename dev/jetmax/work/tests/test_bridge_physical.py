import copy,json,unittest
from pathlib import Path
from jetmax_sim_bridge.physical import PhysicalEvaluator
from jetmax_sim_bridge.core import Rejected
CONFIG=json.loads((Path(__file__).resolve().parents[2]/'evidence/s3/retired-small-gripper-trial.json').read_text())

class ObservationTests(unittest.TestCase):
    def setUp(self):
        self.e=PhysicalEvaluator(CONFIG)
        self.row={'schema':'jetmax.physical.v1','isaac_session':'sim','source_stamp':1.,
            'object':{'id':'red_cube','position':[.255,-.045,.165],'quaternion':[0.,0.,0.,1.],
                      'linear':[0.,0.,0.],'angular':[0.,0.,0.]},'tcp_world':[.255,-.045,.165],
            'base_pose':[0.,0.,0.],'gripper_width_m':.03,'contacts':[]}
        self.e.update(self.row,10.)
    def samples(self,n,contact=False):
        for i in range(n):
            self.row['source_stamp']+=.1
            self.row['contacts']=[{'body0':'/World/Task/Object','body1':'/World/Robot/gripper_'+side+'_finger'} for side in ('left','right')] if contact else []
            self.e.update(copy.deepcopy(self.row),9.+self.row['source_stamp'])
    def test_controller_result_or_cached_target_cannot_prove_lift(self):
        self.e.begin('lift'); self.row['action_status']='succeeded'; self.row['target_object_z']=.3
        self.samples(8,True); self.assertFalse(self.e.passed(self.e.received))
    def test_two_finger_contact_then_measured_lift(self):
        self.e.begin('grasp'); self.samples(3,True); self.assertTrue(self.e.passed(self.e.received))
        self.e.begin('lift'); self.row['object']['position'][2]+=.06; self.row['tcp_world'][2]+=.06
        self.samples(7,True); self.assertTrue(self.e.passed(self.e.received))
    def test_single_finger_is_insufficient(self):
        self.e.begin('grasp')
        for i in range(8):
            self.row['source_stamp']+=.1; self.row['contacts']=[{'object_id':'red_cube','body0':'red_cube','body1':'gripper_left_finger'}]
            self.e.update(copy.deepcopy(self.row),9.+self.row['source_stamp'])
        self.assertFalse(self.e.passed(self.e.received))
    def test_release_requires_open_width_region_and_no_contact(self):
        self.e.begin('release'); self.row['object']['position']=list(CONFIG['place_center']); self.row['gripper_width_m']=.04
        self.samples(7); self.assertTrue(self.e.passed(self.e.received))
        self.row['object']['position'][0]+=.03; self.samples(1); self.assertFalse(self.e.passed(self.e.received))
    def test_frozen_state_and_restart_never_prove_hold(self):
        self.assertFalse(self.e.update(self.row,10.5))
        with self.assertRaisesRegex(Rejected,'STALE'): self.e.require_fresh(10.5)
        self.row['isaac_session']='new'; self.row['source_stamp']=2.
        with self.assertRaisesRegex(Rejected,'RESTART'): self.e.update(self.row,10.6)
    def test_sim_time_reversal_fails(self):
        self.row['source_stamp']=.5
        with self.assertRaisesRegex(Rejected,'REVERSED'): self.e.update(self.row,10.1)

if __name__=='__main__': unittest.main()
