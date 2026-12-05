import math
from pathlib import Path
import sys
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from scene_safety import base_motion_rejection,world_velocity_to_body,collision_corners

class SceneSafetyTests(unittest.TestCase):
    def setUp(self):
        self.q=dict.fromkeys(('arm_base','arm_shoulder','arm_elbow','tool_yaw'),0.)
        self.q['gripper_drive']=.65;self.dq=dict.fromkeys(self.q,0.)
        self.obj={'position':[.255,-.045,.165],'linear':[0.,0.,0.],'angular':[0.,0.,0.]}
        self.pose={'base_link':np.array([0.,0.,.08,0.,0.,0.,1.])}
        self.corners={'base_link':np.array([[-.08,-.08,-.04],[.08,.08,.04]])}
    def call(self,root=(0.,0.,0.),target=(-.01,.01,0.),contacts=()):
        return base_motion_rejection(root,target,self.q,self.dq,self.obj,contacts,self.pose,self.corners,park_gripper_min=.63)
    def test_free_parked_move(self):self.assertIsNone(self.call())
    def test_extended_arm_is_refused(self):
        self.q['arm_shoulder']=.2;self.assertEqual(self.call(),'BASE_ARM_NOT_PARKED')
    def test_held_object_is_refused(self):
        self.obj['position'][2]=.23;self.assertEqual(self.call(),'BASE_OBJECT_RAISED_OR_MOVING')
    def test_robot_object_contact_is_refused(self):
        self.assertEqual(self.call(contacts=[{'body0':'/World/JetMax/gripper_left_finger','body1':'/World/Task/Object'}]),'BASE_EXTERNAL_CONTACT')
    def test_sweep_hits_table_even_with_valid_root(self):
        self.pose['base_link'][0]=.20;self.assertTrue(self.call().startswith('BASE_SWEPT_COLLISION:'))
    def test_missing_live_link_feedback_is_refused(self):
        self.pose={};self.assertTrue(self.call().startswith('BASE_LINK_FEEDBACK_MISSING:'))
    def test_nonfinite_link_is_refused(self):
        self.pose['base_link'][0]=math.nan;self.assertTrue(self.call().startswith('BASE_LINK_FEEDBACK_INVALID:'))
    def test_spinning_object_is_refused(self):
        self.obj['angular'][2]=20.;self.assertEqual(self.call(),'BASE_OBJECT_RAISED_OR_MOVING')
    def test_invalid_object_shape_is_refused(self):
        self.obj['angular']=[0.];self.assertEqual(self.call(),'BASE_OBJECT_STATE_INVALID')
    def test_outside_rectangle_is_refused(self):
        self.assertEqual(self.call(target=(.01,0.,0.)),'BASE_SCENE_BOUNDS')
    def test_odometry_twist_uses_child_frame(self):
        x,y=world_velocity_to_body(.1*math.cos(.3),.1*math.sin(.3),.3)
        self.assertAlmostEqual(x,.1);self.assertAlmostEqual(y,0.)
    def test_frozen_model_has_bounded_collision_primitives(self):
        values=collision_corners(Path(__file__).resolve().parents[1]/'models/jetmax_composite/robot_absolute.urdf')
        self.assertIn('base_link',values);self.assertIn('gripper_left_finger',values)
        self.assertTrue(all(np.isfinite(c).all() for c in values.values()))

if __name__=='__main__':unittest.main()
