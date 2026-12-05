import math,unittest
from jetmax_sim_bridge.physical import relative_pose
from jetmax_sim_bridge.core import Rejected

class RelativePoseTests(unittest.TestCase):
    def test_downward_tcp_changes_both_lateral_and_vertical_sign(self):
        position,q=relative_pose([1.,2.1,2.8],[0.,0.,0.,1.],[1.,2.,3.],[1.,0.,0.,0.])
        for a,b in zip(position,[0.,-.1,.2]):self.assertAlmostEqual(a,b)
        self.assertEqual(q,[-1.,0.,0.,0.])
    def test_yaw_quarter_turn(self):
        s=math.sqrt(.5);position,q=relative_pose([0.,1.,0.],[0.,0.,s,s],[0.,0.,0.],[0.,0.,s,s])
        for a,b in zip(position,[1.,0.,0.]):self.assertAlmostEqual(a,b)
        for a,b in zip(q,[0.,0.,0.,1.]):self.assertAlmostEqual(a,b)
    def test_invalid_feedback_is_rejected(self):
        for q in ([0,0,0,0],[0,0,0,float('nan')],[0,0,0,4]):
            with self.assertRaises(Rejected):relative_pose([0,0,0],[0,0,0,1],[0,0,0],q)
