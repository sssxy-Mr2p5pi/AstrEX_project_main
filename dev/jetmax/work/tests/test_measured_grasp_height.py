from types import SimpleNamespace

import pytest

from jetmax_core.visual_grasp_perception import GraspRejected
from jetmax_sim_bridge.visual_grasp_controller import VisualGrasp


def test_fixed_wrist_repositions_height_only_within_visual_overlap():
    calls=[]
    def ik(xyz):
        calls.append(xyz)
        if xyz[2]<.1665:
            raise GraspRejected('UNREACHABLE_IK')
        return {'arm_base':0.}
    trial=SimpleNamespace(ik=ik)
    tcp=[.27,-.064,.21]
    assert VisualGrasp.reachable_grasp_height(trial,tcp,.162,.171)==pytest.approx(.167)
    assert all(p[:2]==tcp[:2] for p in calls)
    with pytest.raises(GraspRejected,match='UNREACHABLE_IK'):
        VisualGrasp.reachable_grasp_height(trial,tcp,.162,.166)
    assert VisualGrasp.reachable_grasp_height(trial,tcp,.168,.174)==pytest.approx(.168)
