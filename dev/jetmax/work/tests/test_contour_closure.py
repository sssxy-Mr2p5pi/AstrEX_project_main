import math

import numpy as np
import pytest

from jetmax_core.gripper import GearedJawGeometry
from jetmax_core.prelift_vision import _target, classify_metrics
from jetmax_core.progressive_closure import ProgressiveClosure,closure_limits
from jetmax_core.visual_grasp_perception import GraspRejected
from jetmax_core.yolo_contour_geometry import extract_contour_obb, classify_jaw_state_contour, measure_prelift_contour_shift


def test_empty_and_unresolved_gauge():
    assert classify_jaw_state_contour({})['jaw_posture']=='unknown'
    obs=classify_jaw_state_contour(dict(width_m=0.,overlap_ratio=0.))
    assert obs['jaw_posture']=='closed' and obs['object_between_jaws'] is False


def test_shift_and_rectangle_geometry():
    m=np.zeros((80,100),bool)
    m[20:40,20:70]=True
    a=extract_contour_obb(m)
    assert a['long_px']==49 and a['short_px']==19
    delta=measure_prelift_contour_shift(m,np.roll(m,-6,axis=0))
    assert delta['area_ratio']==1 and delta['top_shift_over_height']>0


def test_office_cannot_turn_red_pixels_into_a_cup():
    image=np.full((40,40,3),[200,0,0],dtype='uint8')
    with pytest.raises(GraspRejected,match='PRELIFT_TARGET_NOT_VISIBLE'):
        _target({'rgb':image},{'target_class':'cup','allow_red_fallback':False},lambda rgb,shape:None)


def test_reclamp_needs_stall_and_cannot_repeat():
    g=GearedJawGeometry()
    limits=closure_limits({'width_m':.032},.059,g)
    c=ProgressiveClosure(limits,g,{'enable_relief_reclamp':True,'max_preload_count':2,'preload_m':.004},
                         contact_geometry={'table_m':.145,'top_m':.190,'pad_height_m':.012})
    with pytest.raises(GraspRejected): c.reset_for_reclamp()
    c.stalled=True
    prev=c.preload_width(.050)
    c.stall_kind='aligned_face'
    with pytest.raises(GraspRejected): c.reset_for_reclamp()
    c.stall_kind='corner_jam'
    c.reset_for_reclamp()
    actual=.048
    next_width=c.reclamp_width(actual,prev)
    assert limits['floor_m']<=next_width<prev
    for width in (actual,prev):
        assert g.width_to_joint(width)-g.width_to_joint(next_width)<=math.radians(6)+1e-12
    assert c.preload_count==2
    with pytest.raises(GraspRejected): c.reclamp_width(actual,next_width)
    with pytest.raises(GraspRejected): c.reset_for_reclamp()


def test_simplified_prelift_or_voting_ignores_wrist_rebound():
    m=dict(delta_gap_px=7,R_v=1,R_z=.1,R_s=.5,depth_geometry_valid=True,depth_valid=True,
           between_pads=False,reference={'valid':True})
    assert classify_metrics(m)['accepted']
    assert classify_metrics({**m,'R_v':.1,'R_z':1.})['accepted']
    assert not classify_metrics({**m,'R_v':.1,'R_z':.1})['accepted']

