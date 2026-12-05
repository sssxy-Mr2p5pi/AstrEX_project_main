from types import SimpleNamespace

import numpy as np
import pytest

from jetmax_core.contour_candidates import select_candidates
from jetmax_core.contour_steps import retry_stale_step
from jetmax_core.visual_grasp_perception import GraspRejected
from jetmax_sim_bridge.visual_grasp_controller import VisualGrasp


def packet():
    return dict(camera='base',rgb=np.zeros((40,48,3),np.uint8),depth=np.full((40,48),.30),
                K=np.array([[80.,0,24],[0,80.,20],[0,0,1]]),base_from_optical=np.eye(4),reference={})


def mask(x):
    m=np.zeros((40,48),bool)
    m[12:26,x:x+8]=True
    return dict(mask=m,label='sim_block',confidence=.5,bbox_xyxy=[x,12,x+8,26])


def test_one_forward_for_many_masks_and_consumers():
    frame=packet()
    calls=[]
    detector=SimpleNamespace(candidates=lambda *args:calls.append(1) or [mask(7),mask(27)],last={})
    node=SimpleNamespace(strategy={},task={'shape':'box'},detector=detector,evidence={},object=None,
                         fixtures=[dict(id='table',position=[.035,0,.23],dimensions=[.1,.2,.1])])
    frame['_target_cache']={}
    first=VisualGrasp.selected_target(node,frame)
    assert first[0]['bbox_xyxy'][0]==27
    assert VisualGrasp.selected_target(node,frame) is first
    assert calls==[1]
    both=select_candidates(frame,[mask(7),mask(27)],dict(position=[0,0,.23],dimensions=[.3,.3,.1]))
    assert both[0] is None and sum(row['eligible'] for row in both[1])==2


@pytest.mark.parametrize('conditions,expected', [(['stale','ok'],2),(['stale','stale','ok'],2),
                                                 (['sent','ok'],1),(['expired','ok'],1)])
def test_no_timestamp_refresh_or_duplicate_publish(conditions,expected):
    reads=[];published=[]
    def compute():
        event=conditions[len(reads)]
        reads.append(event)
        if event=='sent':published.append(event)
        if event!='ok':raise GraspRejected('stale_frame')
        published.append(event)
        return 'fresh_pose'
    def call():
        return retry_stale_step(compute,1,lambda:len(published),lambda:None,lambda *_:None,
                                lambda:1 if reads[-1]=='expired' else 0)
    if conditions==['stale','ok']:
        assert call()=='fresh_pose' and published==['ok']
    else:
        with pytest.raises(GraspRejected):call()
    assert len(reads)==expected


@pytest.mark.parametrize("labels, reason", [
    (["office_cup"], "requested_class_not_confirmed"),
    ([], "requested_class_not_confirmed"),
    (["office_cup", "small_carton"], "detected"),
    (["small_carton", "small_carton"], "ambiguous_detections"),
])
def test_first_simulation_acquisition_checks_requested_class(labels, reason):
    frame = dict(packet(), requested_label="small_carton", _target_cache={})
    candidates = [{**mask(x), "label": label} for x, label in zip([7, 27], labels)]
    detector = SimpleNamespace(last={}, candidates=lambda rgb, label: candidates)
    node = SimpleNamespace(strategy={"target_class": "carton"}, task={"shape": "box"},
                           detector=detector, evidence={}, object=None,
                           fixtures=[dict(id="table", position=[0, 0, .23], dimensions=[.3, .3, .1])])
    selected, diagnostic = VisualGrasp.selected_target(node, frame)
    assert diagnostic["observed_labels"] == sorted(set(labels))
    assert diagnostic["reason"] == reason
    if reason == "detected":
        assert selected["label"] == "small_carton"
    else:
        assert selected is None
