import math
import json
from pathlib import Path

import cv2
import numpy as np
import pytest
from jetmax_core import geometry_from_spec
from jetmax_core.visual_grasp_perception import (GraspRejected, check_width,
    estimate_object_obb_rgbd, compute_wrist_servo_delta, evaluate_rgbd_grasp_gate, contact_intervals)

WORK = Path(__file__).resolve().parents[1]

def overhead():
    rgb=np.zeros((200,240,3),np.uint8)
    depth=np.full(rgb.shape[:2],.255,np.float32)
    # Optical x -> base x, optical y -> -base y, camera above a 62x32x45 mm target.
    k=np.array([[400.,0,120],[0,400.,100],[0,0,1]])
    pose=np.diag([1.,-1.,-1.,1.]);pose[:3,3]=[.25,0,.4]
    for (x,y),(half_x,half_y),z,color in [
            ((0,0),(.031,.016),.190,(240,0,0)),
            ((0,.033),(.021,.002),.219,(0,245,245)),
            ((0,-.033),(.021,.002),.219,(245,0,245))]:
        d=.4-z
        u,v=np.rint([120+x*400/d,100-y*400/d]).astype(int)
        a,b=np.rint(np.array([half_x,half_y])*400/d).astype(int)
        cv2.rectangle(rgb,(u-a,v-b),(u+a,v+b),color,-1)
        depth[v-b:v+b+1,u-a:u+a+1]=d
    return dict(rgb=rgb,depth=depth,K=k,base_from_optical=pose)

def test_pose_and_servo():
    packet=overhead()
    obj=estimate_object_obb_rgbd(packet,'box')
    assert obj['length_m']==pytest.approx(.062,abs=.002)
    assert obj['width_m']==pytest.approx(.032,abs=.002)
    assert compute_wrist_servo_delta(packet,.19,[.25,0,.22])['converged']
    cmd=compute_wrist_servo_delta(packet,.19,[.20,0,.22])
    assert cmd['step_m']==pytest.approx([.025,0])

def test_width():
    obj=dict(shape='box',width_m=.035,length_m=.125,yaw_rad=math.pi/2)
    assert check_width(obj,math.pi/2)==pytest.approx(.035)
    with pytest.raises(GraspRejected,match='WIDER'):
        check_width(obj,0.)

def test_overhang_and_obstacle():
    import sys
    sys.path.insert(0,str(WORK/'scripts'))
    from scene_safety import collision_corners
    cfg=json.loads((WORK/'config/robot_profile.json').read_text())
    corners=collision_corners(WORK/'config/ros_robot.urdf')
    table=dict(shape='box',position=[.33,0,.070],dimensions=[.25,.46,.15])
    def gate(fixtures):
        return evaluate_rgbd_grasp_gate(overhead(),'box',0,[.25,0,.222],.066,
            geometry_from_spec(cfg['gripper_geometry']),cfg['gripper_geometry_metadata'],corners,fixtures)
    row=gate([table])
    assert row['delta_rear_m']<0 and min(row['contact_lengths_m'])>.049
    assert row['swept_clearance_lower_bound_m']>=.004 and row['overlap_m']>=.006
    with pytest.raises(GraspRejected,match='DEPTH_CLEARANCE_FAIL'):
        gate([table,dict(shape='box',position=[.276,.033,.180],dimensions=[.01,.01,.05])])

def test_missing_depth_or_contact():
    packet=overhead();packet['depth'][:]=np.nan
    with pytest.raises(GraspRejected,match='DEPTH_GATE_FAIL'):
        estimate_object_obb_rgbd(packet,'box')
    obj=dict(shape='box',center_xy=[0,0],length_m=.068,width_m=.032,yaw_rad=0.)
    pads=[np.array([[0,.033,.20]]),np.array([[.09,-.033,.20]])]
    assert contact_intervals(obj,pads,0,.052,.028)[1]==0.


def test_calibrated_end_face_requires_depth_and_removes_marker_offset():
    from jetmax_core.visual_grasp_perception import measure_end_faces
    from scipy.spatial.transform import Rotation
    from jetmax_core import GearedJawGeometry
    patches=[{'side':'left','name':'NegativeEnd','center':[-.0301,-.0105,.066],'size':[.0002,.007,.0055],'rgb':[30,60,255]}]
    geometry=GearedJawGeometry()
    tcp=np.array([.25,0.,.22]); angle=geometry.width_to_joint(.05)
    rotation=Rotation.from_euler('x',math.pi)
    finger=Rotation.from_euler('x',-angle)
    def world(local):
        return rotation.apply(finger.apply(local)+[0,.016,.016])+tcp+[0,0,.082]
    rgb=np.zeros((12,12,3),dtype=np.uint8)
    rgb[3:8,4:8]=[30,60,255]
    xyz=np.full((12,12,3),np.nan)
    xyz[3:8,4:8]=world([-.0301,-.0105,.066])
    samples=measure_end_faces({'rgb':rgb},xyz,np.isfinite(xyz).all(2),patches,'left',tcp,0,angle,geometry)
    assert len(samples)==1 and len(samples[0][0])==20
    assert samples[0][1]==pytest.approx(world([0,-.015,.066]))
    assert not measure_end_faces({'rgb':rgb},xyz,np.zeros((12,12),bool),patches,'left',tcp,0,angle,geometry)
