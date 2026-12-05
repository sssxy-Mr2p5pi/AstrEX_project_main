"""Conservative guards for this frozen ideal-base laboratory scene."""
import math
import xml.etree.ElementTree as ET
import numpy as np

ARM=('arm_base','arm_shoulder','arm_elbow','tool_yaw')


def rotation_xyzw(quaternion):
    x,y,z,w=map(float,quaternion)
    if not all(math.isfinite(v) for v in (x,y,z,w)) or abs(x*x+y*y+z*z+w*w-1)>.01:
        raise ValueError('invalid engine quaternion')
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def collision_corners(urdf):
    result={}
    for link in ET.parse(urdf).getroot().findall('link'):
        corners=[]
        for collision in link.findall('collision'):
            geometry=collision.find('geometry');origin=collision.find('origin')
            xyz=[float(v) for v in origin.get('xyz','0 0 0').split()] if origin is not None else [0.,0.,0.]
            r,p,y=[float(v) for v in origin.get('rpy','0 0 0').split()] if origin is not None else [0.,0.,0.]
            box=geometry.find('box');cylinder=geometry.find('cylinder');sphere=geometry.find('sphere')
            if box is not None:half=np.array([float(v) for v in box.get('size').split()])/2
            elif cylinder is not None:half=np.array([float(cylinder.get('radius'))]*2+[float(cylinder.get('length'))/2])
            elif sphere is not None:half=np.full(3,float(sphere.get('radius')))
            else:raise ValueError('unbounded collision primitive: '+link.get('name'))
            if np.any(half<=0) or not np.all(np.isfinite(half)):raise ValueError('invalid collision extent')
            cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
            rotation=np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                               [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
            local=np.array([(i,j,k) for i in (-half[0],half[0]) for j in (-half[1],half[1]) for k in (-half[2],half[2])])
            corners.extend(local@rotation.T+xyz)
        if corners:result[link.get('name')]=np.array(corners)
    return result


def base_motion_rejection(root,next_root,q,dq,object_state,contacts,link_poses,corners,*,park_gripper_min,fixture=None):
    values=list(root)+list(next_root)+list(q.values())+list(dq.values())
    if not all(math.isfinite(v) for v in values):return 'BASE_NONFINITE_STATE'
    if not(-.20<=next_root[0]<=1e-9 and -.30<=next_root[1]<=.30 and -.35<=next_root[2]<=.35):return 'BASE_SCENE_BOUNDS'
    if any(abs(q.get(n,math.inf))>.06 or abs(dq.get(n,math.inf))>.04 for n in ARM):return 'BASE_ARM_NOT_PARKED'
    if q.get('gripper_drive',-math.inf)<park_gripper_min or abs(dq.get('gripper_drive',math.inf))>.05:return 'BASE_GRIPPER_NOT_OPEN_SETTLED'
    position=np.array(object_state['position']);linear=np.array(object_state['linear']);angular=np.array(object_state['angular'])
    if any(v.shape!=(3,) or not np.all(np.isfinite(v)) for v in (position,linear,angular)):return 'BASE_OBJECT_STATE_INVALID'
    maximum_z = fixture["object_rest_z"]+.015 if fixture else .19
    if position[2]>maximum_z or np.linalg.norm(linear)>.02 or np.linalg.norm(angular)>.10:return 'BASE_OBJECT_RAISED_OR_MOVING'
    for contact in contacts:
        pair=[contact['body0'],contact['body1']]
        robot=[p for p in pair if p.startswith('/World/JetMax/')]
        external=[p for p in pair if not p.startswith('/World/JetMax/')]
        if robot and external and not all('groundPlane' in p or 'GroundPlane' in p for p in external):return 'BASE_EXTERNAL_CONTACT'
    obstacles=[('table',np.array([.205,-.23,0.]),np.array([.455,.23,.15])),
               ('place_region',np.array([.2325,.0425,.15]),np.array([.2975,.1075,.152])),
               ('test_obstacle',np.array([.225,.0025,.15]),np.array([.255,.0275,.20])),
               ('red_cube',position-math.sqrt(3)*.015,position+math.sqrt(3)*.015)]
    if fixture:
        R=rotation_xyzw(object_state['quaternion'])
        cloud=np.array(fixture['object_corners'])@R.T+position
        obstacles=[(fixture['object_id'], cloud.min(axis=0),cloud.max(axis=0))]
        obstacles.extend((o['id'],np.array(o['lo']),np.array(o['hi'])) for o in fixture['desk_obstacles'])
    angle=next_root[2]-root[2];c,s=math.cos(angle),math.sin(angle)
    rz=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    pivot=np.array([root[0],root[1],0.]);new_pivot=np.array([next_root[0],next_root[1],0.])
    for name,local in corners.items():
        if name not in link_poses:return 'BASE_LINK_FEEDBACK_MISSING:'+name
        pose=np.asarray(link_poses[name])
        if pose.shape!=(7,) or not np.all(np.isfinite(pose)):return 'BASE_LINK_FEEDBACK_INVALID:'+name
        current=local@rotation_xyzw(pose[3:]).T+pose[:3]
        future=(current-pivot)@rz.T+new_pivot
        # Cover the arc between samples as well as the endpoint boxes.
        radius=float(np.max(np.linalg.norm((current-pivot)[:,:2],axis=1)))
        margin=.004+radius*abs(angle)
        lo=np.minimum(current.min(axis=0),future.min(axis=0))-margin
        hi=np.maximum(current.max(axis=0),future.max(axis=0))+margin
        if fixture and name in fixture['wheel_links']:
            xmin,ymin,xmax,ymax=fixture['desktop_xy']
            if lo[0]<xmin or lo[1]<ymin or hi[0]>xmax or hi[1]>ymax:
                return 'BASE_WHEEL_AT_DESK_EDGE:'+name
        for obstacle,omin,omax in obstacles:
            if np.all(lo<omax) and np.all(hi>omin):return 'BASE_SWEPT_COLLISION:'+name+':'+obstacle
    return None


def world_velocity_to_body(vx,vy,yaw):
    c,s=math.cos(yaw),math.sin(yaw)
    return c*vx+s*vy,-s*vx+c*vy
