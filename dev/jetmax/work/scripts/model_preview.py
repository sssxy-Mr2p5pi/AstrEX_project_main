"""Author an inspect-only URDF pose without starting PhysX or controllers."""
import math
import xml.etree.ElementTree as ET
import numpy as np


def _origin(element):
    matrix=np.eye(4)
    if element is None:return matrix
    matrix[:3,3]=[float(x) for x in element.get('xyz','0 0 0').split()]
    r,p,y=[float(x) for x in element.get('rpy','0 0 0').split()]
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    matrix[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                  [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
    return matrix


def urdf_pose(urdf,initial):
    robot=ET.parse(urdf).getroot();joints={j.get('name'):j for j in robot.findall('joint')}
    positions={};resolving=set()
    def resolve(name):
        if name in positions:return positions[name]
        if name in resolving:raise ValueError('mimic cycle')
        resolving.add(name);joint=joints[name];mimic=joint.find('mimic')
        value=float(initial.get(name,0.))
        if mimic is not None:
            value=resolve(mimic.get('joint'))*float(mimic.get('multiplier','1'))+float(mimic.get('offset','0'))
            if name in initial and not math.isclose(float(initial[name]),value,abs_tol=1e-8):raise ValueError('inconsistent initial mimic '+name)
        if not math.isfinite(value):raise ValueError('nonfinite preview pose')
        resolving.remove(name);positions[name]=value;return value
    links={e.get('name') for e in robot.findall('link')};children={j.find('child').get('link') for j in joints.values()}
    roots=links-children
    if len(roots)!=1:raise ValueError('preview needs one root')
    transforms={roots.pop():np.eye(4)};pending=list(joints.values())
    while pending:
        before=len(pending)
        for joint in list(pending):
            parent=joint.find('parent').get('link');child=joint.find('child').get('link')
            if parent not in transforms:continue
            motion=np.eye(4);q=resolve(joint.get('name'));kind=joint.get('type')
            if kind in ('revolute','continuous'):
                axis=joint.find('axis');v=np.array([float(x) for x in (axis.get('xyz') if axis is not None else '1 0 0').split()]);v/=np.linalg.norm(v)
                x,y,z=v;cross=np.array([[0.,-z,y],[z,0.,-x],[-y,x,0.]])
                motion[:3,:3]=np.eye(3)*math.cos(q)+(1-math.cos(q))*np.outer(v,v)+math.sin(q)*cross
            elif kind=='prismatic':
                v=np.array([float(x) for x in joint.find('axis').get('xyz').split()]);motion[:3,3]=q*v
            elif kind!='fixed':raise ValueError('unsupported preview joint '+kind)
            transforms[child]=transforms[parent]@_origin(joint.find('origin'))@motion
            pending.remove(joint)
        if len(pending)==before:raise ValueError('disconnected preview tree')
    return transforms,positions


def apply_preview_pose(stage,robot_path,urdf,profile):
    from pxr import Gf,UsdGeom
    transforms,positions=urdf_pose(urdf,profile['initial_joint_positions'])
    for name,matrix in transforms.items():
        prim=stage.GetPrimAtPath(robot_path+'/'+name)
        if not prim:raise RuntimeError('Imported preview link missing: '+name)
        api=UsdGeom.Xformable(prim);api.ClearXformOpOrder()
        existing=prim.GetAttribute('xformOp:transform')
        op=UsdGeom.XformOp(existing) if existing else api.AddTransformOp()
        api.SetXformOpOrder([op])
        op.Set(Gf.Matrix4d(tuple(tuple(float(x) for x in row) for row in matrix.T)))
    return {'scope':'inspect_only_authored_pose_no_physics','joint_positions_rad':positions,
            'tcp_in_base_m':transforms['tool_tcp'][:3,3].tolist(),
            'link_count':len(transforms),'motion_or_feedback_evidence':False}
