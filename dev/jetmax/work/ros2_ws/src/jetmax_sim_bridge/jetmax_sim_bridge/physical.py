"""Independent observation-only task checks; no control or object mutation."""
import math
from .core import Rejected,finite

class PhysicalEvaluator:
    def __init__(self,config):
        self.config=config; self.t=config['tolerances']; self.latest=None; self.received=-math.inf
        self.session=None; self.stamp=-math.inf; self.baseline=None; self.grasp_offset=None
        self.phase=None; self.since=None; self.phase_start=-math.inf; self.events=[]

    def begin(self,phase):
        if phase not in ('grasp','lift','release'): raise Rejected('PHYSICAL_PHASE')
        self.phase=phase; self.since=None; self.phase_start=self.stamp

    def _finger_contacts(self,row):
        result=set(); aliases=self.config['object_aliases']
        for contact in row.get('contacts',[]):
            bodies=[str(contact.get('body0','')),str(contact.get('body1',''))]
            is_object=contact.get('object_id')==self.config['object_id'] or any(any(alias in b for alias in aliases) for b in bodies)
            if is_object:
                for side in ('left','right'):
                    if any('gripper_'+side+'_finger' in b for b in bodies): result.add(side)
        return result

    def update(self,row,now):
        if row.get('schema')!='jetmax.physical.v1': raise Rejected('PHYSICAL_SCHEMA')
        session=row.get('isaac_session')
        if not isinstance(session,str) or not session: raise Rejected('PHYSICAL_SESSION')
        if self.session is not None and session!=self.session: raise Rejected('PHYSICAL_PROCESS_RESTART')
        stamp=finite(row.get('source_stamp'),'physical_stamp')
        if stamp<self.stamp: raise Rejected('PHYSICAL_SIM_TIME_REVERSED')
        if stamp==self.stamp: return False
        obj=row.get('object',{})
        if obj.get('id')!=self.config['object_id']: raise Rejected('PHYSICAL_OBJECT_ID')
        for label,vec in [('position',obj.get('position')),('linear',obj.get('linear')),('tcp_world',row.get('tcp_world'))]:
            if not isinstance(vec,list) or len(vec)!=3: raise Rejected('PHYSICAL_VECTOR:'+label)
            for value in vec: finite(value,label)
        if now-self.received>self.t['sample_age_s']: self.since=None
        self.latest=row; self.session=session; self.stamp=stamp; self.received=now
        if self.baseline is None: self.baseline=list(obj['position'])
        if self.phase is None or stamp<=self.phase_start: return True
        pos=obj['position']; tcp=row['tcp_world']; contacts=self._finger_contacts(row)
        offset=[a-b for a,b in zip(pos,tcp)]; valid=False
        if self.phase=='grasp':
            valid=contacts=={'left','right'}
            if valid and self.grasp_offset is None: self.grasp_offset=offset
        elif self.phase=='lift':
            valid=(pos[2]-self.baseline[2]>=self.t['lift_min_m'] and contacts=={'left','right'} and
                   self.grasp_offset is not None and math.dist(offset,self.grasp_offset)<=self.t['relative_slip_max_m'])
        else:
            center=self.config['place_center']; region=self.config['place_region_size']; size=self.config['object_size']
            width=row.get('gripper_width_m')
            valid=(all(abs(pos[i]-center[i])<=(region[i]-size[i])/2 for i in (0,1)) and
                   abs(pos[2]-center[2])<=self.t['placement_z_error_m'] and
                   math.hypot(*obj['linear'])<=self.t['placement_speed_m_s'] and not contacts and
                   isinstance(width,(int,float)) and math.isfinite(width) and width>=self.t['release_width_min_m'])
        if valid:
            if self.since is None: self.since=stamp
        else: self.since=None
        return True

    def require_fresh(self,now):
        if self.latest is None or now-self.received>self.t['sample_age_s']: raise Rejected('PHYSICAL_FEEDBACK_STALE')
        return self.latest

    def passed(self,now):
        self.require_fresh(now)
        required=self.t[{'grasp':'contact_hold_s','lift':'lift_hold_s','release':'release_hold_s'}[self.phase]]
        return self.since is not None and self.stamp-self.since>=required


def relative_pose(position,orientation,frame_position,frame_orientation):
    """Express measured world object pose in the measured TCP frame (xyzw)."""
    def vector(values,count):
        if not isinstance(values,(list,tuple)) or len(values)!=count:raise Rejected('RELATIVE_POSE_SHAPE')
        return [finite(x,'relative_pose') for x in values]
    def unit(values):
        q=vector(values,4); n=math.sqrt(sum(x*x for x in q))
        if not .99<=n<=1.01:raise Rejected('RELATIVE_POSE_QUATERNION')
        return [x/n for x in q]
    def product(a,b):
        x,y,z,w=a; X,Y,Z,W=b
        return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]
    point=vector(position,3);origin=vector(frame_position,3);q=unit(frame_orientation);obj=unit(orientation)
    inverse=[-q[0],-q[1],-q[2],q[3]]
    local=product(product(inverse,[a-b for a,b in zip(point,origin)]+[0.]),q)[:3]
    return local,product(inverse,obj)
