"""ROS-free JetMax boundary checks layered onto the existing protocol."""
import math
from .core import Rejected, finite


def validate_arm_payload(payload,profile):
    if 'target_pose' in payload or payload.get('cartesian',False):
        raise Rejected('JOINT_GOALS_ONLY_USE_JETMAX_IK_NO_ARBITRARY_POSE')
    multi = 'joint_waypoints' in payload
    if 'speed_scale' in payload and (not multi or not 0 < finite(payload['speed_scale'],'speed_scale') <= 1.):
        raise Rejected('WAYPOINT_SPEED_SCALE')
    if multi == ('joint_targets' in payload):
        raise Rejected('TARGET_JOINTS')
    terminal = payload.get('allow_terminal_object_contact', False)
    if type(terminal) is not bool or ('allow_terminal_object_contact' in payload and not multi):
        raise Rejected('TERMINAL_CONTACT_MODE')
    rows = payload['joint_waypoints'] if multi else [payload['joint_targets']]
    if multi:
        if not isinstance(rows,list) or not 2 <= len(rows) <= 64:
            raise Rejected('WAYPOINT_COUNT')
        if any(pair.get('allowed',True) for pair in payload.get('scene',{}).get('allow_contacts',[])):
            raise Rejected('WAYPOINT_CONTACT_SCOPE')
        if terminal and not any(row.get('id')=='red_cube' and not row.get('remove')
                                for row in payload.get('scene',{}).get('objects',[])):
            raise Rejected('TERMINAL_TARGET_REQUIRED')
    previous = None
    for target in rows:
        if not isinstance(target,dict) or set(target)!=set(profile.arm_joint_names):
            raise Rejected('TARGET_JOINTS')
        for name,value in target.items():
            v=finite(value,name); lim=profile.joint_limits[name]
            if not lim.lower<=v<=lim.upper: raise Rejected('TARGET_JOINT_LIMIT:'+name)
            if previous is not None and abs(previous[name]-v)>.25+1e-12:
                raise Rejected('WAYPOINT_STEP_LIMIT')
        previous=target

def validate_base_sequence(payload,profile):
    base=profile.raw.get('base',{})
    if base.get('model',base.get('base_model'))!='ideal_holonomic':
        raise Rejected('IDEAL_HOLONOMIC_PROFILE_REQUIRED')
    if set(payload)!={'segments'}: raise Rejected('FINITE_BASE_SEGMENTS_REQUIRED')
    rows=payload['segments']
    if not isinstance(rows,list) or not 1<=len(rows)<=12: raise Rejected('BASE_SEGMENT_COUNT')
    out=[]; total=0.; distance=0.; rotation=0.
    for row in rows:
        if not isinstance(row,dict) or set(row)!={'vx','vy','wz','duration'}: raise Rejected('BASE_SEGMENT_SHAPE')
        item={k:finite(v,k) for k,v in row.items()}
        if not 0<item['duration']<=3.: raise Rejected('BASE_SEGMENT_DURATION')
        if math.hypot(item['vx'],item['vy'])>min(.10,base.get('max_linear_velocity',.10)):
            raise Rejected('BASE_LINEAR_LIMIT')
        if abs(item['wz'])>min(.4,base.get('max_angular_velocity',.4)):
            raise Rejected('BASE_ANGULAR_LIMIT')
        total+=item['duration']; distance+=math.hypot(item['vx'],item['vy'])*item['duration']
        rotation+=abs(item['wz'])*item['duration']; out.append(item)
    if total>10. or distance>.35+1e-12 or rotation>1.2+1e-12: raise Rejected('BASE_SEQUENCE_BUDGET')
    return out


def geometry_from_profile(profile):
    """Choose the declared geometry; never fall back from an unknown model tag.

    A missing type is accepted only for archived legacy linkage profiles. New
    green 132 mm models explicitly declare gripper_geometry.type=geared_large.
    Both classes expose metre/radian conversion and actual pad-center depth.
    """
    from jetmax_core import geometry_from_spec
    raw=profile.raw if hasattr(profile,'raw') else profile
    spec=raw.get('gripper_geometry')
    if not isinstance(spec,dict) or not spec: raise Rejected('GRIPPER_GEOMETRY_REQUIRED')
    try:
        return geometry_from_spec(spec)
    except (TypeError,ValueError) as exc:
        raise Rejected('GRIPPER_GEOMETRY:'+str(exc)) from exc


def gripper_target(payload,profile):
    if set(payload)!={'width_m','max_effort'}: raise Rejected('GRIPPER_WIDTH_METRES_REQUIRED')
    width=finite(payload['width_m'],'width_m'); effort=finite(payload['max_effort'],'max_effort')
    geometry=geometry_from_profile(profile)
    position=geometry.width_to_joint(width)
    name=profile.gripper_joint_names[0]; lim=profile.joint_limits[name]
    if not lim.lower<=position<=lim.upper: raise Rejected('GRIPPER_ANGLE_LIMIT')
    if not 0<effort<=lim.effort: raise Rejected('GRIPPER_EFFORT_LIMIT')
    return position,effort


def trial_gripper_settings(config,profile,world_yaw=0.):
    """Require explicit re-frozen widths, and expose distinct contact depths.

    The opening and release threshold are task values, not a fixed fraction of
    the gripper's maximum range. The requested width is a nominal reference gap;
    actual pad-center depth comes from its own geometry API.
    """
    geometry=geometry_from_profile(profile); yaw=finite(world_yaw,'world_yaw')
    size=config.get('object_size')
    if not isinstance(size,list) or len(size)!=3 or any(finite(v,'object_size')<=0 for v in size):
        raise Rejected('TRIAL_OBJECT_DIMENSIONS')
    projected=abs(math.sin(yaw))*size[0]+abs(math.cos(yaw))*size[1]
    opened=finite(config.get('gripper_open_m'),'gripper_open_m')
    closed=finite(config.get('gripper_close_m'),'gripper_close_m')
    release=finite(config.get('tolerances',{}).get('release_width_min_m'),'release_width_min_m')
    if not geometry.min_width<=closed<projected<release<=opened<=geometry.max_width:
        raise Rejected('TRIAL_GRIPPER_CLEARANCE_OR_RANGE')
    for width in (opened,closed):
        gripper_target({'width_m':width,'max_effort':config.get('gripper_effort_nm')},profile)
    expected_q=geometry.width_to_joint(projected)
    pad_depth=geometry.pad_center_down(expected_q)
    contact_method=getattr(geometry,'contact_reference_down',None)
    contact_depth=contact_method(expected_q) if callable(contact_method) else None
    tcp_depth=finite(geometry.tcp_down,'tcp_down')
    return {'geometry_type':profile.raw['gripper_geometry'].get('type','parallel_linkage'),
            'open_width_m':opened,'close_width_m':closed,'release_width_min_m':release,
            'expected_contact_width_m':projected,'expected_contact_joint_rad':expected_q,
            'pad_center_down_m':pad_depth,'contact_reference_down_m':contact_depth,
            'nominal_tcp_down_m':tcp_depth,'tcp_alignment_delta_m':pad_depth-tcp_depth,
            'maximum_geometry_width_m':geometry.max_width,
            'width_semantics':'nominal inner-contact-reference gap; not whole angled-pad minimum clearance'}


def validate_trial_destination(config):
    """No approach or close is allowed without a finite, explicit place region."""
    center=config.get('place_center'); region=config.get('place_region_size'); size=config.get('object_size')
    if not isinstance(center,list) or len(center)!=3:raise Rejected('PLACEMENT_DESTINATION_REQUIRED')
    for value in center:finite(value,'place_center')
    if not isinstance(region,list) or len(region)!=2 or not isinstance(size,list) or len(size)!=3:raise Rejected('PLACEMENT_REGION_REQUIRED')
    if any(finite(region[i],'place_region')<=finite(size[i],'object_size') for i in (0,1)):raise Rejected('PLACEMENT_REGION_TOO_SMALL')
