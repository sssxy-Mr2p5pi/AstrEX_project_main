#!/usr/bin/env python3
"""Static ROS/model consistency and inverse conversion checks, without ROS nodes."""
from pathlib import Path
from urllib.parse import urlparse,unquote
import hashlib,json,xml.etree.ElementTree as ET
import yaml
from jetmax_sim_bridge.core import RobotProfile
from jetmax_sim_bridge.bounded import geometry_from_profile,gripper_target
from jetmax_sim_bridge.configuration import validate_generated_config
ROOT=Path(__file__).resolve().parents[4]

def verify():
    assert ROOT==Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac')
    work=ROOT/'dev/jetmax/work'; config=work/'config'; profile=RobotProfile.load(str(config/'robot_profile.json'))
    manifest=validate_generated_config(ROOT)
    model=ET.parse(work/'models/jetmax_composite/robot.urdf').getroot()
    urdf=ET.parse(config/'ros_robot.urdf').getroot(); srdf=ET.parse(config/'ros_robot.srdf').getroot()
    active=set(profile.names); joints={j.get('name'):j for j in model.findall('joint')}
    moving={name for name,j in joints.items() if j.get('type')!='fixed'}
    passive=moving-active; recorded_passive={j.get('name') for j in srdf.findall('passive_joint')}
    assert recorded_passive==passive, ('passive joint mismatch',sorted(passive^recorded_passive))
    control_joints={j.get('name') for j in urdf.findall('ros2_control/joint')}
    assert control_joints==active, ('controlled joint mismatch',sorted(control_joints^active))
    mimic={}
    for name,joint in joints.items():
        item=joint.find('mimic')
        if item is None: continue
        mimic[name]={'joint':item.get('joint'),'multiplier':float(item.get('multiplier','1')),'offset':float(item.get('offset','0'))}
        assert name in passive and name not in control_joints
        expected=profile.raw['mimic_joints'][name]
        assert mimic[name]['joint']==expected['joint']
        for field in ('multiplier','offset'): assert abs(mimic[name][field]-expected[field])<=1e-12
    assert set(mimic)==set(profile.raw['mimic_joints'])
    arm=srdf.find("group[@name='"+profile.group_name+"']")
    assert {j.get('name') for j in arm.findall('joint')}==set(profile.arm_joint_names)
    generated_joints={j.get('name'):j for j in urdf.findall('joint')}
    def semantic(element):
        return (element.tag,sorted(element.attrib.items()),(element.text or '').strip(),tuple(semantic(child) for child in element))
    for name,joint in joints.items():
        assert semantic(joint)==semantic(generated_joints[name]), 'source joint changed during ROS generation: '+name
    planning=yaml.safe_load((config/'ros_moveit.yaml').read_text())['/jetmax_sim/move_group']['ros__parameters']
    assert planning['robot_description']==(config/'ros_robot.urdf').read_text()
    assert planning['robot_description_semantic']==(config/'ros_robot.srdf').read_text()
    assert planning['allow_trajectory_execution'] is False
    controllers=yaml.safe_load((config/'controllers.yaml').read_text())
    assert set(controllers['/jetmax_sim/arm_controller']['ros__parameters']['joints'])==set(profile.arm_joint_names)
    assert controllers['/jetmax_sim/gripper_controller']['ros__parameters']['joint']==profile.gripper_joint_names[0]
    mesh_count=0
    for mesh in urdf.findall('.//mesh'):
        uri=urlparse(mesh.get('filename')); assert uri.scheme=='file'
        asset=Path(unquote(uri.path)).resolve(); assert asset.is_relative_to(work/'models') and asset.is_file()
        mesh_count+=1
    geometry=geometry_from_profile(profile); conversion=[]
    for width in sorted(set([geometry.min_width,.03,.05,.1,geometry.max_width])):
        if not geometry.min_width<=width<=geometry.max_width: continue
        q,_=gripper_target({'width_m':width,'max_effort':profile.joint_limits[profile.gripper_joint_names[0]].effort/2},profile)
        back=geometry.joint_to_width(q); assert abs(back-width)<=1e-12
        conversion.append({'width_m':width,'drive_rad':q,'roundtrip_width_m':back,
                           'pad_center_down_m':geometry.pad_center_down(q),
                           'contact_reference_down_m':geometry.contact_reference_down(q) if hasattr(geometry,'contact_reference_down') else None})
    trial=json.loads((config/'ros_trial.json').read_text())
    assert trial['status'].startswith('BLOCKED_')
    assert trial['gripper_open_m'] is None and trial['tolerances']['release_width_min_m'] is None
    assert trial['place_overhead_tcp_z'] is None and trial['lift_m'] is None
    return {'status':'PASS_STATIC_ARTIFACT_CHECKS_ONLY','profile_file_sha256':manifest['profile_sha256'],
        'profile_protocol_hash':profile.profile_hash,'source_urdf_sha256':manifest['source_urdf_sha256'],
        'absolute_urdf_sha256':hashlib.sha256((work/'models/jetmax_composite/robot_absolute.urdf').read_bytes()).hexdigest(),
        'generated_file_hashes':manifest['generated'],'moving_joint_count':len(moving),'controlled_joints':profile.names,
        'passive_joints':sorted(passive),'mimic_joints':mimic,'resolved_mesh_count':mesh_count,
        'geometry_class':type(geometry).__name__,'gripper_conversion':conversion,
        'trial_status':trial['status'],'physical_trials':'NOT_RUN','motion_planning':'NOT_RUN','controller_processes_started':0,
        'gui_gate':'PENDING_SECOND_USER_ACCEPTANCE'}

if __name__=='__main__':
    result=verify(); out=ROOT/'dev/jetmax/evidence/s3/green-large-v2-ros-artifact-checks.json'
    out.write_text(json.dumps(result,indent=2)+'\n'); print(json.dumps(result,indent=2))
