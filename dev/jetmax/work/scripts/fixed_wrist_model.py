"""Derive the rigid zero-angle installation from the accepted green-gripper sources."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ARM = ['arm_base', 'arm_shoulder', 'arm_elbow']
PARENT = 'tool_yaw'


def fixed_urdf(source):
    tree = ET.parse(source).getroot()
    work = Path(__file__).resolve().parents[1]
    for mesh in tree.iter('mesh'):
        filename = mesh.get('filename', '')
        if filename.startswith(('file://', '/')):
            asset = work / 'models/jetmax_composite/meshes' / Path(filename).name
            mesh.set('filename', asset.absolute().as_uri() if filename.startswith('file://') else str(asset.absolute()))
    joint = tree.find(f"joint[@name='{PARENT}']")
    fixed = joint is None
    if fixed:
        joint = tree.find("joint[@name='tool_mount_fixed']")
    if (joint is None or joint.get('type') != ('fixed' if fixed else 'revolute')
            or joint.find('parent').get('link') != 'arm_wrist_level'
            or joint.find('child').get('link') != 'tool_rotor'
            or joint.find('origin').get('rpy') != '0 0 0'):
        raise ValueError('Unexpected wrist mounting geometry')
    if not fixed:
        joint.attrib.update(name='tool_mount_fixed', type='fixed')
        for name in ('axis', 'limit', 'dynamics'):
            joint.remove(joint.find(name))
    control = tree.find('ros2_control')
    if control is not None and control.find(f"joint[@name='{PARENT}']") is not None:
        if fixed:
            raise ValueError('Fixed wrist has a control interface')
        control.remove(control.find(f"joint[@name='{PARENT}']"))
    ET.indent(tree)
    return ET.tostring(tree, encoding='unicode') + '\n'


def run_strategy(root):
    freeze_file = Path(root)/'matrix-freeze.json'
    return json.loads(freeze_file.read_text()).get('strategy') if freeze_file.is_file() else None


def fixed_profile(source, strategy=None):
    return fixed_profile_data(json.loads(source.read_text()), strategy)


def fixed_profile_data(profile, strategy=None):
    if profile['arm_joint_names'] == ARM + [PARENT]:
        if profile['initial_joint_positions'][PARENT] != 0:
            raise ValueError('Wrist installation must be at zero yaw')
        profile['arm_joint_names'] = list(ARM)
        del profile['joint_limits'][PARENT]
        del profile['initial_joint_positions'][PARENT]
        profile['model_revision'] += '-fixed-wrist'
        profile['fixed_gripper_installation'] = {'yaw_rad': 0., 'source': 'simulated zero-position rigid mount'}
    elif (profile['arm_joint_names'] != ARM or PARENT in profile['joint_limits']
          or PARENT in profile['initial_joint_positions']
          or profile.get('fixed_gripper_installation', {}).get('yaw_rad') != 0):
        raise ValueError('Invalid fixed-wrist profile')
    if strategy:
        profile['fixed_wrist_strategy'] = True
        profile['max_hold_s'] = strategy['max_hold_s']
        for kind in ('velocity','acceleration'):
            scale = strategy['arm_' + kind + '_scale']
            if not 0 < scale <= 1:
                raise ValueError('Invalid simulation motion scale')
            profile[kind + '_scale'] = scale
    return json.dumps(profile, indent=2, ensure_ascii=False) + '\n'


def model_files(work, strategy=None):
    return {
        'robot_absolute.urdf': fixed_urdf(work/'models/jetmax_composite/robot_absolute.urdf'),
        'robot_profile.json': fixed_profile(work/'config/robot_profile.json', strategy),
    }


def configuration_files(work, strategy=None):
    import yaml
    config = work/'config'
    files = model_files(work, strategy)
    files['ros_robot.urdf'] = fixed_urdf(config/'ros_robot.urdf')
    semantic = ET.parse(config/'ros_robot.srdf').getroot()
    group = semantic.find("group[@name='jetmax_arm']")
    yaw = group.find(f"joint[@name='{PARENT}']")
    if yaw is not None:
        group.remove(yaw)
    ET.indent(semantic)
    files['ros_robot.srdf'] = ET.tostring(semantic, encoding='unicode') + '\n'
    controllers = yaml.safe_load((config/'controllers.yaml').read_text())
    joints = controllers['/jetmax_sim/arm_controller']['ros__parameters']['joints']
    if joints == ARM + [PARENT]:
        joints.remove(PARENT)
    if joints != ARM:
        raise ValueError('Unexpected trajectory controller joint set')
    if strategy:
        gripper = controllers['/jetmax_sim/gripper_controller']['ros__parameters']
        gripper['stall_velocity_threshold'] = float(strategy['gripper_stall_velocity_rad_s'])
        gripper['stall_timeout'] = float(strategy['gripper_stall_timeout_s'])
    files['controllers.yaml'] = yaml.safe_dump(controllers, sort_keys=False)
    moveit = yaml.safe_load((config/'ros_moveit.yaml').read_text())
    params = moveit['/jetmax_sim/move_group']['ros__parameters']
    params['robot_description'] = files['ros_robot.urdf']
    params['robot_description_semantic'] = files['ros_robot.srdf']
    params['robot_description_planning']['joint_limits'].pop(PARENT, None)
    files['ros_moveit.yaml'] = yaml.safe_dump(moveit, sort_keys=False)
    return files


def verify(folder, files):
    for name, content in files.items():
        if (folder/name).read_text() != content:
            raise ValueError('Fixed-wrist derivation mismatch: ' + name)


def freeze(work, root):
    folder = root/'fixed_wrist'
    folder.mkdir()
    files = configuration_files(work, run_strategy(root))
    for name, content in files.items():
        (folder/name).write_text(content)
    return folder
