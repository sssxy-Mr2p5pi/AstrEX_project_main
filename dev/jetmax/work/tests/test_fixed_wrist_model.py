import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from jetmax_sim_bridge.bounded import validate_arm_payload
from jetmax_sim_bridge.core import Rejected, RobotProfile

WORK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORK/'scripts'))
from fixed_wrist_model import ARM, configuration_files, freeze, verify
from model_preview import urdf_pose


def test_physical_and_command_interfaces_agree(tmp_path):
    folder = freeze(WORK, tmp_path)
    verify(folder, configuration_files(WORK))
    limits = yaml.safe_load((folder/'ros_moveit.yaml').read_text())['/jetmax_sim/move_group']['ros__parameters']
    assert limits['robot_description'] == (folder/'ros_robot.urdf').read_text()
    assert limits['robot_description_semantic'] == (folder/'ros_robot.srdf').read_text()
    assert set(limits['robot_description_planning']['joint_limits']) == set(ARM+['gripper_drive'])
    controllers = yaml.safe_load((folder/'controllers.yaml').read_text())
    assert controllers['/jetmax_sim/arm_controller']['ros__parameters']['joints'] == ARM
    urdf = ET.fromstring(limits['robot_description'])
    assert [j.get('name') for j in urdf.findall('ros2_control/joint')] == ARM+['gripper_drive']
    assert urdf.find("joint[@name='tool_mount_fixed']").get('type') == 'fixed'
    srdf = ET.fromstring(limits['robot_description_semantic'])
    joints = [j.get('name') for j in srdf.findall("group[@name='jetmax_arm']/joint")]
    assert [j for j in joints if urdf.find(f"joint[@name='{j}']/mimic") is None] == ARM
    profile = RobotProfile.load(folder/'robot_profile.json')
    q = dict.fromkeys(ARM, 0.)
    validate_arm_payload({'joint_targets':q}, profile)
    wrong = dict(q, tool_yaw=0.)
    for payload in ({'joint_targets':wrong}, {'joint_waypoints':[q,wrong]}):
        with pytest.raises(Rejected, match='TARGET_JOINTS'):
            validate_arm_payload(payload, profile)


@pytest.mark.parametrize('base,shoulder,elbow',[(0.,.15,.3),(.41,.23,-.22),(-.64,.5,.28)])
def test_tool_heading_follows_base_for_all_arm_poses(tmp_path, base, shoulder, elbow):
    folder = freeze(WORK, tmp_path)
    positions = dict(zip(ARM, (base,shoulder,elbow)))
    poses, _ = urdf_pose(folder/'robot_absolute.urdf', positions)
    tool = poses['tool_tcp'][:3,:3]
    assert np.allclose(tool[:,0], [math.cos(base),math.sin(base),0], atol=1e-8)
    assert np.allclose(tool[:,2], [0,0,-1], atol=1e-8)
