"""Isolated planning/controller/gateway nodes; simulator is coordinator-owned."""
import os
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch_ros.actions import Node
from jetmax_sim_bridge.configuration import validate_generated_config
from jetmax_sim_bridge.sim_backend import check_domain

def generate_launch_description():
    check_domain()
    root=Path(os.environ['JETMAX_ROOT']); validate_generated_config(root)
    config=root/'dev/jetmax/work/config'
    grasp_run = os.environ.get('JETMAX_VISUAL_GRASP_RUN')
    if grasp_run:
        import sys
        work = config.parent
        config = Path(grasp_run).resolve().parent/'fixed_wrist'
        if not config.is_relative_to(work/'artifacts/sim'):
            raise ValueError('Invalid fixed-wrist run directory')
        sys.path.insert(0,str(work/'scripts'))
        from fixed_wrist_model import configuration_files, verify, run_strategy
        verify(config, configuration_files(work, run_strategy(config.parent)))
    description=(config/'ros_robot.urdf').read_text()
    planning=yaml.safe_load((config/'ros_moveit.yaml').read_text())['/jetmax_sim/move_group']['ros__parameters']
    static_run = os.environ.get('JETMAX_STATIC_RUN_DIR')
    mobile_run = os.environ.get('JETMAX_OCCLUSION_RUN_DIR')
    if sum(bool(v) for v in (static_run,mobile_run,grasp_run))>1:
        raise ValueError('Select only one scenario')
    controllers = ['joint_state_broadcaster', 'arm_controller']
    if not (static_run or mobile_run):
        controllers.append('gripper_controller')
    evidence = Path(static_run or mobile_run or grasp_run) / 'gateway' if (static_run or mobile_run or grasp_run) else root / 'dev/jetmax/evidence/s3/runtime'
    return LaunchDescription([
        Node(package='robot_state_publisher',executable='robot_state_publisher',namespace='/jetmax_sim',
             parameters=[{'robot_description':description,'use_sim_time':True}],
             remappings=[('joint_states','/jetmax_sim/joint_states_raw'),('/tf','/jetmax_sim/tf'),('/tf_static','/jetmax_sim/tf_static')],output='screen'),
        Node(package='controller_manager',executable='ros2_control_node',namespace='/jetmax_sim',
             parameters=[str(config/'controllers.yaml')],arguments=['--ros-args','-p','use_sim_time:=true'],
             remappings=[('~/robot_description','/jetmax_sim/robot_description'),('robot_description','/jetmax_sim/robot_description')],output='screen'),
        Node(package='controller_manager',executable='spawner',
             arguments=[*controllers,'--controller-manager',
                        '/jetmax_sim/controller_manager','--controller-manager-timeout','120','--switch-timeout','120'],output='screen'),
        Node(package='moveit_ros_move_group',executable='move_group',namespace='/jetmax_sim',parameters=[planning],
             remappings=[('joint_states','/jetmax_sim/joint_states_raw'),('/tf','/jetmax_sim/tf'),('/tf_static','/jetmax_sim/tf_static')],output='screen'),
        Node(package='jetmax_sim_bridge',executable='jetmax_gateway',namespace='/jetmax_sim',
             parameters=[{'profile':str(config/'robot_profile.json'),'evidence_dir':str(evidence),'arm_only':bool(static_run),
                          'record_planner_response':os.environ.get('JETMAX_RECORD_MOVEIT')=='1','use_sim_time':True}],output='screen')])
