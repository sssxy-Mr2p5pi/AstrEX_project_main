#!/usr/bin/env python3
"""Generate MoveIt joint-goal and standard topic controller config from S2 profile."""
from pathlib import Path
import hashlib,json,xml.etree.ElementTree as ET
import yaml
from jetmax_core import geometry_from_spec
ROOT=Path(__file__).resolve().parents[4]
assert ROOT==Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac')
W=ROOT/'dev/jetmax/work'; OUT=W/'config'; MODEL=W/'models/jetmax_composite/robot.urdf'

def prepare():
    profile=json.loads((OUT/'robot_profile.json').read_text()); arm=profile['arm_joint_names']; grip=profile['gripper_joint_names']
    geometry=geometry_from_spec(profile['gripper_geometry'])
    drive=profile['joint_limits'][grip[0]]
    if drive['lower']<geometry.min_joint-1e-10 or drive['upper']>geometry.max_joint+1e-10:
        raise ValueError('Gripper operational joint limits exceed the declared geometry')
    from fixed_wrist_model import fixed_urdf
    tree=ET.fromstring(fixed_urdf(MODEL)); robot_name=tree.attrib['name']; limits=profile['joint_limits']
    for mesh in tree.findall('.//mesh'):
        uri=mesh.get('filename')
        if '://' not in uri: mesh.set('filename',(MODEL.parent/uri).resolve().as_uri())
    if tree.find('ros2_control') is not None: raise ValueError('Unexpected existing ros2_control')
    control=ET.SubElement(tree,'ros2_control',name='JetMaxIsaacTopicSystem',type='system')
    hardware=ET.SubElement(control,'hardware')
    ET.SubElement(hardware,'plugin').text='joint_state_topic_hardware_interface/JointStateTopicSystem'
    for name,value in {'joint_commands_topic':'/jetmax_sim/joint_command_raw','joint_states_topic':'/jetmax_sim/joint_states_raw',
                       'trigger_joint_command_threshold':'-1','sum_wrapped_joint_states':'false'}.items():
        ET.SubElement(hardware,'param',name=name).text=value
    for name in arm+grip:
        joint=ET.SubElement(control,'joint',name=name)
        ET.SubElement(joint,'command_interface',name='position')
        for interface in ('position','velocity'): ET.SubElement(joint,'state_interface',name=interface)
    ET.indent(tree); urdf=ET.tostring(tree,encoding='unicode')+'\n'
    (OUT/'ros_robot.urdf').write_text(urdf)
    srdf=ET.Element('robot',name=robot_name)
    group=ET.SubElement(srdf,'group',name=profile['group_name'])
    for name in arm: ET.SubElement(group,'joint',name=name)
    gripper=ET.SubElement(srdf,'group',name='gripper')
    for name in grip: ET.SubElement(gripper,'joint',name=name)
    # MoveIt updates mimic values within a JointModelGroup. Include coupled
    # joints so OMPL samples move the full mechanism, without new active DOFs.
    for joint in tree.findall('joint'):
        mimic=joint.find('mimic')
        if mimic is not None:
            target=group if mimic.get('joint') in arm else gripper if mimic.get('joint') in grip else None
            if target is None: raise ValueError('Unassigned mimic joint: '+joint.get('name'))
            ET.SubElement(target,'joint',name=joint.get('name'))
    ET.SubElement(srdf,'virtual_joint',name='stationary_base',type='fixed',parent_frame='world',child_link='base_link')
    for joint in tree.findall('joint'):
        a=joint.find('parent').get('link'); b=joint.find('child').get('link')
        ET.SubElement(srdf,'disable_collisions',link1=a,link2=b,reason='Adjacent')
        if joint.get('type')!='fixed' and joint.get('name') not in arm+grip:
            ET.SubElement(srdf,'passive_joint',name=joint.get('name'))
    physics_assumptions=json.loads((OUT/'ros_physics_assumptions.json').read_text())
    structural_pairs=list(profile.get('structural_collision_exclusions',[]))+[v['links'] for v in physics_assumptions['extra_structural_collision_exclusions']]
    for pair in structural_pairs:
        ET.SubElement(srdf,'disable_collisions',link1=pair[0],link2=pair[1],reason='StructuralOverlap')
    ET.indent(srdf); semantic=ET.tostring(srdf,encoding='unicode')+'\n'; (OUT/'ros_robot.srdf').write_text(semantic)
    controllers={'/**':{'ros__parameters':{'use_sim_time':True}},'/jetmax_sim/controller_manager':{'ros__parameters':{
        'update_rate':100,'use_sim_time':True,
        'joint_state_broadcaster':{'type':'joint_state_broadcaster/JointStateBroadcaster'},
        'arm_controller':{'type':'joint_trajectory_controller/JointTrajectoryController'},
        'gripper_controller':{'type':'parallel_gripper_action_controller/GripperActionController'}}},
        '/jetmax_sim/arm_controller':{'ros__parameters':{'joints':arm,'command_interfaces':['position'],
            'state_interfaces':['position','velocity'],'allow_partial_joints_goal':False,
            'constraints':{'goal_time':5.,'stopped_velocity_tolerance':.02}}},
        '/jetmax_sim/gripper_controller':{'ros__parameters':{'joint':grip[0],'state_interfaces':['position','velocity'],
            'allow_stalling':True,'stall_timeout':1.,'stall_velocity_threshold':.01,'goal_tolerance':.01,'max_effort':limits[grip[0]]['effort']}}}
    (OUT/'controllers.yaml').write_text(yaml.safe_dump(controllers,sort_keys=False))
    joint_limits={n:{'has_velocity_limits':True,'max_velocity':lim['velocity'],'has_acceleration_limits':True,
                    'max_acceleration':lim['acceleration']} for n,lim in limits.items()}
    planning={'robot_description':urdf,'robot_description_semantic':semantic,
        'robot_description_planning':{'joint_limits':joint_limits},
        'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl',
        'ompl':{'planning_plugins':['ompl_interface/OMPLPlanner'],
            'request_adapters':['default_planning_request_adapters/ResolveConstraintFrames',
                'default_planning_request_adapters/ValidateWorkspaceBounds',
                'default_planning_request_adapters/CheckStartStateBounds',
                'default_planning_request_adapters/CheckStartStateCollision'],
            'response_adapters':['default_planning_response_adapters/AddTimeOptimalParameterization',
                                 'default_planning_response_adapters/ValidateSolution'],
            'planner_configs':{'RRTConnectkConfigDefault':{'type':'geometric::RRTConnect','range':0.0}},
            profile['group_name']:{'planner_configs':['RRTConnectkConfigDefault'],'longest_valid_segment_fraction':.005}},
        'allow_trajectory_execution':False,'use_sim_time':True,'publish_robot_description_semantic':True,
        'planning_scene_monitor_options':{'name':'planning_scene_monitor','robot_description':'robot_description',
            'joint_state_topic':'/jetmax_sim/joint_states_raw','attached_collision_object_topic':'/jetmax_sim/attached_collision_object',
            'publish_planning_scene_topic':'/jetmax_sim/publish_planning_scene',
            'monitored_planning_scene_topic':'/jetmax_sim/monitored_planning_scene','wait_for_initial_state_timeout':10.}}
    (OUT/'ros_moveit.yaml').write_text(yaml.safe_dump({'/jetmax_sim/move_group':{'ros__parameters':planning}},sort_keys=False))
    evidence={'status':'GENERATED_NOT_PHYSICAL_VALIDATION','physics_assumptions_sha256':hashlib.sha256((OUT/'ros_physics_assumptions.json').read_bytes()).hexdigest(),'profile_sha256':hashlib.sha256((OUT/'robot_profile.json').read_bytes()).hexdigest(),
              'source_urdf_sha256':hashlib.sha256(MODEL.read_bytes()).hexdigest(),
              'generated':{n:hashlib.sha256((OUT/n).read_bytes()).hexdigest() for n in ['ros_robot.urdf','ros_robot.srdf','controllers.yaml','ros_moveit.yaml']}}
    (ROOT/'dev/jetmax/evidence/s3/generated_config.json').write_text(json.dumps(evidence,indent=2)+'\n')
    print(json.dumps(evidence))
if __name__=='__main__': prepare()
