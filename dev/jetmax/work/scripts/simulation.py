"""Coordinator-owned Isaac execution hook. Imported only after the GUI gate.

Arm and gripper targets use bounded PhysX drives. The base is explicitly an
ideal holonomic root-pose backend: its root displacement is model output, not
traction/odometry evidence. This module never assigns the grasped object's pose.
"""
import json
import hashlib
import math
from pathlib import Path
import sys
import time

WORK=Path(__file__).resolve().parents[1]

class JetMaxSimulation:
    def __init__(self, world, profile, robot_path, output, profile_path=None, arm_only=False, fixture=None, visual_solver=None):
        self.solver_iterations = (visual_solver['position_iterations'],visual_solver['velocity_iterations']) if visual_solver else (32,8)
        self.strategy_run = bool(visual_solver and 'pad_stiffness_n_m' in visual_solver)
        self.jaw_gains = (visual_solver['jaw_kp'],visual_solver['jaw_kd']) if self.strategy_run else (6.,.25)
        self.fixture = fixture
        import numpy as np
        from pxr import UsdPhysics, PhysxSchema
        from isaacsim.core.prims import SingleArticulation
        self.np=np;self.world=world;self.profile=profile;self.robot_path=robot_path;self.output=output
        self.arm_only = arm_only
        self.profile_path=profile_path or WORK/'config/robot_profile.json'
        self.failure=None;self.contacts={};self.sim_time=0.;self.last_physical=-1.
        self.base_velocity=[0.,0.,0.];self.base_angular=[0.,0.,0.]
        self.last_root=None;self.last_root_time=None;self.last_efforts=None
        self.stage=world.stage
        physics = self.world.get_physics_context()
        physics.set_solver_type(visual_solver.get('solver','PGS') if visual_solver else 'PGS')
        if self.strategy_run:
            physics.enable_ccd(True)
            # TGS must apply gravity during the position iterations on this coupled arm.
            # Applying it once per step leaves a nonzero resting articulation velocity.
            scene_api=PhysxSchema.PhysxSceneAPI(physics.get_current_physics_scene_prim())
            scene_api.CreateEnableExternalForcesEveryIterationAttr(True)
        self.last_drive_targets = {}
        self.encoder_sample = None
        self.joint_prims={p.GetName():p for p in self.stage.Traverse() if p.IsA(UsdPhysics.Joint)}
        self.active=list(profile['arm_joint_names'])+list(profile['gripper_joint_names'])
        self.wheels=profile['base']['wheel_order']
        # Apply only explicit structural exclusions from the versioned model.
        links={p.GetName():p for p in self.stage.Traverse() if str(p.GetPath()).startswith(robot_path+'/') and p.HasAPI(UsdPhysics.RigidBodyAPI)}
        self.physics_assumptions=json.loads((WORK/'config/ros_physics_assumptions.json').read_text())
        pairs=list(profile.get('structural_collision_exclusions',[]))+[v['links'] for v in self.physics_assumptions['extra_structural_collision_exclusions']]
        for a,b in pairs:
            if a in links and b in links:
                UsdPhysics.FilteredPairsAPI.Apply(links[a]).CreateFilteredPairsRel().AddTarget(links[b].GetPath())
        # In the explicitly ideal base, wheel-ground traction is not simulated.
        # Keep wheel/obstacle and all arm/gripper/object contacts enabled.
        self.ideal_ground_filters=[]
        ground_path = fixture['support_path'] if fixture else '/World/defaultGroundPlane/GroundPlane/CollisionPlane'
        ground=self.stage.GetPrimAtPath(ground_path)
        if not ground:raise RuntimeError('Missing ideal-base ground collider')
        for name in self.wheels:
            wheel=links[name+'_link']
            UsdPhysics.FilteredPairsAPI.Apply(wheel).CreateFilteredPairsRel().AddTarget(ground.GetPath())
            self.ideal_ground_filters.append([str(wheel.GetPath()),str(ground.GetPath())])
        for prim in self.stage.Traverse():
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                settings=PhysxSchema.PhysxArticulationAPI.Apply(prim)
                settings.CreateSolverPositionIterationCountAttr(self.solver_iterations[0])
                settings.CreateSolverVelocityIterationCountAttr(self.solver_iterations[1])
        self.mimic_settings=[]
        for name,prim in self.joint_prims.items():
            if name in self.active:
                limit=profile['joint_limits'][name]
                drive=UsdPhysics.DriveAPI.Apply(prim,'angular')
                drive.CreateTypeAttr('force');drive.CreateMaxForceAttr(limit['effort'])
                kp,kd=self.jaw_gains if name=='gripper_drive' else (80.,5.)
                drive.CreateStiffnessAttr(kp*math.pi/180);drive.CreateDampingAttr(kd*math.pi/180)
                drive.CreateTargetPositionAttr(math.degrees(profile['initial_joint_positions'][name]))
            elif name in self.wheels:
                drive=UsdPhysics.DriveAPI.Apply(prim,'angular')
                drive.CreateTypeAttr('force');drive.CreateMaxForceAttr(.3)
                drive.CreateStiffnessAttr(0);drive.CreateDampingAttr(.5*math.pi/180)
                drive.CreateTargetVelocityAttr(0)
            elif name in profile.get('mimic_joints',{}):
                # Critically damped coupling plus explicit generalized inertia
                # avoids the near-zero-inertia virtual-frame singularity.
                PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr(.001)
                for schema in prim.GetAppliedSchemas():
                    if schema.startswith('PhysxMimicJointAPI:'):
                        axis=schema.split(':',1)[1]
                        frequency=0. if self.strategy_run and name=='gripper_opposite' else 500.
                        prim.GetAttribute(f'physxMimicJoint:{axis}:naturalFrequency').Set(frequency)
                        prim.GetAttribute(f'physxMimicJoint:{axis}:dampingRatio').Set(1.)
                        self.mimic_settings.append({'joint':name,'axis':axis,'natural_frequency':frequency,'damping_ratio':1.})
                # Mimic constraints, not independent motors, move passive DOFs.
                drive=UsdPhysics.DriveAPI.Get(prim,'angular')
                if drive:
                    drive.CreateMaxForceAttr(0);drive.CreateStiffnessAttr(0);drive.CreateDampingAttr(0)
            if name in profile['initial_joint_positions']:
                state=PhysxSchema.JointStateAPI.Apply(prim,'angular')
                state.CreatePositionAttr(math.degrees(profile['initial_joint_positions'][name]))
                state.CreateVelocityAttr(0)
        self.robot=world.scene.add(SingleArticulation(prim_path=robot_path,name='jetmax'))
        self.object=world.scene.get_object('object')
        if self.object is None:raise RuntimeError('Missing physical object')
        self.stream=(output/'physical_samples.jsonl').open('a',buffering=65536)
        self.last_flush=time.monotonic()

    def start(self):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        from omni.physx import get_physx_simulation_interface
        sys.path[:0]=[str(WORK/'ros2_ws/src/jetmax_sim_bridge'),str(WORK/'python')]
        from jetmax_sim_bridge.sim_bridge import SimBridge
        from jetmax_core.mecanum import MecanumKinematics
        from jetmax_core import geometry_from_spec
        self.rclpy=rclpy;self.String=String;self.Odometry=Odometry;self.TransformStamped=TransformStamped;self.TFMessage=TFMessage
        rclpy.init(args=None,signal_handler_options=SignalHandlerOptions.NO)
        self.node=rclpy.create_node('jetmax_isaac',namespace='/jetmax_sim')
        self.bridge=SimBridge(self.node,self.profile_path,enabled=False,arm_only=self.arm_only)
        self.physical=self.node.create_publisher(String,'/jetmax_sim/physical_state',10)
        self.odom=self.node.create_publisher(Odometry,'/jetmax_sim/odom',10)
        self.tf=self.node.create_publisher(TFMessage,'/tf',10)
        self.contact_subscription=get_physx_simulation_interface().subscribe_contact_report_events(self.on_contacts)
        self.kinematics=MecanumKinematics()
        self.gripper_geometry=geometry_from_spec(self.profile['gripper_geometry'])
        self.stage.GetRootLayer().Export(str(self.output/'runtime_physics.usda'))
        self.world.reset()
        self.names=list(self.robot.dof_names)
        if 'fixed_gripper_installation' in self.profile and 'tool_yaw' in self.names:
            raise RuntimeError('Unexpected live wrist DOF')
        self.link_names=list(self.robot._articulation_view.body_names)
        if 'tool_tcp' not in self.link_names:raise RuntimeError('Live TCP link missing')
        from scene_safety import collision_corners
        self.collision_corners=collision_corners(WORK/'models/jetmax_composite/robot_absolute.urdf')
        expected=set(self.active+self.wheels+list(self.profile['mimic_joints']))
        if not expected.issubset(self.names):raise RuntimeError('Imported DOFs missing: '+str(expected-set(self.names)))
        self.indices=self.np.array([self.names.index(n) for n in self.active])
        self.wheel_indices=self.np.array([self.names.index(n) for n in self.wheels])
        initial=self.np.array([self.profile['initial_joint_positions'].get(n,0.) for n in self.names])
        self.robot.set_joint_positions(initial)
        self.robot.set_joint_velocities(self.np.zeros(len(self.names)))
        self.controller=self.robot.get_articulation_controller()
        gains,damping=self.controller.get_gains();gains=self.np.asarray(gains).copy();damping=self.np.asarray(damping).copy()
        for i,name in enumerate(self.names):
            if name in self.active:gains[i],damping[i]=self.jaw_gains if name=='gripper_drive' else (80.,5.)
            elif name in self.wheels:gains[i],damping[i]=0.,.5
            else:gains[i],damping[i]=0.,0.
        self.controller.set_gains(kps=gains,kds=damping)
        self.controller.set_max_efforts(self.np.array([self.profile['joint_limits'][n]['effort'] for n in self.active]),joint_indices=self.indices)
        self.controller.set_max_efforts(self.np.full(4,.3),joint_indices=self.wheel_indices)
        velocity_limits=[]
        for name in self.names:
            if name in self.active:velocity_limits.append(self.profile['joint_limits'][name]['velocity'])
            elif name in self.wheels:velocity_limits.append(5.)
            else:
                master=self.profile['mimic_joints'][name]['joint']
                velocity_limits.append(self.profile['joint_limits'][master]['velocity'])
        self.robot._articulation_view.set_max_joint_velocities(self.np.array([velocity_limits]))
        actual=self.np.asarray(self.controller.get_max_efforts())
        expected_efforts=self.np.array([self.profile['joint_limits'][n]['effort'] for n in self.active])
        if not self.np.allclose(actual[self.indices],expected_efforts):raise RuntimeError('Drive effort readback mismatch')
        for i in self.wheel_indices:self.controller.switch_dof_control_mode(int(i),'velocity')
        from pxr import UsdPhysics
        roots=[str(p.GetPath()) for p in self.stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
        runtime={'solver_type': self.world.get_physics_context().get_solver_type(),
                 'ccd_scene':self.world.get_physics_context().is_ccd_enabled(),
                 'ros_velocity_source':'joint_position_difference_each_physics_step' if self.strategy_run else 'physx_joint_velocity',
                 'external_forces_every_iteration': self.stage.GetPrimAtPath(self.world.get_physics_context().prim_path).GetAttribute('physxScene:enableExternalForcesEveryIteration').Get(),
                 'isaac_session':self.bridge.session,'dof_names':self.names,'articulation_roots':roots,'effort_readback':dict(zip(self.names,map(float,actual))),
                 'base_backend':'ideal_holonomic_root_pose','grasp_backend':'PhysX joint drives and contact','link_names':self.link_names,
                 'base_workspace':{'x':[-.20,0.],'y':[-.30,.30],'yaw':[-.35,.35]},
                 'gains_kp':gains.tolist(),'gains_kd':damping.tolist(),'motion_gate':'FIXED_MOUNT_DERIVED_FROM_ACCEPTED_SOURCE' if 'fixed_gripper_installation' in self.profile else 'USER_ACCEPTED',
                 'solver_position_iterations':self.solver_iterations[0],
                 'solver_velocity_iterations':self.solver_iterations[1],
                 'loaded_simulation_script_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                 'mimic_constraint_settings':self.mimic_settings,'ideal_base_wheel_ground_filtered_pairs':self.ideal_ground_filters,
                 'joint_velocity_caps':dict(zip(self.names,velocity_limits)),
                 'armature_readback':self.np.asarray(self.robot._articulation_view.get_armatures()).tolist(),
                 'physics_assumptions':self.physics_assumptions}
        (self.output/'engine_readback.json').write_text(json.dumps(runtime,indent=2)+'\n')
        self.bridge.set_enabled(True)
        self.world.add_physics_callback('jetmax_guard',self.before_physics)

    def on_contacts(self,headers,data):
        from pxr import PhysicsSchemaTools
        for header in headers:
            if not header.num_contact_data:continue
            impulses = []
            for index in range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data):
                vector = data[index].impulse
                impulses.append(math.hypot(vector[0], vector[1], vector[2]))
            if max(impulses) <= 1e-8:
                continue
            pair=tuple(sorted((str(PhysicsSchemaTools.intToSdfPath(header.actor0)),str(PhysicsSchemaTools.intToSdfPath(header.actor1)))))
            self.contacts[pair]={'time':self.sim_time,'impulse_ns':sum(impulses)}

    def root_sample(self,sim_time):
        xyz,quat=self.robot.get_world_pose()
        w,x,y,z=map(float,quat);yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        root=[float(xyz[0]),float(xyz[1]),yaw]
        if self.last_root is not None and sim_time>self.last_root_time:
            dt=sim_time-self.last_root_time
            self.base_velocity=[(root[i]-self.last_root[i])/dt for i in range(2)]+[0.]
            dyaw=math.atan2(math.sin(root[2]-self.last_root[2]),math.cos(root[2]-self.last_root[2]))
            self.base_angular=[0.,0.,dyaw/dt]
        self.last_root=root;self.last_root_time=sim_time
        return xyz,root

    def before_physics(self,dt):
        try:self.apply_guarded_step(float(self.world.current_time),float(dt))
        except Exception as exc:
            self.failure=exc
            import traceback
            (self.output/'physics_failure.json').write_text(json.dumps({'time':self.sim_time,'error':repr(exc),'traceback':traceback.format_exc()},indent=2)+'\n')
            if hasattr(self,'bridge'):self.bridge.set_enabled(False)
            self.world.pause()

    def apply_guarded_step(self,sim_time,dt):
        from isaacsim.core.utils.types import ArticulationAction
        self.sim_time=sim_time
        self.bridge.spin_pending()
        q=dict(zip(self.names,map(float,self.robot.get_joint_positions())))
        dq=dict(zip(self.names,map(float,self.robot.get_joint_velocities())))
        if any(not math.isfinite(v) for v in [*q.values(),*dq.values()]):raise RuntimeError('Nonfinite engine joint state')
        if max(map(abs,dq.values()),default=0.)>50.:raise RuntimeError('Unstable engine joint velocity')
        if sim_time>.5:
            errors={n:q[n]-(q[v['joint']]*v['multiplier']+v['offset']) for n,v in self.profile['mimic_joints'].items()}
            if max(map(abs,errors.values()),default=0.)>.03:raise RuntimeError('Mimic relation not maintained: '+str(errors))
        xyz,root=self.root_sample(sim_time)
        # One pre-command physical snapshot; never read stale authored USD poses.
        links=self.np.asarray(self.robot._articulation_view._physics_view.get_link_transforms())[0].copy()
        link_poses=dict(zip(self.link_names,links))
        self.link_poses = link_poses
        object_xyz,object_quaternion=self.object.get_world_pose()
        w,x,y,z=map(float,object_quaternion)
        object_state={'id':self.fixture['object_id'] if self.fixture else 'red_cube','position':list(map(float,object_xyz)),
            'quaternion':[x,y,z,w],'linear':list(map(float,self.object.get_linear_velocity())),
            'angular':list(map(float,self.object.get_angular_velocity()))}
        contacts=[{'body0':a,'body1':b,'impulse_ns':v['impulse_ns']} for (a,b),v in self.contacts.items() if sim_time-v['time']<=.05]
        self.contacts={k:v for k,v in self.contacts.items() if sim_time-v['time']<=.10}
        # The encoder reports velocity from successive articulation positions. TGS
        # also reports an internal solver velocity under static contact; archive both.
        encoder_dq=dq
        if self.strategy_run:
            from grasp_strategy_physics import encoder_velocity
            encoder_dq=encoder_velocity(self.encoder_sample,sim_time,q,dq,dt)
            self.encoder_sample=(sim_time,q)
        target=self.bridge.sample(sim_time,q,encoder_dq,root,self.base_velocity,self.base_angular,contacts,
                                  applied_targets=self.last_drive_targets if self.strategy_run else None)
        if sim_time>self.last_physical and sim_time-self.last_physical>=1./60.:
            self.publish_physical(sim_time,root,contacts,q,dq,encoder_dq,object_state,link_poses['tool_tcp'][:3],link_poses['tool_tcp'][3:7])
            self.last_physical=sim_time
        limits=self.np.array([target['effort_limits'][n] for n in self.active])
        if self.last_efforts is None or not self.np.array_equal(limits,self.last_efforts):
            self.controller.set_max_efforts(limits,joint_indices=self.indices)
            actual=self.np.asarray(self.controller.get_max_efforts())[self.indices]
            if not self.np.allclose(actual,limits):raise RuntimeError('Final effort limit readback mismatch')
            self.last_efforts=limits.copy()
        commanded=target['joint_targets']
        if self.arm_only:
            # The gate can return idle holding targets for every DOF. Only the arm is actuated here.
            commanded = {name: value for name, value in commanded.items() if name in self.profile['arm_joint_names']}
        if commanded:
            if not set(commanded).issubset(self.active):raise RuntimeError('Unexpected actuator target')
            names=list(commanded);indices=self.np.array([self.names.index(n) for n in names])
            self.last_drive_targets.update(commanded)
            self.robot.apply_action(ArticulationAction(joint_positions=self.np.array([commanded[n] for n in names]),joint_indices=indices))
        vx,vy,wz=target['base_twist']
        if self.arm_only or getattr(self,'fixed_base',False):
            if vx or vy or wz:
                raise RuntimeError('Nonzero base command in fixed-base scenario')
            return
        wheel_speeds=self.kinematics.inverse(vx,vy,wz)
        self.robot.apply_action(ArticulationAction(joint_velocities=self.np.asarray(wheel_speeds),joint_indices=self.wheel_indices))
        if vx or vy or wz:
            next_pose=[root[0]+(vx*math.cos(root[2])-vy*math.sin(root[2]))*dt,
                       root[1]+(vx*math.sin(root[2])+vy*math.cos(root[2]))*dt,root[2]+wz*dt]
            from scene_safety import base_motion_rejection
            rejection=base_motion_rejection(root,next_pose,q,dq,object_state,contacts,link_poses,self.collision_corners,park_gripper_min=self.profile['initial_joint_positions']['gripper_drive']-.02,fixture=self.fixture)
            if rejection:
                self.bridge.core.stop(rejection,q)
                self.robot.apply_action(ArticulationAction(joint_velocities=self.np.zeros(4),joint_indices=self.wheel_indices))
            else:
                # Explicit ideal-base model, never a manipulation shortcut.
                self.robot.set_world_pose(position=self.np.array([*next_pose[:2],float(xyz[2])]),
                    orientation=self.np.array([math.cos(next_pose[2]/2),0.,0.,math.sin(next_pose[2]/2)]))

    def publish_physical(self,stamp,root,contacts,q,dq,encoder_dq,object_state,tcp_position,tcp_quaternion):
        from scene_safety import world_velocity_to_body
        grip=self.gripper_geometry.observed_width(q['gripper_drive'])
        state={'schema':'jetmax.physical.v1','isaac_session':self.bridge.session,'source_stamp':stamp,
               'object':object_state,'tcp_world':list(map(float,tcp_position)),
               'tcp_quaternion':list(map(float,tcp_quaternion)),
               'contacts':contacts,'base_pose':root,
               'base_model':'ideal_holonomic','base_feedback_source':'model_root_pose_derivative',
               'gripper_width_m':grip.width_m,'gripper_joint_in_range':grip.in_range,
               'gripper_width_source':'geometry_from_measured_joint_not_independent_gap_sensor',
               'joint_positions':q,'joint_velocities':dq}
        if self.strategy_run:
            state['sample_monotonic']=time.monotonic()
            state['encoder_velocities_rad_s']=encoder_dq
            state['drive_targets_rad'] = dict(self.last_drive_targets)
            if self.last_efforts is not None:
                state['effort_limits_nm'] = dict(zip(self.active,map(float,self.last_efforts)))
        if self.arm_only or self.strategy_run:
            # Independent geometric gap from both PhysX link transforms.
            from static_cameras import measured_pad_spacing
            state['pad_spacing_m'] = measured_pad_spacing(self.link_poses)
        wire=json.dumps(state,separators=(',',':'),allow_nan=False)
        self.physical.publish(self.String(data=wire));self.stream.write(wire+'\n')
        if time.monotonic()-self.last_flush>1.:self.stream.flush();self.last_flush=time.monotonic()
        odom=self.Odometry();odom.header.frame_id='odom';odom.child_frame_id='base_link'
        odom.header.stamp.sec=int(stamp);odom.header.stamp.nanosec=int((stamp-int(stamp))*1e9)
        odom.pose.pose.position.x,odom.pose.pose.position.y=root[:2];odom.pose.pose.position.z=.005
        odom.pose.pose.orientation.w=math.cos(root[2]/2);odom.pose.pose.orientation.z=math.sin(root[2]/2)
        odom.twist.twist.linear.x,odom.twist.twist.linear.y=world_velocity_to_body(*self.base_velocity[:2],root[2]);odom.twist.twist.angular.z=self.base_angular[2]
        self.odom.publish(odom)
        transform=self.TransformStamped();transform.header=odom.header;transform.child_frame_id='base_link'
        transform.transform.translation.x,transform.transform.translation.y=root[:2];transform.transform.translation.z=.005
        transform.transform.rotation=odom.pose.pose.orientation
        self.tf.publish(self.TFMessage(transforms=[transform]))

    def remove_empty_fixture(self):
        # Deliberate removal in the empty-grasp negative control only.
        self.object.set_world_pose(position=self.np.array([-.7,.6,.07]))
        self.object.set_linear_velocity(self.np.zeros(3))
        self.object.set_angular_velocity(self.np.zeros(3))

    def step(self, render=True):
        self.world.step(render=render)
        if self.failure:raise RuntimeError('JetMax physics callback failed') from self.failure
        if not self.world.is_playing():
            self.bridge.spin_pending()
            if hasattr(self.bridge,'q'):self.bridge.core.tick(time.monotonic(),self.sim_time,self.bridge.q,self.bridge.dq)

    def close(self):
        if hasattr(self,'bridge'):self.bridge.close()
        self.world.pause()
        self.contact_subscription=None
        self.stream.flush();self.stream.close()
        if hasattr(self,'node'):self.node.destroy_node();self.rclpy.try_shutdown()
