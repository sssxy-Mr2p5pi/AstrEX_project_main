#!/usr/bin/env python3
"""Explicit post-GUI-gate physical trial. Never imported or launched automatically."""
import argparse,hashlib,json,math,time
from pathlib import Path
import rclpy
from std_msgs.msg import String
from jetmax_core import ArmGeometry,ArmLimits,JetMaxKinematics
from jetmax_sim_bridge.client import GatewayClient
from jetmax_sim_bridge.physical import PhysicalEvaluator,relative_pose
from jetmax_sim_bridge.core import RobotProfile,encode
from jetmax_sim_bridge.bounded import geometry_from_profile,trial_gripper_settings,validate_trial_destination
from jetmax_sim_bridge.configuration import validate_gui_acceptance
ROOT=Path(__file__).resolve().parents[4]

class Trial(GatewayClient):
    def __init__(self,profile,config,evidence):
        super().__init__(profile); self.cfg=config; self.observer=PhysicalEvaluator(config)
        self.physical_error=None; self.events=[]; self.base_samples=[]; self.evidence_path=evidence; self.log=evidence.open('w',buffering=1)
        self.create_subscription(String,'/jetmax_sim/physical_state',self.physical,10)
        names=self.profile.arm_joint_names[:3]
        self.ik=JetMaxKinematics(ArmGeometry(**self.profile.raw['arm_geometry']),
            ArmLimits(tuple(self.profile.joint_limits[n].lower for n in names),tuple(self.profile.joint_limits[n].upper for n in names)))
        self.gripper_geometry=geometry_from_profile(self.profile)
        self.attached=None; self.tool_world_yaw=0.

    def physical(self,msg):
        try:
            row=json.loads(msg.data); fresh=self.observer.update(row,time.monotonic())
            if fresh: self.base_samples.append(list(row['base_pose']))
            self.log.write(json.dumps({'kind':'physical_observation','received_monotonic':time.monotonic(),'data':row})+'\n')
        except Exception as exc: self.physical_error=str(exc)

    def observation(self):
        if self.physical_error: raise RuntimeError(self.physical_error)
        return self.observer.require_fresh(time.monotonic())

    def perform(self,op,payload):
        self.wait_ready(15.); self.observation()
        result=self.execute(op,payload,timeout=45.)
        self.events.append({'op':op,'payload':payload,'outcome':result})
        self.log.write(json.dumps(self.events[-1])+'\n')
        if not result.get('result') or result['result']['status']!='succeeded': raise RuntimeError('CONTROL_STAGE_FAILED:'+str(result))

    def world_to_base(self,point):
        x,y,yaw=self.observation()['base_pose']; dx,dy=point[0]-x,point[1]-y
        return [math.cos(yaw)*dx+math.sin(yaw)*dy,-math.sin(yaw)*dx+math.cos(yaw)*dy,point[2]-self.cfg['root_height']]

    @staticmethod
    def rotate_quaternion_z(q,angle):
        x,y,z,w=q; s,c=math.sin(angle/2),math.cos(angle/2)
        return [c*x-s*y,c*y+s*x,c*z+s*w,c*w-s*z]

    def scene(self,support=False):
        row=self.observation(); objects=[]
        for item in self.cfg['static_objects']:
            obj=dict(item); obj['position']=self.world_to_base(item['position'])
            yaw=-row['base_pose'][2]; obj['orientation']=[0.,0.,math.sin(yaw/2),math.cos(yaw/2)]; objects.append(obj)
        target={'id':self.cfg['object_id'],'shape':'box','dimensions':self.cfg['object_size'],
                'position':self.world_to_base(row['object']['position']),
                'orientation':self.rotate_quaternion_z(row['object']['quaternion'],-row['base_pose'][2])}
        if self.attached is not None:
            # MoveIt attachment ADD removes the world object itself. A REMOVE in
            # the same diff is applied afterward and would fail the scene update.
            attached=[self.attached]
        else:
            objects.append(target); attached=[{'id':self.cfg['object_id'],'remove':True}]
        return {'objects':objects,'attached':attached,
            'allow_contacts':[{'object_id':self.cfg['object_id'],'links':self.profile.raw['gripper_touch_links'],'allowed':True}],
            'support_contacts':[{'object_id':self.cfg['object_id'],'support_id':n,'allowed':support} for n in ('table','place_region')]}

    def arm_to(self,world,support=False):
        point=self.world_to_base(world); mount=self.profile.raw['arm_mount']['xyz_m']; point=[a-b for a,b in zip(point,mount)]
        q=self.ik.inverse(point); base_yaw=self.observation()['base_pose'][2]
        targets=dict(zip(self.profile.arm_joint_names[:3],q)); targets['tool_yaw']=self.tool_world_yaw-base_yaw-q[0]
        self.perform('arm',{'joint_targets':targets,'scene':self.scene(support)})

    def grip(self,width):
        self.perform('gripper',{'width_m':width,'max_effort':self.cfg['gripper_effort_nm']})

    def observe_phase(self,phase,timeout=4.):
        self.observer.begin(phase); end=time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.02); self.observation()
            if self.observer.passed(time.monotonic()):
                self.events.append({'phase':phase,'status':'PASS','evidence':'engine_object_contact_observations',
                                    'source_stamp':self.observer.stamp}); return
        raise TimeoutError('PHYSICAL_'+phase.upper()+'_NOT_PROVEN')

    def run_bounded(self):
        self.wait_ready(30.)
        deadline=time.monotonic()+3.
        while self.observer.latest is None and time.monotonic()<deadline:rclpy.spin_once(self,timeout_sec=.02)
        self.perform('arm',{'joint_targets':{n:0. for n in self.profile.arm_joint_names},'scene':self.scene()})
        start=self.observation();target=dict(zip(self.profile.arm_joint_names,[.05,.03,.03,.05]))
        self.perform('arm',{'joint_targets':target,'scene':self.scene()})
        row=self.observation()
        if any(abs(row['joint_positions'][n]-v)>.02 for n,v in target.items()):raise RuntimeError('BOUNDED_ARM_TARGET_NOT_OBSERVED')
        if abs(row['joint_positions']['arm_base']-start['joint_positions']['arm_base'])<.02:raise RuntimeError('BOUNDED_ARM_MOTION_NOT_OBSERVED')
        self.grip(.06)
        if abs(self.observation()['gripper_width_m']-.06)>.005:raise RuntimeError('BOUNDED_GRIPPER_TARGET_NOT_OBSERVED')
        self.grip(.05)
        self.perform('arm',{'joint_targets':{n:0. for n in self.profile.arm_joint_names},'scene':self.scene()})
        before=self.observation()['joint_positions']['tool_yaw'];target={n:0. for n in self.profile.arm_joint_names};target['tool_yaw']=.4
        result=self.execute('arm',{'joint_targets':target,'scene':self.scene()},timeout=30.,
            cancel_when=lambda client:abs(self.observation()['joint_positions']['tool_yaw']-before)>.03)
        self.events.append({'case':'cancel_during_observed_arm_motion','outcome':result})
        if not result.get('result') or result['result']['status']!='canceled' or not result['result']['stop_evidence']['stopped']:
            raise RuntimeError('BOUNDED_CANCEL_STOP_NOT_PROVEN')
        self.perform('arm',{'joint_targets':{n:0. for n in self.profile.arm_joint_names},'scene':self.scene()})
        rejected=self.execute('gripper',{'width_m':.05,'max_effort':.61},timeout=5.)
        self.events.append({'case':'effort_over_limit','outcome':rejected})
        if not rejected.get('ack') or rejected['ack']['status']!='rejected':raise RuntimeError('EFFORT_LIMIT_NOT_REJECTED')
        self.events.append({'case':'bounded_motion_feedback_cancel','status':'PASS','source':'ROS_actions_and_independent_engine_observation'})

    def run_faults(self):
        self.wait_ready(30.)
        while self.observer.latest is None:rclpy.spin_once(self,timeout_sec=.02)
        self.grip(self.cfg['gripper_open_m'])
        home={n:0. for n in self.profile.arm_joint_names}
        self.perform('arm',{'joint_targets':home,'scene':self.scene()})
        original=self.result;command=dict(self.current);self.result=None;self.ack=None
        self.command_publishers['command'].publish(String(data=encode(command)))
        deadline=time.monotonic()+2.
        while self.result is None and time.monotonic()<deadline:rclpy.spin_once(self,timeout_sec=.02)
        if self.result!=original:raise RuntimeError('DUPLICATE_RECEIPT_MISMATCH')
        self.events.append({'case':'duplicate_exact_command','status':'PASS','same_ros_goal_uuid':original['ros_goal_uuid']})
        for name,op,payload,timeout in [('expired','arm',{'joint_targets':home},-.05),
                ('joint_limit','arm',{'joint_targets':{**home,'arm_shoulder':2.}},5.),('missing_move_destination','move',{},5.)]:
            result=self.execute(op,payload,timeout=timeout)
            self.events.append({'case':name,'outcome':result})
            if (result.get('ack') or {}).get('status')!='rejected':raise RuntimeError('INVALID_COMMAND_NOT_REJECTED:'+name)
        missing=dict(self.cfg);missing.pop('place_center')
        try:validate_trial_destination(missing)
        except ValueError as exc:self.events.append({'case':'missing_place_destination','status':'PASS','reason':str(exc),'ros_goals':0})
        else:raise RuntimeError('MISSING_PLACE_NOT_REJECTED')
        try:self.ik.inverse([1.,0.,0.])
        except ValueError as exc:self.events.append({'case':'unreachable_ik','status':'PASS','reason':str(exc),'ros_goals':0})
        else:raise RuntimeError('UNREACHABLE_NOT_REJECTED')
        goal_world=[.255,-.045,.222];point=self.world_to_base(goal_world)
        point=[a-b for a,b in zip(point,self.profile.raw['arm_mount']['xyz_m'])]
        q=self.ik.inverse(point);target=dict(zip(self.profile.arm_joint_names[:3],q));target['tool_yaw']=-q[0]
        scene=self.scene();scene['objects'].append({'id':'blocked_goal_fixture','shape':'box','dimensions':[.08,.08,.08],
            'position':self.world_to_base(goal_world),'orientation':[0.,0.,0.,1.]})
        result=self.execute('arm',{'joint_targets':target,'scene':scene,'plan_only':True},timeout=12.)
        self.events.append({'case':'collision_blocked_goal','outcome':result})
        failed=result.get('result') or {}
        if failed.get('status')!='failed' or failed.get('ros_goal_uuid') is not None:raise RuntimeError('BLOCKED_GOAL_NOT_REJECTED_BEFORE_ACTION')
        scene=self.scene();scene['objects'].append({'id':'blocked_goal_fixture','remove':True})
        self.perform('arm',{'joint_targets':home,'scene':scene,'plan_only':True})
        start=self.observation()['joint_positions']['tool_yaw']
        result=self.execute('arm',{'joint_targets':{**home,'tool_yaw':.3},'scene':self.scene()},timeout=15.,
            lease_until=lambda client:abs(self.observation()['joint_positions']['tool_yaw']-start)<.02)
        self.events.append({'case':'lease_loss_after_observed_motion','outcome':result})
        stopped=result.get('result') or {}
        if stopped.get('status')!='failed' or 'LEASE_EXPIRED' not in stopped.get('reason','') or not stopped.get('stop_evidence',{}).get('stopped'):
            raise RuntimeError('LEASE_LOSS_STOP_NOT_PROVEN')
        self.perform('arm',{'joint_targets':home,'scene':self.scene()})

    def run_feedback_freeze(self):
        self.wait_ready(30.)
        while self.observer.latest is None:rclpy.spin_once(self,timeout_sec=.02)
        home={n:0. for n in self.profile.arm_joint_names}
        self.perform('arm',{'joint_targets':home,'scene':self.scene()})
        start=self.observation()['joint_positions']['tool_yaw'];marker=self.evidence_path.with_suffix('.freeze.json');marked=False
        def mark_motion(client):
            nonlocal marked
            if not marked and abs(self.observation()['joint_positions']['tool_yaw']-start)>.025:
                marker.write_text(json.dumps({'command':self.current,'source_stamp':self.observer.stamp,'created_monotonic':time.monotonic()}))
                marked=True
            return False
        result=self.execute('arm',{'joint_targets':{**home,'tool_yaw':.3},'scene':self.scene()},timeout=20.,cancel_when=mark_motion)
        self.events.append({'case':'feedback_freeze_during_motion','marker':str(marker),'outcome':result})
        r=result.get('result') or {}
        if not marked or r.get('status')!='failed' or not any(v in r.get('reason','') for v in ('STALE','SIM_LONG_FRAME','SIM_CLOCK_FROZEN')) or not r.get('stop_evidence',{}).get('stopped'):
            raise RuntimeError('FEEDBACK_FREEZE_STOP_NOT_PROVEN')
        self.perform('arm',{'joint_targets':home,'scene':self.scene()})

    def run_restart_prepare(self):
        self.wait_ready(30.)
        while self.observer.latest is None:rclpy.spin_once(self,timeout_sec=.02)
        self.perform('arm',{'joint_targets':{n:0. for n in self.profile.arm_joint_names},'scene':self.scene(),'plan_only':True})
        self.events[-1]['command']=dict(self.current)

    def run(self,base=False,cancel=False):
        # Refuse unset or obsolete geometry-dependent widths before any command.
        grip_settings=trial_gripper_settings(self.cfg,self.profile,self.tool_world_yaw)
        self.events.append({'kind':'frozen_gripper_geometry','values':grip_settings})
        self.wait_ready(30.)
        deadline=time.monotonic()+3.
        while self.observer.latest is None and time.monotonic()<deadline: rclpy.spin_once(self,timeout_sec=.02)
        self.observation()
        if base or cancel:
            self.grip(self.cfg['gripper_open_m'])
            self.perform('arm',{'joint_targets':{n:0. for n in self.profile.arm_joint_names},'scene':self.scene()})
        if base:
            initial=list(self.observation()['base_pose']); self.base_samples=[]
            self.perform('move',{'segments':self.cfg['base_segments']})
            samples=self.base_samples; t=self.cfg['tolerances']
            if not samples: raise RuntimeError('BASE_PHYSICAL_SAMPLES_MISSING')
            if (min(p[0] for p in samples)>initial[0]-t['base_axis_excursion_min_m'] or
                max(p[1] for p in samples)<initial[1]+t['base_axis_excursion_min_m'] or
                max(p[2] for p in samples)<initial[2]+t['base_yaw_excursion_min_rad'] or
                math.dist(samples[-1][:2],initial[:2])>t['base_return_position_m'] or
                abs(samples[-1][2]-initial[2])>t['base_return_yaw_rad']):
                raise RuntimeError('BASE_EXCURSION_OR_RETURN_NOT_OBSERVED')
            self.events.append({'phase':'base_physical_motion','status':'PASS','source':'ideal_holonomic_backend_root',
                'initial':initial,'final':samples[-1],'samples':len(samples)})
            # Require a new observation after the stopped move, then recompute IK in the new base frame.
            old=self.observer.stamp
            while self.observer.stamp<=old: rclpy.spin_once(self,timeout_sec=.02); self.observation()
        if cancel:
            result=self.execute('move',{'segments':[{'vx':0.,'vy':.02,'wz':0.,'duration':2.}]},timeout=8.,cancel_after=.4)
            self.events.append({'case':'cancel','outcome':result})
            if not result.get('result') or result['result']['status']!='canceled' or not result['result']['stop_evidence']['stopped']:
                raise RuntimeError('CANCEL_STOP_NOT_PROVEN')
            return
        obj=list(self.observation()['object']['position']); self.grip(self.cfg['gripper_open_m'])
        delta=grip_settings['tcp_alignment_delta_m']
        grasp=[obj[0],obj[1],obj[2]+delta]
        self.arm_to([grasp[0],grasp[1],grasp[2]+self.cfg['lift_m']]); self.arm_to(grasp,True)
        self.grip(self.cfg['gripper_close_m']); self.observe_phase('grasp')
        row=self.observation()
        offset,relative_quaternion=relative_pose(row['object']['position'],row['object']['quaternion'],row['tcp_world'],row['tcp_quaternion'])
        # Attached shape affects MoveIt only; world object remains a free rigid body.
        self.attached={'id':self.cfg['object_id'],'shape':'box','dimensions':self.cfg['object_size'],
            'position':offset,'orientation':relative_quaternion,'frame_id':self.profile.tcp_frame,
            'touch_links':self.profile.raw['gripper_touch_links']}
        self.arm_to([grasp[0],grasp[1],grasp[2]+self.cfg['lift_m']],True); self.observe_phase('lift')
        place=self.cfg['place_center']; self.arm_to([place[0],place[1],self.cfg['place_overhead_tcp_z']])
        self.arm_to([place[0],place[1],place[2]+delta],True); self.grip(self.cfg['gripper_open_m'])
        self.observe_phase('release'); self.attached=None
        self.arm_to([place[0],place[1],place[2]+delta+self.cfg['retreat_height_m']])

def main():
    assert ROOT==Path('/home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac')
    parser=argparse.ArgumentParser(); parser.add_argument('--case',choices=['bounded','grasp_place','base_then_grasp','cancel','faults','feedback_freeze','restart_prepare'],default='grasp_place')
    parser.add_argument('--tool-yaw',type=float,default=0.,help='Supported world yaw only, bounded to +/-0.3 rad')
    args=parser.parse_args()
    if not math.isfinite(args.tool_yaw) or abs(args.tool_yaw)>.3: raise SystemExit('tool yaw outside frozen trial range')
    validate_gui_acceptance(ROOT)
    config=json.loads((ROOT/'dev/jetmax/work/config/ros_trial.json').read_text())
    if config.get('status')!='FROZEN_BEFORE_PHYSICAL_RUN_NOT_RUN':
        raise SystemExit('Trial configuration is blocked pending revised model acceptance and tolerance freeze')
    profile=RobotProfile.load(str(ROOT/'dev/jetmax/work/config/robot_profile.json'))
    if config.get('robot_config_hash')!=profile.profile_hash:
        raise SystemExit('Trial configuration/profile mismatch; re-freeze geometry-dependent trial before motion')
    trial_gripper_settings(config,profile,args.tool_yaw)
    validate_trial_destination(config)
    for required in ('place_overhead_tcp_z','retreat_height_m','lift_m'):
        if not isinstance(config.get(required),(int,float)) or not math.isfinite(config[required]):
            raise SystemExit('Trial waypoint is not re-frozen: '+required)
    source_hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__),ROOT/'dev/jetmax/work/config/ros_trial.json',ROOT/'dev/jetmax/work/config/ros_robot.srdf',ROOT/'dev/jetmax/work/ros2_ws/src/jetmax_sim_bridge/jetmax_sim_bridge/gateway.py',ROOT/'dev/jetmax/work/ros2_ws/src/jetmax_sim_bridge/jetmax_sim_bridge/moveit_adapter.py',ROOT/'dev/jetmax/work/ros2_ws/src/jetmax_sim_bridge/jetmax_sim_bridge/sim_gate.py',ROOT/'dev/jetmax/work/config/controllers.yaml']}
    rclpy.init()
    run=str(time.time_ns()); evidence=ROOT/'dev/jetmax/evidence/s3'; node=None; status='FAIL'; reason=None
    try:
        node=Trial(str(ROOT/'dev/jetmax/work/config/robot_profile.json'),config,evidence/('physical-'+run+'.jsonl'))
        node.tool_world_yaw=args.tool_yaw
        if args.case=='bounded':node.run_bounded()
        elif args.case=='faults':node.run_faults()
        elif args.case=='feedback_freeze':node.run_feedback_freeze()
        elif args.case=='restart_prepare':node.run_restart_prepare()
        else:node.run(base=args.case=='base_then_grasp',cancel=args.case=='cancel')
        status='PASS'
    except Exception as exc: reason=str(exc)
    finally:
        result={'run_id':run,'case':args.case,'status':status,'reason':reason,'tolerances':config['tolerances'],
            'events':node.events if node else [],'source_hashes':source_hashes,'scope':'specified_approximate_simulation_only','user_gate2':'PENDING'}
        (evidence/('physical-'+run+'.json')).write_text(json.dumps(result,indent=2)+'\n')
        if node: node.log.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        print(json.dumps(result,indent=2))
    return 0 if status=='PASS' else 1
if __name__=='__main__': raise SystemExit(main())
