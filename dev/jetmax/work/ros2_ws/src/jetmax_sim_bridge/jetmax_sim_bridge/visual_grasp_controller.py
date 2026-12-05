"""Simulated grasp using only RGB-D, wrist RGB, fixed fixtures and joint feedback."""
import argparse
import json
import math
import os
from pathlib import Path
import time
import uuid

import numpy as np
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from jetmax_core import geometry_from_spec
from jetmax_core.base_gripper_vision import GreenBodyGripperEdgeProvider, YoloGripperEdgeProvider, green_gripper_mask
from jetmax_core.contour_candidates import depth_foreground_candidates, select_candidates
from jetmax_core.kinematics import UnreachableError
from jetmax_core.progressive_closure import ProgressiveClosure, closure_limits
from jetmax_core.visual_grasp_perception import (GraspRejected, estimate_object_obb_rgbd,
    projected_width, check_width, fk_wrist_pad_points, compute_wrist_servo_delta, evaluate_rgbd_grasp_gate)
from .client import GatewayClient
from .physical import PhysicalEvaluator, relative_pose
from .static_vision_trial import (FrameTransport, VisionPlanner, inject_fault, validate_stop_evidence,
                                 write_json, audit_gateway)

class VisualGrasp(GatewayClient):
    def __init__(self,work,run,task):
        config_dir = run.parent/'fixed_wrist'
        super().__init__(str(config_dir/'robot_profile.json'))
        import sys
        sys.path.insert(0,str(work/'scripts'))
        from scene_safety import collision_corners
        self.task,self.run_dir=task,run
        self.work=Path(work)
        self.strategy={**task['strategy'],'shape':task['shape']} if 'strategy' in task else None
        self.closure=None; self.close_target_q=None; self.latest_wrist=None
        self.pressure_deadline=None; self.recovering=False
        self.grasp_origin=None; self.final_gate_status={}
        self.score_phase=None
        self.create_subscription(String,'/jetmax_sim/final_status',self.gate_status,10)
        config=json.loads((work/'config/ros_static_vision.json').read_text())
        self.planner=VisionPlanner(self.profile,config,None,None)
        self.observation_deadline=None
        self.rig=FrameTransport(run,self.pump_camera, require_engine_identity=task.get("require_requested_class", False))
        self.geometry=geometry_from_spec(self.profile.raw['gripper_geometry'])
        self.commanded_width_m=float(self.geometry.joint_to_width(self.profile.raw['initial_joint_positions']['gripper_drive']))
        self.patches=[]
        self.corners=collision_corners(config_dir/'ros_robot.urdf')
        self.fixtures=[o for o in config['static_objects_base'] if o['id'] in task['fixed_fixtures']]
        if task.get('fixture_boxes'):
            self.fixtures=task['fixture_boxes']
        self.config=config
        self.mount=np.array(self.profile.raw['arm_mount']['xyz_m'])
        self.names=self.profile.arm_joint_names
        if self.names != ['arm_base', 'arm_shoulder', 'arm_elbow']:
            raise ValueError('Visual grasp requires a three-joint arm')
        self.installation_angle=self.profile.raw['fixed_gripper_installation']['yaw_rad']
        self.scorer=PhysicalEvaluator(json.loads((work/'config/ros_trial.json').read_text()))
        self.q={}
        self.stamp=-1.
        self.received=-math.inf
        self.stable_since=None
        self.create_subscription(JointState,'/jetmax_sim/joint_states_raw',self.joints,1)
        self.create_subscription(String,'/jetmax_sim/physical_state',self.physical,10)
        self.evidence=dict(columns=dict(planning_gate_pass=False,physics_lift_pass=False,infra_healthy=None),arm_joints=self.names, fixed_mount_rad=self.installation_angle, headings=[], frames=[],servo=[],commands=[],physical={})
        self.started=time.monotonic()
        self.object=None
        self.attached=None

    def spin(self,seconds=.02):
        rclpy.spin_once(self,timeout_sec=seconds)

    def joints(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if stamp>self.stamp and len(msg.name)==len(msg.position):
            now=time.monotonic()
            still=(len(msg.velocity)==len(msg.name) and all(abs(v)<=self.profile.stop_velocity for v in msg.velocity))
            if not still or now-self.received>self.profile.state_age:
                self.stable_since=None
            elif self.stable_since is None:
                self.stable_since=now
            self.q=dict(zip(msg.name,msg.position))
            self.stamp,self.received=stamp,time.monotonic()
            if self.closure is not None and self.close_target_q is not None and self.closure.source=='joint':
                self.observe_closure()

    def gate_status(self,msg):
        value=json.loads(msg.data)
        if (value.get('robot_config_hash')!=self.profile.profile_hash or
                value.get('source_stamp',-1)<=self.final_gate_status.get('source_stamp',-1)):
            return
        self.final_gate_status=value
        deadline=value.get('pressure_deadline_monotonic')
        if deadline is not None:
            self.pressure_deadline=float(deadline)
        elif value.get('pressure_since_monotonic') is None:
            self.pressure_deadline=None
        if self.strategy:
            self.evidence['pressure_events']=value.get('pressure_events',[])

    def pressure_guard(self, reserve=0.):
        if not self.recovering and getattr(self, 'external_cancel_path', None) and self.external_cancel_path.exists():
            raise GraspRejected('TRIAL_CANCEL')
        if self.strategy and not self.recovering and self.pressure_deadline is not None:
            if time.monotonic()+reserve>=self.pressure_deadline:
                raise GraspRejected('GRIPPER_HOLD_TIMEOUT')
        cutoff=any(e.get('event')=='watchdog_release' and e.get('monotonic',0)>=self.started
                   for e in self.final_gate_status.get('pressure_events',[]))
        if self.strategy and not self.recovering and (cutoff or self.final_gate_status.get('reason')=='GRIPPER_HOLD_TIMEOUT'):
            raise GraspRejected('GRIPPER_HOLD_TIMEOUT')

    def wait_settle(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            self.pressure_guard()
            self.spin(.01)

    def physical(self,msg):
        if not self.strategy:
            return self.record_physical(msg)
        try:
            self.record_physical(msg)
        except Exception as exc:
            self.evidence.setdefault('physical_errors',[]).append(str(exc))

    def record_physical(self,msg):
        sample = json.loads(msg.data)
        if self.rig.backend in ('gazebo', 'mujoco'):
            if (not self.rig.engine_session or sample.get('engine_session') != self.rig.engine_session
                    or sample.get('isaac_session') != self.rig.engine_session
                    or sample.get('sensor_origin') != 'sim_' + self.rig.backend):
                raise ValueError('Physical sample and camera engine identities differ')
        self.scorer.update(sample,time.monotonic())
        # Observation-only scoring: a failed physics score never controls motion.
        if self.score_phase and self.scorer.passed(time.monotonic()):
            row=self.scorer.latest
            offset=np.array(row['object']['position'])-row['tcp_world']
            self.evidence['physical'][self.score_phase]=dict(
                hold_s=self.scorer.stamp-self.scorer.since,
                lift_m=row['object']['position'][2]-self.scorer.baseline[2],
                relative_slip_m=float(np.linalg.norm(offset-self.scorer.grasp_offset)),
                contacts=sorted(self.scorer._finger_contacts(row)))

    def state(self):
        if time.monotonic()-self.received>self.profile.state_age:
            deadline=time.monotonic()+self.profile.state_age
            prior=self.stamp
            while self.stamp<=prior and time.monotonic()<deadline:
                self.pressure_guard()
                self.spin(.005)
            if self.stamp<=prior or time.monotonic()-self.received>self.profile.state_age:
                raise GraspRejected('STALE_JOINT_FEEDBACK')
        return [self.q[n] for n in self.names]

    def tcp(self):
        return np.array(self.planner.ik.forward(self.state()))+self.mount

    def ik(self,xyz):
        try:
            target=(np.asarray(xyz)-self.mount).tolist()
            if self.strategy:
                margin=float(self.strategy.get('ik_margin_rad',.02))
                if not .02 <= margin <= .1: raise GraspRejected('INVALID_IK_MARGIN')
                candidates=[q for q in self.planner.ik.inverse_all(target) if all(
                    self.profile.joint_limits[n].lower+margin<=v<=self.profile.joint_limits[n].upper-margin
                    for n,v in zip(self.names,q))]
                if not candidates: raise UnreachableError('joint soft margin')
                state=self.state()
                angles=min(candidates,key=lambda q:sum((v-x)**2 for v,x in zip(q,state)))
            else:
                angles=self.planner.ik.inverse(target,seed=self.state())
        except UnreachableError as exc:
            raise GraspRejected('UNREACHABLE_IK',point_m=list(xyz)) from exc
        return dict(zip(self.names,angles,strict=True))

    def heading(self, phase, obj, *, planned_xy=None):
        # Wrist installation is rigid. IK determines the base angle at the planned XY.
        angle = (math.atan2(planned_xy[1]-self.mount[1], planned_xy[0]-self.mount[0])
                 if planned_xy is not None else self.state()[0])
        heading = angle + self.installation_angle
        self.evidence['headings'].append(dict(phase=phase, source='planned_xy' if planned_xy is not None else 'joint_feedback',
            arm_base_rad=angle, pad_axis_rad=heading, projected_width_m=projected_width(obj, heading)))
        return heading

    def pump_camera(self, seconds):
        self.pressure_guard()
        if self.observation_deadline is not None and time.monotonic()>=self.observation_deadline:
            raise GraspRejected('OBSERVATION_STEP_DEADLINE')
        self.spin(seconds)

    def visual_step(self, phase, operation):
        """Retry the complete read/compute/submit step only before publication."""
        from jetmax_core.contour_steps import retry_stale_step
        deadline=time.monotonic()+self.rig.timeout_s
        if self.pressure_deadline is not None:
            deadline=min(deadline,self.pressure_deadline)
        def record(exc,attempt):
            self.evidence.setdefault('stale_frames',[]).append(dict(phase=phase,attempt=attempt,
                monotonic=time.monotonic(),reason=exc.code))
        self.observation_deadline=deadline
        try:
            for attempt in range(4):
                try:
                    return retry_stale_step(operation,deadline,lambda: len(self.evidence['commands']),
                                            self.pressure_guard,record)
                except GraspRejected as exc:
                    if (exc.code=='CONTROL_STAGE_FAILED'
                            and exc.measurement.get('detail')=='ROBOT_NOT_STATIONARY'
                            and attempt<3):
                        self.evidence['stationary_retries']=self.evidence.get('stationary_retries',0)+1
                        self.wait_settle(.45)
                        continue
                    raise
        finally:
            self.observation_deadline=None

    def prepare_packet(self,packet):
        if self.strategy and self.strategy.get('wrist_detector_mode')=='yolo_contour':
            if packet['camera']=='wrist':
                from jetmax_core.prelift_vision import _undistort
                packet,_=_undistort(packet,self.strategy)
            packet['_resolve_target']=self.selected_target
            packet['_target_cache']={}
        return packet

    def capture(self,camera):
        self.pressure_guard()
        self.wait_ready(12,guard=self.pressure_guard)
        packet=self.rig.capture(camera)
        if self.task['fault']=='wrist_occluded' and camera=='wrist':
            packet=inject_fault(packet,'wrist_occluded',self.config,self.run_dir)
        packet=self.prepare_packet(packet)
        self.last_frame=packet
        self.evidence['frames'].append(packet['reference'])
        self.planner.assert_fresh([packet])
        return packet

    def scene(self):
        obj=self.object
        height=obj['top_m']-obj['table_m']
        yaw=obj['yaw_rad']
        target=dict(id='red_cube',shape=obj['shape'],position=[*obj['center_xy'],obj['top_m']-height/2],
            dimensions=[height,obj['width_m']/2] if obj['shape']=='cylinder' else [obj['length_m'],obj['width_m'],height],
            orientation=[0.,0.,math.sin(yaw/2),math.cos(yaw/2)])
        if self.attached:
            pos,quat=relative_pose(target['position'],target['orientation'],*self.attached)
            target.update(position=pos,orientation=quat,frame_id=self.profile.tcp_frame,
                          touch_links=self.profile.raw['gripper_touch_links'])
        return dict(objects=self.fixtures+([] if self.attached else [target]),
            attached=[target] if self.attached else [dict(id='red_cube',remove=True)],
            allow_contacts=[dict(object_id='red_cube',links=self.profile.raw['gripper_touch_links'],allowed=False)],
            support_contacts=[dict(object_id='red_cube',support_id='table',allowed=True)])

    def command(self,phase,op,payload,packet=None):
        self.pressure_guard()
        if packet is None:
            self.wait_ready(12,guard=self.pressure_guard)
        self.state()
        self.pressure_guard()
        if packet is not None:
            self.planner.assert_fresh([packet])
        for attempt in range(4):
            identifier=uuid.uuid4().hex
            row=dict(phase=phase,command_id=identifier,payload=payload,geometry_ready_monotonic=time.monotonic())
            def before_publish():
                self.pressure_guard()
                if packet is not None:
                    self.planner.assert_fresh([packet])
                    reference=packet.get('reference',packet)
                    submitted=time.monotonic()
                    if self.observation_deadline is not None and submitted >= self.observation_deadline:
                        raise GraspRejected('OBSERVATION_STEP_DEADLINE')
                    row.update(frame_id=reference['frame_id'],camera=reference['camera'],
                               frame_sha256=reference['sha256'],submit_monotonic=submitted,
                               frame_age_s=submitted-reference['capture_monotonic'])
                    if row['frame_age_s']>self.planner.config['vision']['max_age_s']:
                        raise GraspRejected('stale_frame')
                self.evidence['commands'].append(row)
            outcome=self.execute(op,payload,command_id=identifier,timeout=50.,
                guard=self.pressure_guard if self.strategy else None,before_publish=before_publish,
                observer=self.poll_closure_capture if phase=='stepped_close' and self.rig.backend=='isaac' and self.closure is not None and self.closure.source=='joint' else None)
            result=outcome.get('result') or {}
            row.update(status=result.get('status'),reason=result.get('reason') or (outcome.get('ack') or {}).get('reason'),
                       goal=result.get('ros_goal_uuid'),plan=result.get('plan'))
            if row['status']!='succeeded':
                if packet is None and row['reason']=='ROBOT_NOT_STATIONARY' and attempt<3:
                    self.evidence['stationary_retries']=self.evidence.get('stationary_retries',0)+1
                    self.wait_settle(.45)
                    continue
                raise GraspRejected('CONTROL_STAGE_FAILED',phase=phase,detail=row['reason'])
            validate_stop_evidence(outcome,identifier,self.config)
            return

    def grip(self,phase,width,packet=None):
        effort=self.task['close_effort_nm'] if phase in ('close','stepped_close','preload','reclamp') else .3
        self.command(phase,'gripper',dict(width_m=width,max_effort=effort),packet)
        self.commanded_width_m=float(width)

    def move(self,phase,xyz,packet):
        self.command(phase,'arm',dict(joint_targets=self.ik(xyz),scene=self.scene()),packet)

    def vertical(self,phase,z,packet=None):
        tcp=self.tcp()
        destination=np.array([*tcp[:2],z])
        if phase=='descend':
            # Store the accepted image-derived approach XY before tracking sag
            # changes measured FK. A put-back returns to this reachable pose.
            self.place_xyz_m=destination.copy()
        elif self.strategy and phase in ('place_return','recovery_lower'):
            destination=np.array(getattr(self,'place_xyz_m',[*self.grasp_origin[:2],z]))
        # Sparse C2 knots avoid resetting acceleration at every 5 mm. The
        # adapter still collision-checks the full curve at <=.02 rad spacing.
        spacing=.030 if self.strategy and phase!='descend' else .005
        count=max(2,math.ceil(abs(z-tcp[2])/spacing))
        points=[self.ik(point) for point in np.linspace(tcp,destination,count+1)[1:]]
        if self.strategy and phase!='descend':
            from .waypoints import interpolate_waypoints
            path=interpolate_waypoints(dict(zip(self.names,self.state())),points,self.profile,
                .3 if phase in ('relief_lift','pre_lift','recovery_lower') else 1.)
            xyz=np.array([self.planner.ik.forward(row[1]) for row in path])+self.mount
            delta=destination-tcp
            progress=np.clip((xyz-tcp)@delta/max(float(delta@delta),1e-20),0.,1.)
            lateral=np.linalg.norm(xyz[:,:2]-(tcp+progress[:,None]*delta)[:,:2],axis=1)
            if np.max(lateral)>.001:
                raise GraspRejected('VERTICAL_PATH_LATERAL_ERROR')
            if np.any(np.diff(xyz[:,2])*math.copysign(1.,z-tcp[2]) < -1e-6):
                raise GraspRejected('VERTICAL_PATH_NONMONOTONIC')
            self.evidence.setdefault('motion_timing',[]).append(dict(phase=phase,
                reference_duration_s=path[-1][0],max_lateral_error_m=float(np.max(lateral)),
                start_xyz_m=tcp.tolist(),destination_xyz_m=destination.tolist()))
        self.command(phase,'arm',dict(joint_waypoints=points,scene=self.scene(),
                     allow_terminal_object_contact=phase=='descend',
                     **({'speed_scale':.3} if self.strategy and phase in ('relief_lift','pre_lift','recovery_lower') else {})),packet)

    def score(self,phase):
        observer=self.scorer
        observer.begin(phase)
        end=time.monotonic()+4.
        while time.monotonic()<end:
            self.spin()
            if observer.passed(time.monotonic()):
                row=observer.latest
                offset=np.array(row['object']['position'])-row['tcp_world']
                self.evidence['physical'][phase]=dict(hold_s=observer.stamp-observer.since,
                    lift_m=row['object']['position'][2]-observer.baseline[2],
                    relative_slip_m=float(np.linalg.norm(offset-observer.grasp_offset)),
                    contacts=sorted(observer._finger_contacts(row)))
                return
        raise GraspRejected('PHYSICAL_'+phase.upper()+'_FAIL')

    def setup_models(self):
        if not self.strategy: return
        from jetmax_core.prelift_models import YoloSubprocessDetector,SiliconFlowQwen
        self.detector=None
        contour = self.strategy.get('wrist_detector_mode')=='yolo_contour'
        general_weights=None
        gripper_weights=None
        if contour:
            import hashlib
            weights=self.work/self.strategy['contour_weights']
            report=json.loads((self.work/self.strategy['retention_report']).read_text())
            if hashlib.sha256(weights.read_bytes()).hexdigest()!=report['candidate_sha256']:
                raise GraspRejected('CONTOUR_WEIGHT_HASH_MISMATCH')
            if report['route_general']=='original':
                general_weights=self.work / report['general_checkpoint']
                if hashlib.sha256(general_weights.read_bytes()).hexdigest()!=report['original_sha256']:
                    raise GraspRejected('GENERAL_WEIGHT_HASH_MISMATCH')
            if report.get('route_gripper')=='dedicated_7cls':
                gripper_weights=self.work / report['gripper_checkpoint']
                if not gripper_weights.is_file() or hashlib.sha256(gripper_weights.read_bytes()).hexdigest()!=report['gripper_sha256']:
                    raise GraspRejected('GRIPPER_WEIGHT_HASH_MISMATCH')
        try:
            self.detector=YoloSubprocessDetector(
                weights if contour else os.environ.get('JETMAX_YOLO_WEIGHTS','/home/sssxy/Projects/AstrEX_project_main/artifacts/sim/20261130-cube-perception/training/fit/weights/best.pt'),
                worker_python=os.environ.get('JETMAX_YOLO_PYTHON','/home/sssxy/miniconda3/envs/isaaclab232_test/bin/python'),
                runtime_path=os.environ.get('JETMAX_YOLO_RUNTIME_PATH','/home/sssxy/Projects/AstrEX_project_main/artifacts/sim/20261130-cube-perception/runtime/python'),
                timeout_s=.5,startup_timeout_s=30.,general_weights=general_weights,
                cpu_threads=self.strategy.get('inference_cpu_threads'),
                input_profile=self.strategy.get('contour_input_profile'),
                gripper_weights=gripper_weights,
                device=os.environ.get('JETMAX_CONTOUR_DEVICE','cpu') if contour else 'cpu')
            self.evidence['models']={'yolo':self.detector.identity}
        except Exception as exc:
            if contour and not self.strategy.get('allow_red_fallback',False):
                raise GraspRejected('CONTOUR_DETECTOR_UNAVAILABLE',detail=str(exc)) from exc
            self.evidence['models']={'yolo':{'state':'unavailable','reason':type(exc).__name__,
                'fallback':'simulation_colour_contour'}}
        if self.strategy.get('qwen_verify_mode','off')=='off':
            self.qwen=None
            self.evidence['models']['qwen']={'mode':'off'}
            return
        self.qwen=SiliconFlowQwen(key_file=os.environ['JETMAX_QWEN_KEY_FILE'])
        self.evidence['models']['qwen']={'model':self.qwen.model,'mode':self.strategy.get('qwen_verify_mode','gray_zone')}

    def selected_target(self,packet):
        import cv2
        cache=packet['_target_cache']
        if 'result' in cache:
            return cache['result']
        if packet['camera']=='wrist' and '_observed_pads' not in packet and self.object is not None:
            try:
                heading_now=self.state()[0]+self.installation_angle
                pads=fk_wrist_pad_points(packet,self.tcp(),heading_now,self.commanded_width_m,
                                         self.geometry,self.profile.raw['gripper_geometry_metadata'])
                if pads is not None:
                    packet['_observed_pads']=pads
            except Exception:
                pass
        label=self.strategy.get('target_class') or self.task['shape']
        start=time.monotonic()
        candidates=self.detector.candidates(packet['rgb'],label) if self.detector else []
        inferred=time.monotonic()
        requested_label = packet.get('requested_label')
        observed_labels = sorted({candidate['label'] for candidate in candidates})
        if requested_label is not None:
            candidates = [candidate for candidate in candidates if candidate['label'] == requested_label]
        table=next((f for f in self.fixtures if f['id']=='table'),None)
        selected,rows=select_candidates(packet,candidates,table,self.object)
        fallback_used=False
        if requested_label is None and packet['camera']=='base' and selected is None and not candidates and table is not None:
            excl=green_gripper_mask(packet['rgb']).copy()
            if self.detector is not None:
                for gc in self.detector.candidates(packet['rgb'],'cup',target_classes=['gripper_left','gripper_right']):
                    if float(gc.get('confidence',0.0))>=0.25:
                        excl|=np.asarray(gc['mask'],dtype=bool)
            excl=cv2.dilate(excl.astype(np.uint8),np.ones((7,7),np.uint8)).astype(bool)
            z_cap=0.22 if self.object is None else max(0.02,float(self.object['top_m'])-float(self.object['table_m']))+0.030
            df_cands=depth_foreground_candidates(packet,table,fixtures=self.fixtures,exclude_mask=excl,z_max_above_m=z_cap)
            if df_cands:
                candidates=df_cands
                selected,rows=select_candidates(packet,candidates,table,self.object)
                fallback_used=True
        eligible=sum(r['eligible'] for r in rows)
        diag=dict(self.detector.last if self.detector else {'reason':'missing_detector'})
        if requested_label is not None:
            diag.update(requested_label=requested_label, observed_labels=observed_labels)
            if not candidates:
                diag['reason']='requested_class_not_confirmed'
        if fallback_used:
            diag['reason']='depth_foreground_fallback'
            diag['depth_fallback']=True
        elif candidates:
            diag['reason']='detected' if eligible==1 else ('ambiguous_detections' if eligible>1 else 'no_spatially_supported_target')
        diag.update(candidates=rows,inference_start_monotonic=start,inference_end_monotonic=inferred,
                    geometry_end_monotonic=time.monotonic())
        self.evidence.setdefault('target_masks',[]).append(dict(frame=packet['reference'],**diag))
        if self.strategy.get('save_instance_masks'):
            folder=self.run_dir/'segmentations'
            folder.mkdir(exist_ok=True)
            stem=packet['reference']['sha256']
            maskfile=folder/(stem+'.npz')
            np.savez_compressed(maskfile,hw=packet['rgb'].shape[:2],
                masks=np.array([np.packbits(item['mask']) for item in candidates],dtype=np.uint8),
                selected=next((i for i,c in enumerate(candidates) if c is selected),-1))
            self.evidence['target_masks'][-1]['mask_file']=str(maskfile.relative_to(self.run_dir))
            self.evidence['target_masks'][-1]['prior_observed_object']=self.object
        if selected is not None:
            selected={**selected,'detector':dict(label=selected['label'],head=diag.get('head'),imgsz=diag.get('imgsz'))}
        cache['result']=selected,diag
        return cache['result']

    def _optional_base_mask(self,packet):
        try:
            return self.target_mask(packet)
        except GraspRejected:
            return None

    def target_mask(self,packet):
        if '_resolve_target' not in packet:
            return None
        from jetmax_core.prelift_vision import _target
        try:
            mask,_=_target(packet,self.strategy,self.detector)
        except GraspRejected as exc:
            if packet['camera']=='wrist' and exc.code=='PRELIFT_TARGET_NOT_VISIBLE':
                raise GraspRejected('WRIST_TARGET_OBSERVATION_INSUFFICIENT', **exc.measurement) from exc
            raise
        return mask

    def base_observation(self,phase):
        packet=self.capture('base')
        if phase == 'coarse' and self.task.get('require_requested_class'):
            # Confirm identity on acquisition. Close-range contour tracking uses the original policy.
            packet['requested_label'] = {'cup': 'office_cup', 'bottle': 'office_bottle',
                                         'carton': 'small_carton'}[self.strategy['target_class']]
            selected, diagnostic = self.selected_target(packet)
            if selected is None:
                if diagnostic['reason'] == 'ambiguous_detections':
                    raise GraspRejected('PRELIFT_TARGET_NOT_VISIBLE', diagnostic=diagnostic)
                raise GraspRejected('REQUESTED_CLASS_NOT_CONFIRMED', diagnostic=diagnostic)
        obj=estimate_object_obb_rgbd(packet,self.task['shape'],self.task.get('table_m',.145),
                                    target_mask=self.target_mask(packet))
        self.object=obj
        return packet,obj,self.heading(phase,obj,planned_xy=obj['center_xy'])

    def open_on_observation(self):
        packet,obj,heading=self.base_observation('coarse')
        self.evidence['coarse']=obj
        self.evidence['coarse_frame']=packet['reference']
        width=check_width(obj,heading)
        need=max(width,float(obj.get('rim_width_m',width)))
        if self.strategy:
            self.precheck(obj,heading)
        self.ik([*obj['center_xy'],obj['top_m']+self.task['hover_above_top_m']])
        opened=min(.110,max(.05,need+.024))
        if 'test_obstacle' in self.task['fixed_fixtures']:
            opened=min(opened,need+.0175)
        self.grip('open',opened,packet)
        self.evidence['requested_open_m']=opened
        return opened

    def hover_on_observation(self,opened,allow_adjust):
        packet,obj,heading=self.base_observation('open' if allow_adjust else 'open_adjust')
        measured=self.commanded_width_m
        required=max(check_width(obj,heading),float(obj.get('rim_width_m',0.)))
        if allow_adjust and measured<required+.016 and opened<.110:
            self.grip('open_adjust',min(.110,opened+required+.016-measured+.004),packet)
            return None
        check_width(obj,heading,measured)
        hover=obj['top_m']+self.task['hover_above_top_m']
        self.move('hover',[*obj['center_xy'],hover],packet)
        return hover

    def wrist_on_observation(self,hover,last):
        wrist=self.capture('wrist')
        obj=self.object
        tcp=self.tcp()
        mask=self.target_mask(wrist)
        servo=compute_wrist_servo_delta(wrist,obj['top_m'],tcp,obj,target_mask=mask,tolerance_m=.010)
        self.planner.assert_fresh([wrist])
        self.evidence['servo'].append(servo)
        if servo['converged']:
            return True
        if last:
            raise GraspRejected('SERVO_NOT_CONVERGED')
        xy=tcp[:2]+servo['step_m']
        check_width(obj,self.heading('servo',obj,planned_xy=xy),self.commanded_width_m)
        self.move('servo',[*xy,hover],wrist)
        return False

    def descend_on_observation(self):
        packet=self.capture('base')
        actual=self.commanded_width_m
        tcp=self.tcp()
        select=(lambda nominal,upper:self.reachable_grasp_height(tcp,nominal,upper)) if self.strategy else None
        gate=evaluate_rgbd_grasp_gate(packet,self.task['shape'],self.heading('final_gate',self.object),
            tcp,actual,self.geometry,self.profile.raw['gripper_geometry_metadata'],self.corners,self.fixtures,
            self.patches,choose_height=select,target_mask=self.target_mask(packet),table=self.task.get('table_m',.145))
        self.evidence['gate']=gate
        self.object=gate['object']
        self.vertical('descend',gate['grasp_z_m'],packet)
        return gate

    def execute_trial(self):
        self.setup_models()
        self.wait_ready(90)
        # Wait for camera warm-up and the actual gripper controller before accepting input.
        end=time.monotonic()+40
        from control_msgs.action import ParallelGripperCommand
        from rclpy.action import ActionClient
        server=ActionClient(self,ParallelGripperCommand,self.profile.gripper_action)
        while not server.server_is_ready() or not (self.run_dir/'vision/preview-base.npz').exists():
            if time.monotonic()>end:
                raise RuntimeError('Render or gripper controller did not become ready')
            self.spin()
        stable_deadline=time.monotonic()+20.
        while self.stable_since is None or time.monotonic()-self.stable_since<2.:
            if time.monotonic()>stable_deadline:
                raise GraspRejected('STARTUP_STOP_NOT_PROVEN')
            self.spin()
        opened=None
        for attempt in range(4):
            try:
                opened=self.visual_step('open',self.open_on_observation)
                break
            except GraspRejected as exc:
                if exc.code=='CONTROL_STAGE_FAILED' and exc.measurement.get('detail')=='ROBOT_NOT_STATIONARY' and attempt<3:
                    self.evidence['stationary_retries']=self.evidence.get('stationary_retries',0)+1
                    self.wait_settle(.45)
                    continue
                raise
        hover=self.visual_step('hover',lambda:self.hover_on_observation(opened,True))
        if hover is None:
            hover=self.visual_step('hover_after_adjust',lambda:self.hover_on_observation(opened,False))
        for i in range(self.task['max_servo_observations']):
            try:
                if self.visual_step('wrist_servo',lambda:self.wrist_on_observation(hover,i+1==self.task['max_servo_observations'])):
                    break
            except GraspRejected as exc:
                if exc.code in ('WRIST_OCCLUDED','WRIST_TARGET_OBSERVATION_INSUFFICIENT','PRELIFT_TARGET_NOT_VISIBLE','SERVO_NOT_CONVERGED'):
                    self.evidence.setdefault('servo_fallback',[]).append(dict(step=i,code=exc.code,detail=exc.measurement))
                    break
                raise
        gate=self.visual_step('descend',self.descend_on_observation)
        if self.strategy:
            self.execute_progressive(gate)
            return
        self.grip('close',gate['close_width_m'])
        self.score('grasp')
        # The MoveIt attached volume comes from perception and encoder FK only.
        heading=self.heading('lift',self.object)
        self.attached=(self.tcp().tolist(),[math.cos(heading/2),math.sin(heading/2),0.,0.])
        self.vertical('lift',self.tcp()[2]+.055)
        self.score('lift')

    def reachable_grasp_height(self,tcp,nominal,upper):
        # The entire pad-overlap interval comes from this RGB-D observation.
        # Try the lowest admissible height first, retaining the fixed wrist and XY.
        for offset in range(math.ceil(max(0.,upper-nominal)*1000)+1):
            z=min(upper,nominal+offset*.001)
            try:
                self.ik([*tcp[:2],z])
            except GraspRejected as exc:
                if exc.code!='UNREACHABLE_IK':
                    raise
            else:
                return z
        raise GraspRejected('UNREACHABLE_IK',requested_z_m=nominal,max_z_with_overlap_m=upper)

    def precheck(self,obj,heading):
        from jetmax_core.progressive_closure import fixed_wrist_precheck
        self.evidence['precheck']=fixed_wrist_precheck(obj,heading,self.geometry,self.strategy)

    def observe_closure(self):
        return self.closure.observe(self.stamp,
            self.q['gripper_drive'] if self.closure.source=='joint' else None,self.close_target_q,
            self.latest_wrist or {},tcp_z_m=float(self.tcp()[2]),now=time.monotonic())

    def closure_wrist(self):
        return self.visual_step('closure_observation',lambda:self.consume_closure_packet(self.capture('wrist')))

    def consume_closure_packet(self,packet):
        from jetmax_core.prelift_vision import observe_wrist,evidence_summary
        observed=evidence_summary(observe_wrist(packet,config=self.strategy,
            detector=self.detector if self.strategy.get('wrist_detector_mode')=='yolo_contour' else None))
        self.planner.assert_fresh([packet])
        self.latest_wrist={**observed,'frame':packet['reference'],'target_q':self.close_target_q}
        if self.closure is not None and self.close_target_q is not None:
            self.observe_closure()
        return observed

    def poll_closure_capture(self):
        """Overlap fresh visual proof with the unchanged measured-stop window."""
        if self.closure is None or self.closure.source!='joint':
            return
        if self.closure_requests is None:
            status=self.final_gate_status
            if (not self.current or status.get('command_id')!=self.current['command_id']
                    or status.get('execution_session')!=self.status.get('execution_session')
                    or status.get('active') is not False
                    or status.get('reason')!='CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED'):
                return
            self.closure_requests=self.rig.request_burst('wrist',2)
        # Read only completed immutable packets; never block leases or stop proof
        # waiting for a frame. An unfinished burst falls back to normal capture.
        started=time.monotonic()
        while self.closure_requests and self.rig.response_ready(self.closure_requests[0]):
            request=self.closure_requests.pop(0)
            packet=self.rig._receive(*request)
            try:
                self.planner.assert_fresh([packet])
                self.consume_closure_packet(self.prepare_packet(packet))
            except Exception as exc:
                if getattr(exc,'code',None)!='stale_frame':
                    raise
                self.evidence.setdefault('closure_overlap_skipped',[]).append(packet['reference'])
                self.closure_requests=[];self.closure_observations=[]
                return  # The original post-command fresh-capture path remains.
            self.evidence['frames'].append(packet['reference'])
            self.closure_observations.append(dict(self.latest_wrist))
            if time.monotonic()-started>=.05:
                break  # Yield to lease renewal/guard checks before another frame.

    def closure_window(self,start):
        deadline=time.monotonic()+2.
        next_image=time.monotonic()+.25
        while self.stamp-start<.45:
            self.pressure_guard()
            if time.monotonic()>=deadline:
                raise GraspRejected('CLOSURE_OBSERVATION_TIMEOUT')
            self.spin(.01)
            if time.monotonic()>=next_image:
                self.closure_wrist()
                next_image=time.monotonic()+.25

    def sample_prelift(self,label):
        from jetmax_core.prelift_vision import summarize_frames,evidence_summary,observe_base
        count=int(self.strategy.get('min_frames',2))
        base,measured_base=[],[]
        # Simplified pre-lift uses base RGB-D only (no wrist capture required).
        for _ in range(count):
            self.pressure_guard()
            b=self.capture('base')
            measured_base.append(observe_base(b,self.strategy,self.detector))
            self.planner.assert_fresh([b])
            base.append(b)
        observation=summarize_frames(base,None,config=self.strategy,measurements={'base':measured_base})
        observation['_latest_pair']=[base[-1]]
        self.evidence.setdefault('prelift',{})[label]=evidence_summary(observation)
        if getattr(self,'detector',None) is not None:
            self.evidence['models']['yolo_last']=dict(self.detector.last or {})
        return observation

    def execute_progressive(self,gate):
        from jetmax_core.prelift_vision import verify_prelift
        self.evidence['columns']={'planning_gate_pass':False,'physics_lift_pass':False,'infra_healthy':None}
        self.grasp_origin=self.tcp().copy()
        # The measured pose includes tracking sag under load. Return to the
        # already planned and collision-checked table height for this grasp.
        self.place_z_m=float(gate['grasp_z_m'])
        write_json(self.run_dir/'arrived-at-grasp.json',dict(monotonic=time.monotonic(),source_stamp=self.stamp))
        deadline=time.monotonic()+5.
        while not (self.run_dir/'grasp-injection-ack.json').is_file():
            if time.monotonic()>deadline: raise GraspRejected('GRASP_INJECTION_ACK_TIMEOUT')
            self.spin(.01)
        json.loads((self.run_dir/'grasp-injection-ack.json').read_text())
        self.evidence['grasp_handshake']={'requested_source_stamp':self.stamp,'acknowledged':True}
        limits=closure_limits(self.object,projected_width(self.object,self.heading('stepped_close',self.object)),
                              self.geometry,self.strategy)
        self.closure=ProgressiveClosure(limits,self.geometry,self.strategy,contact_geometry=dict(
            top_m=self.object['top_m'],table_m=self.object['table_m'],
            pad_height_m=self.profile.raw['gripper_geometry_metadata']['pad_size_m'][2]))
        history=self.evidence['closure']=dict(limits=limits,steps=[],preload_count=0,state='STEPPED_CLOSE')
        self.scorer.begin('grasp'); self.score_phase='grasp'
        previous=self.commanded_width_m
        first_target_cap=max(limits['projected_m'],limits.get('rim_m',limits['projected_m']))+.008
        if self.closure.source=='base_vision':
            heading_close=self.heading('stepped_close_vision',self.object)
            if self.strategy.get('gripper_edge_source','yolo')=='yolo' and self.detector is not None:
                edge_provider=YoloGripperEdgeProvider(self.detector)
            else:
                edge_provider=GreenBodyGripperEdgeProvider()
            init_pkt=self.capture('base')
            init_obs=edge_provider.measure(init_pkt,self.tcp(),heading_close,self.geometry,
                                           obj_mask=self._optional_base_mask(init_pkt))
            self.closure.observe_base_vision(previous,init_obs)
            history['init_base_vision']=init_obs
            while not self.closure.stalled:
                try:
                    width=(min(previous,first_target_cap) if not history['steps']
                           and previous>first_target_cap else self.closure.next_width(previous))
                except GraspRejected as exc:
                    if exc.code=='CLOSURE_FLOOR_CONTACT':
                        history['floor_contact']=True
                        break
                    raise
                self.grip('stepped_close',width)
                self.wait_settle(.12)
                b_pkt=self.capture('base')
                step_obs=edge_provider.measure(b_pkt,self.tcp(),heading_close,self.geometry,
                                               obj_mask=self._optional_base_mask(b_pkt))
                stalled=self.closure.observe_base_vision(width,step_obs)
                history['steps'].append(dict(target_m=width,source_stamp=self.stamp,
                                             base_vision=step_obs,proof=self.closure.last_proof,stalled=stalled))
                previous=width
        else:
            self.closure_wrist()
            previous=self.closure.reference_width(
                self.q['gripper_drive'] if self.closure.source=='joint' else None,self.latest_wrist)
            while not self.closure.stalled:
                width=(min(previous,limits['projected_m']+.006) if not history['steps']
                       and previous>limits['projected_m']+.006 else self.closure.next_width(
                           previous, measured_initial_width=previous if not history['steps'] else None))
                self.close_target_q=self.geometry.width_to_joint(width)
                self.closure.begin_step(self.close_target_q,self.stamp,time.monotonic())
                start_stamp=self.stamp
                self.closure_requests=None;self.closure_observations=[]
                self.grip('stepped_close',width)
                def observe_step():
                    observations=self.closure_observations
                    if len(observations)==2 and all(0<=time.monotonic()-row['frame']['capture_monotonic']<=.6 for row in observations):
                        return self.latest_wrist
                    return self.closure_wrist()
                observed=observe_step()
                if not self.closure.stalled:
                    self.closure_window(start_stamp)
                    observed=observe_step()
                self.observe_closure()
                history['steps'].append(dict(target_m=width,actual_m=self.closure.reference_width(
                    self.q['gripper_drive'] if self.closure.source=='joint' else None,self.latest_wrist),
                    source_stamp=self.stamp,wrist=observed,stalled=self.closure.stalled,
                    contact_geometry=self.closure.last_gap,joint_proof=self.closure.last_proof))
                previous=width
        preload=self.closure.preload_width(previous)
        closure=self.closure
        history.update(stall_kind=closure.stall_kind)
        preload_count=closure.preload_count
        # Closure proof is complete. Preload/recovery must not feed new targets
        # back into the per-command observer; the final-gate watchdog stays live.
        self.closure=None; self.close_target_q=None
        self.grip('preload',preload)
        history.update(state='CLOSED_PENDING_VERIFY',preload_count=preload_count,preload_target_m=preload)
        heading=self.heading('pre_lift',self.object)
        # This only updates MoveIt's collision volume, never the simulated object.
        self.attached=(self.tcp().tolist(),[math.cos(heading/2),math.sin(heading/2),0.,0.])
        if self.strategy.get('enable_relief_reclamp') and closure.stall_kind=='corner_jam':
            relief=float(self.strategy['relief_lift_m'])
            if not 0<relief<=.004:
                raise GraspRejected('INVALID_RELIEF_DISTANCE')
            self.pressure_guard(reserve=1.)
            def read_width(phase):
                packet=self.capture('wrist')
                obs=self.consume_closure_packet(packet)
                if obs['between_pads'] is None:
                    raise GraspRejected('WRIST_TARGET_OBSERVATION_INSUFFICIENT')
                if not obs['between_pads']:
                    raise GraspRejected('TARGET_LOST_'+phase+'_RELIEF')
                return packet,closure.reference_width(self.q['gripper_drive'],obs)
            def relief_step():
                packet,prior=read_width('BEFORE')
                self.vertical('relief_lift',self.grasp_origin[2]+relief,packet)
                return prior
            prior=self.visual_step('relief_lift',relief_step)
            self.wait_settle(.15)
            def reclamp_step():
                packet,actual=read_width('AFTER')
                history['relief']=dict(lift_m=relief,prior_m=prior,after_m=actual,shrink_m=prior-actual)
                if prior-actual>=.002:
                    # Commit the one permitted preload only after this observation is admitted.
                    from copy import copy
                    proposed=copy(closure)
                    proposed.reset_for_reclamp()
                    target=proposed.reclamp_width(actual,preload)
                    self.grip('reclamp',target,packet)
                    closure.preload_count=proposed.preload_count
                    history.update(preload_count=closure.preload_count,reclamp_target_m=target)
            self.visual_step('reclamp',reclamp_step)

        lift=float(self.strategy.get('pre_lift_m',.015))
        if not .012<=lift<=.018: raise GraspRejected('INVALID_PRELIFT_DISTANCE')
        self.scorer.begin('lift'); self.score_phase='lift'
        def prelift_step():
            observed=self.sample_prelift('t0')
            oldest=min(observed['_latest_pair'],key=lambda p:p['capture_monotonic'])
            self.vertical('pre_lift',float(self.tcp()[2])+lift,oldest)
            return observed
        t0=self.visual_step('pre_lift',prelift_step)
        self.wait_settle(.25)
        def lift_step():
            t1=self.sample_prelift('t1')
            self.pressure_guard(reserve=.1)
            decision=verify_prelift(t0,t1,lift,config=self.strategy,qwen=getattr(self,'qwen',None),
                                    hold_deadline=self.pressure_deadline,pump=self.spin)
            self.evidence['prelift']['decision']=decision
            if getattr(self,'qwen',None) is not None:
                self.evidence.setdefault('models',{})['qwen_last']=dict(self.qwen.last or {})
            self.planner.assert_fresh(t1['_latest_pair'])
            self.evidence['columns']['planning_gate_pass']=True
            if not decision['accepted']:
                raise GraspRejected('GRASP_SLIP_OR_DROP_AT_PRELIFT',decision=decision)
            self.pressure_guard(reserve=1.)
            oldest=min(t1['_latest_pair'],key=lambda p:p['capture_monotonic'])
            self.vertical('lift',self.grasp_origin[2]+lift+.040,oldest)
        self.visual_step('lift',lift_step)
        self.evidence['columns']['physics_lift_pass']='lift' in self.evidence['physical']
        # A bounded same-XY return is the placement destination for this matrix.
        self.vertical('place_return',self.place_z_m)
        status=self.final_gate_status
        session=status.get('engine_session')
        prior=max(self.stamp,status.get('source_stamp',-1.))
        requested_at=time.monotonic()
        self.grip('release',self.evidence['requested_open_m'])
        observation=self.confirm_watchdog_open(session,prior,requested_at,
            width_m=self.evidence['requested_open_m'],require_watchdog=False,wait_for_cutoff=False)
        if observation is None: raise GraspRejected('GRIPPER_RELEASE_UNCONFIRMED')
        self.evidence['release_observation']=observation
        self.attached=None; self.score_phase=None
        history['state']='RELEASED'
        self.evidence['released']=True

    def confirm_watchdog_open(self, session, after_stamp, requested_at, *,
                              width_m=None, require_watchdog=True, wait_for_cutoff=True):
        if not session:
            return None
        opened_q = self.geometry.width_to_joint(min(.110 if width_m is None else width_m, self.geometry.max_width))
        # A failed admission does not disable the independent final watchdog.
        # Keep observing until its existing deadline plus opening travel time;
        # ending after three seconds could truncate a still-inward episode.
        now=time.monotonic()
        pressure_deadline=getattr(self,'pressure_deadline',None)
        remaining=0. if pressure_deadline is None or not wait_for_cutoff else max(0.,min(15.,pressure_deadline-now))
        deadline = now + remaining + 3.
        while time.monotonic() < deadline:
            self.spin(.01)
            status = self.final_gate_status
            now = time.monotonic()
            gate_wall = status.get('sample_monotonic', -math.inf)
            measured_q = self.q.get('gripper_drive', math.nan)
            if (status.get('engine_session') == session
                    and status.get('source_stamp', -1.) > after_stamp and self.stamp > after_stamp
                    and requested_at <= gate_wall <= now and now - gate_wall <= self.profile.state_age
                    and requested_at <= self.received <= now and now - self.received <= self.profile.state_age
                    and status.get('pressure_expired') is False and status.get('pressure_since_monotonic') is None
                    and (not require_watchdog or any(e['event']=='watchdog_release' and e['monotonic']>=self.started
                            for e in status.get('pressure_events', [])))
                    and math.isfinite(measured_q) and measured_q >= opened_q - .01):
                return dict(engine_session=session, source_stamp=self.stamp, gate_stamp=status['source_stamp'],
                            joint_rad=measured_q, width_m=self.geometry.observed_width(measured_q).width_m)
        return None

    def recover(self):
        self.closure=None; self.close_target_q=None
        if not self.strategy or self.grasp_origin is None or self.evidence.get('released'):
            return
        self.recovering=True
        errors=[]
        try:
            cutoff=any(e.get('event')=='watchdog_release' and e.get('monotonic',0)>=self.started
                       for e in self.final_gate_status.get('pressure_events',[]))
            # Lower only if an authorized path can finish within the pressure budget.
            if not cutoff and (self.pressure_deadline is None or self.pressure_deadline-time.monotonic()>2.):
                try:
                    if self.tcp()[2]>self.place_z_m+.002:
                        self.vertical('recovery_lower',self.place_z_m)
                except Exception as exc:
                    errors.append(str(exc))
            status = self.final_gate_status
            session = status.get('engine_session')
            prior = max(self.stamp, status.get('source_stamp', -1.))
            requested_at = time.monotonic()
            if cutoff:
                observation=self.confirm_watchdog_open(session,prior,requested_at)
                if observation:
                    self.evidence.update(released=True,release_source='watchdog_measured_open',
                                         release_observation=observation)
                    return
            try:
                # Avoid closing beyond the previous approach/commanded width when recovering.
                observed=self.geometry.observed_width(self.q.get('gripper_drive',math.nan))
                width=max(.110,self.evidence.get('requested_open_m',.110),
                          getattr(self,'commanded_width_m',.110),
                          observed.width_m if observed.in_range else .110)
                self.grip('recovery_release',min(width,self.geometry.max_width))
                observation=self.confirm_watchdog_open(session,prior,requested_at,
                    width_m=min(width,self.geometry.max_width),require_watchdog=False,wait_for_cutoff=False)
                if observation is None: raise GraspRejected('GRIPPER_RELEASE_UNCONFIRMED')
                self.evidence['released']=True
                self.evidence['release_source']='recovery_goal'
                self.evidence['release_observation']=observation
            except Exception as exc:
                errors.append(str(exc))
                observation = self.confirm_watchdog_open(session, prior, requested_at)
                if observation:
                    self.evidence.update(released=True, release_source='watchdog_measured_open',
                                         release_observation=observation)
        finally:
            self.attached=None; self.score_phase=None
            self.evidence['recovery']={'errors':errors,'release_confirmed':self.evidence.get('released',False)}


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    args=parser.parse_args()
    work=Path(os.environ['JETMAX_ROOT'])/'dev/jetmax/work'
    task=json.loads((args.run/'controller.json').read_text())
    rclpy.init()
    node=VisualGrasp(work,args.run,task)
    node.external_cancel_path = args.run/'cancel-requested'
    outcome='SIMULATOR_INTERRUPTED'
    try:
        node.execute_trial()
        outcome='GRASP_PASS'
    except Exception as exc:
        import traceback
        outcome=getattr(exc,'code',str(exc))
        node.evidence.update(details=getattr(exc,'measurement',{}),traceback=traceback.format_exc())
        node.recover()
    finally:
        node.evidence['outcome']=outcome
        path=args.run/'gateway/gateway.jsonl'
        if path.is_file():
            node.evidence['audit']=audit_gateway(path,node.started,{r['command_id'] for r in node.evidence['commands']})
        if node.strategy:
            from jetmax_core.prelift_vision import evidence_summary
            reasons=[str(row.get('reason','')) for row in node.evidence['commands']]
            node.evidence.setdefault('columns',{})['infra_healthy']=outcome not in ('SIMULATOR_INTERRUPTED','Gateway did not obtain fresh Isaac feedback','STARTUP_STOP_NOT_PROVEN') and not any(
                any(code in reason for code in ('LEASE_EXPIRED','TRIAL_CANCEL','JOINT_LIMIT','RAW_STATE_STALE','STOP_NOT_PROVEN'))
                for reason in reasons)
            node.evidence=evidence_summary(node.evidence)
        write_json(args.run/'result.json',node.evidence)
        if getattr(node,'detector',None) is not None:
            node.detector.close()
        node.destroy_node()
        rclpy.shutdown()
    if outcome!='GRASP_PASS':
        print(outcome,flush=True)

if __name__=='__main__':
    main()





