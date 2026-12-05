"""ROS transport for coordinator-owned Isaac physics hook; import after ROS bridge.

API: SimBridge(node,profile_path,enabled=False). sample(sim_time,q,dq,
root_pose,root_linear,root_angular,contacts=None) returns guarded drive targets,
effort limits and a body-frame ideal-base twist. q/dq include all measured DOFs;
root_pose=[x,y,yaw], velocities are world XYZ. Call on every physics frame,
including the first resumed frame, BEFORE applying any targets. set_enabled(True)
is coordinator-only after the user's model GUI gate. No initialization movement.
"""
import math,time,uuid
from .core import RobotProfile,SCHEMA,IDENTITY,decode,encode,identity,Rejected,finite,execution_timing_status
from .sim_gate import JetMaxFinalGate
from .sim_backend import backend_name

class SimBridge:
    def __init__(self,node,profile_path,enabled=False,arm_only=False):
        from std_msgs.msg import String
        from sensor_msgs.msg import JointState
        from rosgraph_msgs.msg import Clock
        from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
        self.arm_only = arm_only
        self.backend = backend_name()
        self.node=node; self.profile=RobotProfile.load(str(profile_path)); self.core=JetMaxFinalGate(self.profile)
        self.String=String; self.JointState=JointState; self.Clock=Clock
        self.session=uuid.uuid4().hex; self.enabled=bool(enabled); self.q={}; self.dq={}
        self.callback_count=0; self.executor=None
        self.last_sim=-math.inf; self.last_wall=None; self.base_since=None; self.error=None
        qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
        self.raw=node.create_publisher(JointState,'/jetmax_sim/joint_states_raw',qos)
        self.status=node.create_publisher(String,'/jetmax_sim/final_status',qos)
        self.clock=node.create_publisher(Clock,'/clock',qos)
        self.subscriptions=[node.create_subscription(String,'/jetmax_sim/'+topic,
            lambda msg,k=kind:self.receive(k,msg),qos) for topic,kind in
            [('final_lease','lease'),('guarded_joint_command','joint'),('guarded_base_command','base'),('final_stop','stop')]]

    def set_enabled(self,enabled):
        self.enabled=bool(enabled)
        if not self.enabled: self.core.stop('CONTROL_DISABLED',self.q)

    def receive(self,kind,msg):
        self.callback_count+=1
        try:
            value=decode(msg.data)
            if value.get('isaac_session')!=self.session: raise Rejected('SIM_SESSION_MISMATCH')
            if kind=='stop':
                key=identity(value); session=value.get('execution_session')
                thermal = value.get('reason') in ('GRIPPER_HOLD_TIMEOUT', 'FINAL_GATE:GRIPPER_HOLD_TIMEOUT')
                if (self.core.active or self.core.pressure_expired or thermal or key in self.core.closed_keys) and (key!=self.core.key or session!=self.core.gateway_session):
                    raise Rejected('STOP_IDENTITY')
                if not self.core.active: self.core.key=key; self.core.gateway_session=session
                self.core.stop(value.get('reason','STOP'),self.q); return
            if not self.enabled: raise Rejected('MODEL_GUI_GATE_PENDING')
            if self.arm_only and (kind == 'base' or (kind == 'lease' and value.get('motion_kind') != 'arm')):
                raise Rejected('STATIC_VISION_ARM_ONLY')
            if kind=='lease': self.core.grant(value,time.monotonic())
            elif kind=='joint': self.core.receive(value,time.monotonic())
            else: self.core.receive_base(value,time.monotonic())
        except Exception as exc:
            self.error=str(exc)
            if kind!='lease' and self.core.active and str(exc) not in ('SIM_SESSION_MISMATCH','STOP_IDENTITY','FINAL_IDENTITY','BASE_IDENTITY','FINAL_COMMAND_REPLAY','BASE_REPLAY'):
                self.core.stop('INVALID_INPUT:'+str(exc),self.q)

    def spin_pending(self,max_callbacks=32,budget_s=.002):
        """Drain ready input once, without 32 empty executor rebuilds per step.

        The physics node owns only this bridge's four subscriptions. Stop at
        the first empty poll, or at the original callback/time budget under
        load. Physics and the wall-clock watchdog therefore always get a turn.
        """
        if self.executor is None:
            from rclpy.executors import SingleThreadedExecutor
            self.executor=SingleThreadedExecutor(context=self.node.context)
            self.executor.add_node(self.node)
        started=time.monotonic()
        for _ in range(max_callbacks):
            before=self.callback_count
            self.executor.spin_once(timeout_sec=0.)
            if self.callback_count==before or time.monotonic()-started>=budget_s:
                break

    def sample(self,sim_time,q,dq,root_pose,root_linear,root_angular,contacts=None,applied_targets=None):
        now=time.monotonic(); self.q=dict(q); self.dq=dict(dq)
        self.core.engine_contacts=list(contacts or [])
        targets=self.core.tick(now,sim_time,self.q,self.dq,applied_targets)
        if not self.enabled:
            self.core.stop('MODEL_GUI_GATE_PENDING',self.q); targets={}
        vectors=[root_pose,root_linear,root_angular]
        if any(len(v)!=3 for v in vectors): raise Rejected('ROOT_STATE_SHAPE')
        vectors=[[finite(x,'root_state') for x in v] for v in vectors]
        pose,linear,angular=vectors
        fresh=sim_time>self.last_sim
        consecutive=self.last_wall is not None and now-self.last_wall<=self.profile.state_age
        stationary=math.hypot(*linear)<=.02 and math.hypot(*angular)<=.05
        if fresh and stationary:
            if self.base_since is None or not consecutive: self.base_since=now
        else: self.base_since=None
        if fresh:
            stamp=self.Clock().clock; sec=int(sim_time); stamp.sec=sec; stamp.nanosec=int((sim_time-sec)*1e9)
            clock=self.Clock(); clock.clock=stamp; self.clock.publish(clock)
            raw=self.JointState(); raw.header.stamp=stamp; raw.name=list(q)
            raw.position=[float(q[n]) for n in raw.name]; raw.velocity=[float(dq[n]) for n in raw.name]
            self.raw.publish(raw)
            row={'schema':SCHEMA,**dict(zip(IDENTITY,self.core.key or (None,None,None,None))),
                'execution_session':self.core.gateway_session,'isaac_session':self.session,
                'backend':self.backend,'engine_session':self.session,'sensor_origin':'sim_'+self.backend,
                'robot_config_hash':self.profile.profile_hash,'source_stamp':sim_time,
                'active':self.core.active,'reason':self.core.reason,'stop_count':self.core.stop_count,
                'control_enabled':self.enabled,'error':self.error,
                'base_model':'ideal_holonomic','base_pose':pose,'base_linear_velocity':linear,
                'base_angular_velocity':angular,'base_stationary_seconds':now-self.base_since if self.base_since is not None else 0.,
                'feedback_source':'engine_joint_state','base_feedback_source':'ideal_holonomic_backend_root','contacts':contacts or [],
                'drive_effort_limits':self.core.effort_limits,'physical_complete':False,
                **execution_timing_status(self.core,now)}
            self.status.publish(self.String(data=encode(row)))
            self.last_sim=sim_time; self.last_wall=now
        return {'joint_targets':targets,'effort_limits':dict(self.core.effort_limits),
                'base_twist':self.core.base_twist if self.enabled and self.core.active else (0.,0.,0.),
                'active':self.core.active,'reason':self.core.reason,'base_model':'ideal_holonomic'}

    def close(self):
        self.core.stop('SIM_BRIDGE_CLOSE',self.q)
        if self.executor is not None:
            self.executor.remove_node(self.node)
            self.executor.shutdown(timeout_sec=0.)
            self.executor=None
        for subscription in self.subscriptions: self.node.destroy_subscription(subscription)
        for publisher in (self.raw,self.status,self.clock): self.node.destroy_publisher(publisher)
