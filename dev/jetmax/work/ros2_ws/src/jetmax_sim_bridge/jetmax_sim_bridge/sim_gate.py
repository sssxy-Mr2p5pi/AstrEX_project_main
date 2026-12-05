"""Simulator-independent final gate; no engine mutation or ROS dependency.

The coordinator reads actual engine state, calls tick, and applies only its
returned targets. Base twist is body-frame (vx,vy,wz); object poses are never
returned. The ideal base backend must apply its own world collision/bounds check.
"""
import math
from .core import FinalGateCore, Rejected, finite, identity


class JetMaxFinalGate(FinalGateCore):
    def __init__(self,profile):
        super().__init__(profile)
        self.base_twist=(0.,0.,0.); self.last_progress_wall=None; self.engine_contacts=[]
        self.pressure_since=None
        self.pressure_deadline=None
        self.pressure_events=[]
        self.pressure_expired=False
        self.release_event_pending=False
        self.pressure_fault_key=None
        self.pressure_fault_recorded=False
        self.max_hold_s=finite(profile.raw.get('gripper_max_hold_s',profile.raw.get('max_hold_s',15.)),'gripper_max_hold_s')
        if not 0 < self.max_hold_s <= 15.: raise Rejected('GRIPPER_HOLD_LIMIT')
        self.local_positions={}
        from .bounded import geometry_from_profile
        geometry=geometry_from_profile(profile)
        self.release_q=geometry.width_to_joint(min(.110,geometry.max_width))

    def grant(self,message,now):
        if message.get('motion_kind') not in ('arm','gripper','move'): raise Rejected('FINAL_MOTION_KIND')
        if self.pressure_expired: raise Rejected('GRIPPER_HOLD_TIMEOUT_RELEASE_PENDING')
        super().grant(message,now)
        if len(self.base_twist)!=3: self.base_twist=(0.,0.,0.)

    def receive(self,message,now):
        if not self.active or now>=self.lease_until: raise Rejected('FINAL_NO_LEASE')
        # An incomplete joint vector must not leave a prior phase's target alive.
        allowed=self.profile.arm_joint_names if self.motion_kind=='arm' else self.profile.gripper_joint_names
        if set(message.get('names',[]))!=set(allowed): raise Rejected('FINAL_COMPLETE_GROUP_REQUIRED')
        super().receive(message,now)
        if self.motion_kind=='gripper': self.gripper_hold.clear()

    def receive_base(self,message,now):
        if self.motion_kind!='move' or not self.active or now>=self.lease_until: raise Rejected('BASE_NOT_AUTHORIZED')
        if identity(message)!=self.key or message.get('execution_session')!=self.gateway_session: raise Rejected('BASE_IDENTITY')
        seq=message.get('seq')
        if type(seq) is not int or seq<=self.command_seq: raise Rejected('BASE_REPLAY')
        age=now-finite(message.get('source_monotonic'),'source_monotonic')
        if age<0 or age>self.profile.state_age: raise Rejected('BASE_STALE')
        base=self.profile.raw.get('base',{})
        if base.get('model',base.get('base_model'))!='ideal_holonomic': raise Rejected('BASE_MODEL')
        vx,vy,wz=(finite(message.get(k),k) for k in ('vx','vy','wz'))
        if math.hypot(vx,vy)>min(.10,base.get('max_linear_velocity',.10)) or abs(wz)>min(.4,base.get('max_angular_velocity',.4)):
            raise Rejected('BASE_VELOCITY_LIMIT')
        self.command_seq=seq; self.last_target_received=now; self.base_twist=(vx,vy,wz)

    def object_between_fingers(self):
        # Approved scene's free rigid object only; table/robot contact is insufficient.
        sides=set()
        for contact in self.engine_contacts:
            bodies={str(contact.get('body0','')),str(contact.get('body1',''))}
            if '/World/Task/Object' not in bodies: continue
            for side in ('left','right'):
                if any(b.endswith('/gripper_'+side+'_finger') for b in bodies): sides.add(side)
        return sides=={'left','right'}

    def stop(self,reason,positions):
        # Completion heartbeats may race a thermal cutoff. The fault belongs to
        # this command identity and survives until a different command is admitted.
        if reason in ('GRIPPER_HOLD_TIMEOUT', 'FINAL_GATE:GRIPPER_HOLD_TIMEOUT'):
            if not self.pressure_fault_recorded or self.key != self.pressure_fault_key:
                self.pressure_fault_key = self.key
                self.pressure_fault_recorded = True
                self.pressure_expired = True
                self.release_event_pending = True
        if self.pressure_fault_recorded and self.key==self.pressure_fault_key:
            reason='GRIPPER_HOLD_TIMEOUT'
        recapture=self.active or reason!=self.reason
        normal=reason=='CONTROLLER_COMPLETE_PHYSICAL_EVALUATION_REQUIRED'
        held=dict(self.gripper_hold) if normal else {}
        normal_targets=dict(self.hold)
        if normal and self.active:
            # A completed position trajectory must keep its terminal setpoint.
            # Replacing it with gravity-deflected feedback accumulates sag at
            # every stage transition, including when only the gripper moves.
            normal_targets.update(self.targets)
        if normal and self.active and self.motion_kind=='gripper':
            for name in self.profile.gripper_joint_names:
                target=self.targets.get(name)
                # Green geared jaw closes toward the smaller angle. Keep only the
                # already-authorized target/effort, independent of transient contact/velocity.
                if target is not None and target<positions.get(name,-math.inf):
                    held[name]=target
        kind=self.motion_kind; self.motion_kind=None; self.gripper_hold.clear()
        super().stop(reason,positions)
        self.motion_kind=kind; self.base_twist=(0.,0.,0.)
        if normal:
            self.gripper_hold=held
            if normal_targets:self.hold=normal_targets
            # Opening targets are retained too; gravity sag must not redefine them.
            self.hold.update(held)
        else:
            # Even an idle cancel/fault clears any prior pressure target.
            for name in self.profile.names:
                if recapture and name in positions:self.hold[name]=float(positions[name])

    def tick(self,now,sim_time,positions,velocities,applied_targets=None):
        finite(now,'monotonic'); finite(sim_time,'sim_time')
        self.local_positions=dict(positions)
        if sim_time>self.last_sim_time:
            if self.last_progress_wall is not None and now-self.last_progress_wall>self.profile.state_age:
                self.stop('SIM_LONG_FRAME',positions)
            self.last_progress_wall=now
        elif self.last_progress_wall is not None and now-self.last_progress_wall>self.profile.state_age:
            self.stop('SIM_CLOCK_FROZEN',positions)
        output=super().tick(now,sim_time,positions,velocities)
        names=self.profile.gripper_joint_names
        # The previous applied target can lag a change in the gate request.
        # Keep the original deadline while either setpoint is still inward.
        def inward(targets):
            return any(n in positions and math.isfinite(positions[n])
                       and targets.get(n, positions[n]) < positions[n] - .002 for n in names)

        applied_inward = inward(applied_targets or {})
        if (self.pressure_deadline is not None and now >= self.pressure_deadline
                and not self.pressure_expired):
            self.stop('GRIPPER_HOLD_TIMEOUT', positions)
        if self.pressure_expired:
            # Once either the driver or the controller reports the cutoff, keep
            # the opening target until the jaws are measured open.
            if self.release_event_pending:
                elapsed = None if self.pressure_since is None else now - self.pressure_since
                self.pressure_events.append(dict(event='watchdog_release', monotonic=now, duration_s=elapsed))
                self.release_event_pending = False
            self.hold.update({n:max(positions.get(n,self.release_q),self.release_q) for n in names})
            output=dict(self.hold)
            if not applied_inward and all(n in positions and positions[n]>=self.release_q-.01 for n in names):
                self.pressure_expired=False
        pressure = inward(output) or applied_inward
        if pressure and self.pressure_since is None:
            self.pressure_since=now; self.pressure_deadline=now+self.max_hold_s
            self.pressure_events.append(dict(event='pressure_started',monotonic=now,deadline=self.pressure_deadline))
        if self.pressure_since is not None and not pressure:
            self.pressure_events.append(dict(event='pressure_released',monotonic=now,
                duration_s=now-self.pressure_since))
            self.pressure_since=None; self.pressure_deadline=None
        return output
