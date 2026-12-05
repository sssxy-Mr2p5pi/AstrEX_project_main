"""Command preparation and aggregate target cache; never measured feedback.

Serial writes cannot make a three-servo command atomic. A partial write failure
invalidates the aggregate cache and attempts an independent stop for all axes.
Failure and stop-write outcomes remain visible through ArmWriteError.
"""
from dataclasses import dataclass
import threading
from .kinematics import JetMaxKinematics
from .servo import ServoCancelled
from .validation import bounded


@dataclass(frozen=True)
class ArmCommand:
    requested_joints: tuple
    sent_pulses: tuple
    effective_joints: tuple
    effective_position: tuple
    duration_s: float
    generation: int
    state_source: str = "command_cache_not_feedback"


class ArmWriteError(RuntimeError):
    def __init__(self,message,stop_error=None):
        super().__init__(message)
        self.stop_error = stop_error


class ArmController:
    def __init__(self,servo_client,kinematics=None):
        self.servo_client = servo_client
        self.kinematics = kinematics or JetMaxKinematics()
        self._command = None
        self._lock = threading.Lock()

    @property
    def command_cache(self):
        command = self._command
        if command is None or command.generation != self.servo_client.generation or self.servo_client.cancelled:
            return None
        return command

    def set_joints(self,joints,duration_s,*,timeout=.1):
        joints = self.kinematics.limits.validate(joints)
        duration_s = bounded(duration_s,.01,30,"duration_s")
        timeout = bounded(timeout,.0001,30,"timeout")
        pulses = self.kinematics.joints_to_pulses(joints)
        # Check every eventual target before the first transport mutation.
        integer_pulses=[]
        for servo_id,pulse in enumerate(pulses,1):
            if servo_id not in self.servo_client.pulse_limits:
                raise ValueError("all three arm servo limits are required")
            low,high = self.servo_client.pulse_limits[servo_id]
            pulse=low if low-1e-9 <= pulse < low else high if high < pulse <= high+1e-9 else pulse
            bounded(pulse,low,high,"pulse")
            integer_pulses.append(int(pulse))
        effective_joints=self.kinematics.pulses_to_joints(integer_pulses)
        for q,low,high in zip(effective_joints,self.kinematics.limits.lower,self.kinematics.limits.upper):
            if not low-1e-12 <= q <= high+1e-12:
                raise ValueError("quantized target exceeds configured joint limits")
        with self._lock:
            generation = self.servo_client.generation
            self._command = None
            sent=[]
            try:
                for servo_id,pulse in enumerate(integer_pulses,1):
                    target=self.servo_client.set_position(servo_id,pulse,duration_s,timeout=timeout,
                                                         expected_generation=generation)
                    sent.append(target.sent_pulse)
                if generation != self.servo_client.generation or self.servo_client.cancelled:
                    raise ServoCancelled("aggregate target invalidated")
            except Exception as exc:
                stop_error=None
                try:
                    self.servo_client.cancel((1,2,3),timeout=timeout)
                except Exception as stop_exc:
                    stop_error=repr(stop_exc)
                raise ArmWriteError("arm write incomplete; target cache invalidated",stop_error) from exc
            effective_joints=self.kinematics.pulses_to_joints(sent)
            # Pulse quantization is explicit; source limits were checked above.
            effective_position=self.kinematics.forward(effective_joints,check_limits=False)
            command=ArmCommand(joints,tuple(sent),effective_joints,effective_position,
                               round(duration_s*1000)/1000,generation)
            self._command=command
            return command

    def set_position(self,position,duration_s,*,timeout=.1,seed=None):
        joints=self.kinematics.inverse(position,seed=seed)
        return self.set_joints(joints,duration_s,timeout=timeout)

    def cancel(self,*,timeout=.1):
        # Does not acquire the potentially occupied multi-command lock.
        self._command=None
        self.servo_client.cancel((1,2,3),timeout=timeout)
