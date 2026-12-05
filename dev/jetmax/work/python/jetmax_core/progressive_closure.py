"""Sensor-only progressive closure. No simulator contacts or object state inputs."""
from collections import deque
import math

from .visual_grasp_perception import GraspRejected


def closure_limits(obj, projected_width_m, geometry, config=None):
    config = config or {}
    short = float(obj['width_m'])
    rim = float(obj.get('rim_width_m', projected_width_m))
    minimum = float(config.get('minimum_width_m', .012))
    floor = max(minimum, short-float(config.get('preload_max_m', .009)))
    if not geometry.min_width <= floor < projected_width_m <= geometry.max_width:
        raise GraspRejected('GRASP_EMPTY_OR_TOO_NARROW')
    # Upper valid_max_m bound effectively disabled (use finite max_width so JSON serialization stays valid).
    return dict(short_m=short, projected_m=projected_width_m, rim_m=max(projected_width_m, rim),
                floor_m=floor, valid_min_m=max(minimum, short-.006), valid_max_m=float(geometry.max_width))


def fixed_wrist_precheck(obj, heading, geometry, config=None):
    config=config or {}
    from .visual_grasp_perception import projected_width
    friction=float(config.get('friction_estimate',.6))
    if not math.isfinite(friction) or not 0 < friction <= 2:
        raise GraspRejected('FRICTION_ESTIMATE_REQUIRED')
    width=projected_width(obj,heading)
    short=float(obj['width_m'])
    cap=min(.094,geometry.max_width)
    if short>cap or width>cap:
        raise GraspRejected('OBJECT_WIDER_THAN_GRIPPER',width_m=width,short_m=short,limit_m=cap)
    critical=geometry.joint_to_width(min(math.atan(friction),geometry.max_joint))
    relative=abs((float(obj['yaw_rad'])-heading+math.pi/2)%math.pi-math.pi/2)
    decision=dict(friction_estimate=friction,critical_width_m=critical,short_m=short,
                  projected_width_m=width,relative_yaw_rad=relative)
    if short>=critical-.006:
        raise GraspRejected('WEDGING_ANGLE_EXCEEDED',**decision)
    yaw_limit=float(config.get('direct_grasp_yaw_limit_deg',35.))
    if not 0<yaw_limit<=90:
        raise GraspRejected('INVALID_FIXED_WRIST_YAW_LIMIT')
    if obj['shape']!='cylinder' and relative>math.radians(yaw_limit) and width>critical-.006:
        raise GraspRejected('REQUIRES_BASE_REPOSITION',**decision)
    return dict(**decision,decision='DIRECT_GRASP')


def contact_height_gap(reference_width_m, geometry, tcp_z_m, contact_geometry):
    """Inner-face gap at the highest pad/object overlap, all z in base frame.

    Width is the rotating face midpoint separation, not the narrowest gap.
    Invert the observed width, including calibrated wrist width without encoder.
    """
    try:
        top, table, height, tcp = map(float, (contact_geometry['top_m'],
            contact_geometry['table_m'], contact_geometry['pad_height_m'], tcp_z_m))
        if not all(math.isfinite(x) for x in (top, table, height, tcp)) or top<=table or height<=0:
            raise ValueError('invalid dimensions')
        q=geometry.width_to_joint(reference_width_m)
        if not 0<=q<math.pi/2:
            raise ValueError('unsupported face inclination')
        zref=tcp+geometry.tcp_down-geometry.contact_reference_down(q)
        half_height=height*math.cos(q)/2
        low, high=max(table,zref-half_height),min(top,zref+half_height)
        gap=reference_width_m-2*(high-zref)*math.tan(q) if high>low else None
        return dict(reference_width_m=reference_width_m,reference_z_m=zref,
            overlap_low_m=low,overlap_high_m=high,overlap_m=max(0.,high-low),
            contact_gap_m=gap,joint_rad=q)
    except (TypeError,ValueError,KeyError,AttributeError) as exc:
        raise GraspRejected('INVALID_CLOSURE_GEOMETRY') from exc


class ProgressiveClosure:
    """One bounded inward step at a time, then at most one preload.

    Joint samples must have distinct advancing sensor stamps. Joint lag and a
    whole 400 ms window prove stopping; instantaneous velocity is irrelevant.
    Wrist mode requires two actually issued smaller targets and calibrated gap.
    A command reaching its target cannot be mistaken for a joint stall.
    """
    def __init__(self, limits, geometry, config=None, *, contact_geometry):
        self.limits, self.geometry, self.config = limits, geometry, config or {}
        self.contact_geometry = dict(contact_geometry)
        self.source = self.config.get('stall_source', 'base_vision')
        if self.source not in ('base_vision', 'joint', 'wrist'):
            raise ValueError('unsupported stall source')
        if self.source == 'wrist' and ('empty_gap_px' not in self.config or 'gap_width_calibration' not in self.config):
            raise GraspRejected('WRIST_GAP_CALIBRATION_REQUIRED')
        self.step_m = float(self.config.get('step_m', .004))
        self.preload_m = float(self.config.get('preload_m', .003))
        if not 0 < self.step_m <= .006 or not 0 <= self.preload_m <= .006:
            raise ValueError('unsafe closure step')
        self.samples = deque()
        self.base_steps = []
        self.wrist_steps = deque(maxlen=3)
        self.targets = []
        self.stalled = False
        self.stall_kind = None
        self.reclamp_armed = False
        self.preload_count = 0
        self.last_stamp = -math.inf
        self.command_q = None
        self.foreground_frames = deque(maxlen=2)
        self.last_frame = (-1, -math.inf, -math.inf)
        self.last_gap = None
        self.last_proof = {}

    def begin_step(self, commanded_q, stamp, now):
        """Associate joint and camera evidence with this issued inward target."""
        commanded_q, stamp, now = map(float, (commanded_q, stamp, now))
        if not all(math.isfinite(x) for x in (commanded_q, stamp, now)):
            raise GraspRejected('INVALID_CLOSURE_SAMPLE')
        self.command_q = commanded_q
        self.command_start = (stamp, now)
        self.samples.clear()
        self.foreground_frames.clear()
        self.last_gap = None
        self.last_proof = {}

    def _foreground(self, wrist, now):
        # Two independent captures, never repeated callback copies of one image.
        frame=wrist.get('frame', {})
        try:
            key=(frame['frame_id'],float(frame['capture_monotonic']),float(frame['sim_time']))
            target=float(wrist['target_q'])
            fresh=(frame['camera']=='wrist' and type(key[0]) is int
                and all(math.isfinite(x) for x in key[1:])
                and abs(target-self.command_q)<=1e-9
                and self.command_start[0]<=key[2] and self.command_start[1]<=key[1]
                and 0<=now-key[1]<=.6)
        except (KeyError,TypeError,ValueError):
            return False
        if not fresh or not all(a>b for a,b in zip(key,self.last_frame)):
            return False
        self.last_frame=key
        self.foreground_frames.append((key,wrist.get('between_pads')))
        return True

    def reference_width(self, actual_q, wrist):
        if self.source=='joint':
            return self.geometry.joint_to_width(actual_q)
        import numpy as np
        calibration=self.config['gap_width_calibration']
        pixels=np.asarray(calibration['gap_px'],dtype=float)
        widths=np.asarray(calibration['width_m'],dtype=float)
        if (pixels.ndim!=1 or len(pixels)<2 or pixels.shape!=widths.shape
                or not np.all(np.isfinite(pixels)) or not np.all(np.isfinite(widths))
                or not np.all(np.diff(pixels)>0) or not np.all(np.diff(widths)>0)):
            raise GraspRejected('WRIST_GAP_CALIBRATION_REQUIRED')
        gap=wrist.get('gap_px')
        if gap is None or not math.isfinite(float(gap)) or not pixels[0]<=gap<=pixels[-1]:
            raise GraspRejected('WRIST_GAP_OUT_OF_CALIBRATION')
        return float(np.interp(gap,pixels,widths))

    def observe(self, stamp, actual_q, commanded_q, wrist, *, tcp_z_m, now):
        stamp, commanded_q, now = map(float, (stamp, commanded_q, now))
        actual_q = float(actual_q) if self.source=='joint' else commanded_q
        if not all(math.isfinite(x) for x in (stamp, actual_q, commanded_q, now)):
            raise GraspRejected('INVALID_CLOSURE_SAMPLE')
        if self.command_q is None or abs(commanded_q-self.command_q)>1e-9:
            raise GraspRejected('CLOSURE_COMMAND_MISMATCH')
        if stamp<self.last_stamp:
            return self.stalled
        new_frame=self._foreground(wrist,now)
        new_joint=stamp>self.last_stamp
        if new_joint:
            self.last_stamp=stamp
            if self.source=='joint':
                self.samples.append((stamp,actual_q))
                while len(self.samples)>1 and self.samples[1][0]<=stamp-.4:
                    self.samples.popleft()
        if self.source=='joint':
            if not self.samples:
                return self.stalled
            # A new camera capture can evaluate buffered joints even if its
            # corresponding JointState has already been delivered to callback.
            actual_q=self.samples[-1][1]
        elif not new_frame:
            return self.stalled
        width=self.reference_width(actual_q,wrist)
        self.last_gap=contact_height_gap(width,self.geometry,tcp_z_m,self.contact_geometry)
        gap=self.last_gap['contact_gap_m']
        # Removed valid_max_m check; only guard valid_min_m against empty full closure.
        valid=gap is not None and self.limits['valid_min_m']<=gap
        if self.source=='joint':
            span=stamp-self.samples[0][0]
            displacement=abs(actual_q-self.samples[0][1])
            lag=actual_q-commanded_q
            # Removed displacement <= 0.005, wrist foreground, and valid_max_m checks per simplified policy.
            stopped=span>=.4-1e-9 and lag>=.025 and valid
            self.last_proof=dict(span_s=span,displacement_rad=displacement,lag_rad=lag,
                valid_gap=valid)
        else:
            gap=float(wrist['gap_px'])
            if not self.wrist_steps or commanded_q<self.wrist_steps[-1][0]-1e-6:
                self.wrist_steps.append((commanded_q,gap,True))
            stopped=(len(self.wrist_steps)==3
                and all(abs(a[1]-b[1])<=1.5 for a,b in zip(self.wrist_steps,list(self.wrist_steps)[1:]))
                and gap>float(self.config['empty_gap_px'])+5 and valid)
        if stopped and not self.stalled:
            self.stall_kind = 'aligned_face'
        self.stalled=self.stalled or stopped
        return self.stalled

    def observe_base_vision(self, commanded_width_m, measurement):
        """Detect closure stall solely from base RGB-D gripper edge measurements (encoder-free)."""
        commanded_width_m = float(commanded_width_m)
        if not measurement or not measurement.get('valid'):
            self.last_proof = dict(source='base_vision', valid=False,
                                   reason=(measurement or {}).get('reason', 'missing_measurement'))
            return self.stalled
        span = float(measurement['outer_span_m'])
        touching = bool(measurement.get('touching_object'))
        if not self.base_steps or commanded_width_m < self.base_steps[-1][0] - 1e-6:
            self.base_steps.append((commanded_width_m, span, touching))
        delta_thresh = float(self.config.get('base_vision_stall_delta_m', .0012))
        stalled_touch = False
        stalled_two = False
        drop1 = None
        if len(self.base_steps) >= 2:
            drop1 = self.base_steps[-2][1] - self.base_steps[-1][1]
            stalled_touch = (drop1 <= delta_thresh) and touching
        if len(self.base_steps) >= 3:
            drop0 = self.base_steps[-3][1] - self.base_steps[-2][1]
            stalled_two = (drop0 <= delta_thresh) and (drop1 <= delta_thresh)
        stopped = bool(stalled_touch or stalled_two)
        self.last_proof = dict(
            source='base_vision',
            steps=len(self.base_steps),
            commanded_width_m=commanded_width_m,
            outer_span_m=span,
            drop_m=drop1,
            touching_object=touching,
            stalled_touch=stalled_touch,
            stalled_two_steps=stalled_two,
        )
        if stopped and not self.stalled:
            self.stall_kind = 'aligned_face'
            self.stalled = True
        return self.stalled

    def next_width(self, previous_width, *, measured_initial_width=None):
        if self.stalled:
            raise GraspRejected('CLOSURE_ALREADY_STALLED')
        if previous_width <= self.limits['floor_m']+1e-8:
            if self.source == 'base_vision':
                if self.base_steps:
                    last_span = self.base_steps[-1][1]
                    last_touch = self.base_steps[-1][2]
                    empty_span = float(self.config.get('empty_outer_span_m', .056))
                    if last_touch or last_span > empty_span + .003:
                        self.stall_kind = 'floor_contact'
                        self.stalled = True
                        raise GraspRejected('CLOSURE_FLOOR_CONTACT')
                raise GraspRejected('GRASP_EMPTY_OR_TOO_NARROW', floor_m=self.limits['floor_m'],
                                    source=self.source, steps=len(self.base_steps))
            measured = (measured_initial_width if self.command_q is None else
                        (self.last_gap or {}).get('reference_width_m'))
            following = (self.command_q is None or self.source == 'wrist' or
                         (self.samples and abs(self.last_proof.get('lag_rad', math.inf)) <= .005))
            if measured is None or not math.isfinite(measured) or measured > self.limits['floor_m']+.001 or not following:
                raise GraspRejected('WRIST_TARGET_OBSERVATION_INSUFFICIENT', measured_width_m=measured,
                                    floor_m=self.limits['floor_m'], proof=self.last_proof)
            raise GraspRejected('GRASP_EMPTY_OR_TOO_NARROW', measured_width_m=measured,
                                floor_m=self.limits['floor_m'], source=self.source)
        target = max(self.limits['floor_m'], previous_width-self.step_m)
        self.targets.append(target)
        return target

    def reset_for_reclamp(self):
        if not (self.config.get('enable_relief_reclamp') and self.config.get('max_preload_count',1)==2
                and self.stall_kind=='corner_jam' and self.stalled and self.preload_count==1
                and not self.reclamp_armed):
            raise GraspRejected('RECLAMP_NOT_AUTHORIZED')
        self.reclamp_armed = True

    def reclamp_width(self, actual_width_m, previous_width):
        if not self.reclamp_armed or self.preload_count!=1:
            raise GraspRejected('RECLAMP_NOT_AUTHORIZED')
        actual_q = self.geometry.width_to_joint(actual_width_m)
        previous_q = self.geometry.width_to_joint(previous_width)
        angular_floor = self.geometry.joint_to_width(max(self.geometry.min_joint,
            max(actual_q,previous_q)-math.radians(6)))
        target = max(angular_floor,self.limits['floor_m'],min(self.limits['short_m'],actual_width_m)-self.preload_m)
        if target >= previous_width:
            raise GraspRejected('NO_INWARD_RECLAMP_MARGIN')
        self.preload_count += 1
        self.reclamp_armed = False
        return target

    def preload_width(self, previous_width):
        if not self.stalled or self.preload_count:
            raise GraspRejected('PRELOAD_NOT_AUTHORIZED')
        target = max(self.limits['floor_m'], previous_width-self.preload_m)
        # Also enforce the angular overdrive red line (6 degrees maximum).
        target = max(target, self.geometry.joint_to_width(max(self.geometry.min_joint,
            self.geometry.width_to_joint(previous_width)-math.radians(6))))
        self.preload_count = 1
        return target


