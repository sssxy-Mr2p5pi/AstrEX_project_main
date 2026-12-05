"""Explicit approximate linkage geometry; no default hardware PWM calibration.

One driven joint q in radians, q=0 closed, increasing q opens both fingers.
This is the S2 idealized symmetric linkage, not measured real-hardware geometry.
"""
from dataclasses import dataclass, fields
from collections.abc import Mapping
import math
from .validation import bounded, finite


@dataclass(frozen=True)
class GripperGeometry:
    link_length: float = 0.028999
    pivot_half_span: float = 0.00494
    pad_inward_offset: float = 0.0072
    max_joint: float = 0.8
    palm_drop: float = 0.046019
    pad_center_offset: float = 0.025
    tcp_down: float = 0.095

    def __post_init__(self):
        bounded(self.link_length, 1e-9, 1, "link_length")
        for name in ("pivot_half_span", "pad_inward_offset", "palm_drop", "pad_center_offset", "tcp_down"):
            bounded(getattr(self,name), 0, 1, name)
        ratio = (self.pad_inward_offset-self.pivot_half_span)/self.link_length
        if not -1 < ratio < 1:
            raise ValueError("closed linkage cannot reach zero gap")
        theta = math.asin(ratio)
        bounded(self.max_joint, 1e-9, math.pi/2-theta, "max_joint")
        if theta < -math.pi/2:
            raise ValueError("linkage branch is not monotonic")

    @property
    def closed_angle(self):
        return math.asin((self.pad_inward_offset-self.pivot_half_span)/self.link_length)

    @property
    def min_joint(self):
        return 0.0

    @property
    def min_width(self):
        return 0.0

    @property
    def max_width(self):
        return self.joint_to_width(self.max_joint)

    def joint_to_width(self, joint, *, check_limits=True):
        joint = (bounded(joint, self.min_joint, self.max_joint, "gripper_drive")
                 if check_limits else finite(joint, "gripper_drive"))
        return 2*self.link_length*(math.sin(joint+self.closed_angle)-math.sin(self.closed_angle))

    def observed_width(self, joint):
        """Return unclamped derived width together with explicit limit status."""
        return _observe_width(self,joint)

    def width_to_joint(self, width):
        width = bounded(width, self.min_width, self.max_width, "width_m")
        if width == self.max_width:
            return self.max_joint
        ratio = width/(2*self.link_length)+math.sin(self.closed_angle)
        return math.asin(max(-1.0,min(1.0,ratio)))-self.closed_angle

    def pad_center_down(self, joint):
        """Actual pad center depth; the fixed TCP is a planning reference only."""
        joint = bounded(joint, self.min_joint, self.max_joint, "gripper_drive")
        return self.palm_drop+self.link_length*math.cos(joint+self.closed_angle)+self.pad_center_offset


@dataclass(frozen=True)
class PwmCalibration:
    """Explicit endpoint calibration; direction must be supplied, never guessed."""
    closed_deg: float
    open_deg: float

    def __post_init__(self):
        bounded(self.closed_deg, 0, 180, "closed_deg")
        bounded(self.open_deg, 0, 180, "open_deg")
        if self.closed_deg == self.open_deg:
            raise ValueError("calibration endpoints must differ")

    def width_to_pwm_deg(self, width, geometry):
        joint = geometry.width_to_joint(width)
        return self.closed_deg+(self.open_deg-self.closed_deg)*joint/geometry.max_joint


@dataclass(frozen=True)
class GearedJawGeometry:
    """Approximate green JetMax 132 mm gripper with two rigid geared jaws.

    Positive q opens the positive-Y jaw by rotation about -X; the other jaw
    counter-rotates. There are no fingertip-leveling joints. The manufacturer
    drawing gives 32 mm pivot spacing and 132 mm maximum opening. The contact
    vector and mounting depth below are a declared geometric proxy, not measured
    calibration. Width is the Y separation of inner contact-plane reference
    points, not a guarantee of parallel pads or minimum gap over each whole pad.

    At q=0 the positive-side inner reference is at
    (Y,Z_down)=(pivot_half_span-contact_inward,pivot_depth+contact_down).
    Rotate its rigid vector (-contact_inward,contact_down) to calculate opening.
    The pad-center vector is one millimetre farther outward in the default
    proxy; its depth must not be confused with the inner-plane reference depth.
    """
    pivot_half_span: float = 0.016
    contact_inward: float = 0.016
    contact_down: float = 0.066
    pivot_depth: float = 0.016
    pad_center_inward: float = 0.015
    max_width: float = 0.132
    tcp_down: float = 0.082

    def __post_init__(self):
        bounded(self.pivot_half_span, 1e-9, 1, "pivot_half_span")
        bounded(self.contact_inward, 0, self.pivot_half_span, "contact_inward")
        bounded(self.contact_down, 1e-9, 1, "contact_down")
        bounded(self.pivot_depth, 0, 1, "pivot_depth")
        bounded(self.pad_center_inward, 0, self.contact_inward, "pad_center_inward")
        bounded(self.tcp_down, 0, 2, "tcp_down")
        # Restrict the inverse to the unique opening branch from 0 to pi/2.
        # At pi/2 the inner reference has Y=pivot_half_span+contact_down.
        bounded(self.max_width, self.min_width, 2*(self.pivot_half_span+self.contact_down), "max_width")
        if self.max_width <= self.min_width:
            raise ValueError("maximum width must exceed the closed reference gap")

    @property
    def min_joint(self):
        return 0.0

    @property
    def min_width(self):
        return 2*(self.pivot_half_span-self.contact_inward)

    @property
    def max_joint(self):
        return self._inverse_reference_gap(self.max_width)

    def _inverse_reference_gap(self, width):
        radius = math.hypot(self.contact_inward,self.contact_down)
        phase = math.atan2(self.contact_inward,self.contact_down)
        ratio = (width/2-self.pivot_half_span)/radius
        return math.asin(max(-1.0,min(1.0,ratio)))+phase

    def joint_to_width(self, joint, *, check_limits=True):
        joint = (bounded(joint,self.min_joint,self.max_joint,"gripper_drive")
                 if check_limits else finite(joint,"gripper_drive"))
        if joint == self.min_joint:
            return self.min_width
        if joint == self.max_joint:
            return self.max_width
        return 2*(self.pivot_half_span-self.contact_inward*math.cos(joint)
                  +self.contact_down*math.sin(joint))

    def observed_width(self, joint):
        """Return unclamped derived width together with explicit limit status."""
        return _observe_width(self,joint)

    def width_to_joint(self, width):
        width = bounded(width,self.min_width,self.max_width,"width_m")
        if width == self.min_width:
            return self.min_joint
        if width == self.max_width:
            return self.max_joint
        return self._inverse_reference_gap(width)

    def contact_reference_down(self, joint):
        """Depth of the rotating inner contact-plane reference, metres."""
        joint = bounded(joint,self.min_joint,self.max_joint,"gripper_drive")
        return self.pivot_depth+self.contact_inward*math.sin(joint)+self.contact_down*math.cos(joint)

    def pad_center_down(self, joint):
        """Depth of the actual pad center used by the collision proxy, metres."""
        joint = bounded(joint,self.min_joint,self.max_joint,"gripper_drive")
        return self.pivot_depth+self.pad_center_inward*math.sin(joint)+self.contact_down*math.cos(joint)


@dataclass(frozen=True)
class GripperObservation:
    """Geometry derived from a supplied joint sample, not an independent gap sensor."""
    joint_rad: float
    width_m: float
    in_range: bool
    lower_rad: float
    upper_rad: float
    state_source: str = "derived_from_supplied_joint_not_independent_gap_measurement"


def _observe_width(geometry, joint):
    joint = finite(joint,"gripper_drive")
    return GripperObservation(joint,geometry.joint_to_width(joint,check_limits=False),
        geometry.min_joint <= joint <= geometry.max_joint,geometry.min_joint,geometry.max_joint)


def geometry_from_spec(spec):
    """Construct one of the two declared gripper models from a profile object.

    The original untagged seven-field specification remains the small parallel
    linkage. New large models require type='geared_large'. Unknown tags and keys
    fail closed; constructors validate finite dimensions and usable branches.
    """
    if not isinstance(spec,Mapping):
        raise ValueError("gripper_geometry must be a mapping")
    values=dict(spec)
    kind=values.pop("type","parallel_linkage")
    if kind == "parallel_linkage":
        constructor=GripperGeometry
    elif kind == "geared_large":
        constructor=GearedJawGeometry
    else:
        raise ValueError("unknown gripper geometry type")
    allowed={field.name for field in fields(constructor)}
    unknown=set(values)-allowed
    if unknown:
        raise ValueError("unknown gripper geometry fields: "+", ".join(sorted(map(str,unknown))))
    return constructor(**values)
