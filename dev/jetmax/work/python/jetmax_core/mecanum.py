"""Ideal holonomic X-roller kinematics; all public motion inputs use SI.

Canonical wheels are FL, FR, RL, RR and positive wheel speed drives forward.
Old board channels 1..4 are -FR, +RR, +FL, -RL. This is a source-code
mapping, not a measured encoder mapping. No transport is constructed here.
"""
from dataclasses import dataclass
import math
from typing import Protocol
from .validation import bounded, finite, integer, vector

WHEEL_NAMES = ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr")
LEGACY_CHANNELS = ((1, "wheel_fr", -1), (2, "wheel_rr", 1),
                   (3, "wheel_fl", 1), (4, "wheel_rl", -1))


@dataclass(frozen=True)
class MecanumGeometry:
    wheel_diameter: float = 0.0965
    wheelbase: float = 0.206
    track: float = 0.194
    pulses_per_revolution: int = 44 * 178
    command_period: float = 0.01

    def __post_init__(self):
        for name in ("wheel_diameter", "wheelbase", "track", "command_period"):
            bounded(getattr(self, name), 1e-9, 1e6, name)
        integer(self.pulses_per_revolution, 1, 2**31 - 1, "pulses_per_revolution")

    @property
    def radius(self):
        return self.wheel_diameter / 2

    @property
    def lever(self):
        return (self.wheelbase + self.track) / 2


@dataclass(frozen=True)
class BaseLimits:
    max_linear_speed: float = 0.30
    max_yaw_rate: float = 0.8
    max_wheel_speed: float = 10.0

    def __post_init__(self):
        for name in ("max_linear_speed", "max_yaw_rate", "max_wheel_speed"):
            bounded(getattr(self, name), 1e-9, 1e6, name)


class MecanumKinematics:
    def __init__(self, geometry=None):
        self.geometry = geometry or MecanumGeometry()

    def inverse(self, vx, vy, wz):
        """Body (+X forward,+Y left,+Z CCW) twist -> wheel rad/s."""
        vx, vy, wz = vector((vx, vy, wz), 3, "twist")
        r, k = self.geometry.radius, self.geometry.lever
        return vector(((vx-vy-k*wz)/r, (vx+vy+k*wz)/r,
                       (vx+vy-k*wz)/r, (vx-vy+k*wz)/r), 4, "wheels")

    def forward(self, wheels):
        """Wheel rad/s -> body twist; inputs are values, not claimed feedback."""
        fl, fr, rl, rr = vector(wheels, 4, "wheels")
        r, k = self.geometry.radius, self.geometry.lever
        return vector((r*(fl+fr+rl+rr)/4, r*(-fl+fr+rl-rr)/4,
                       r*(-fl+fr-rl+rr)/(4*k)), 3, "twist")

    def checked_inverse(self, vx, vy, wz, limits=None):
        limits = limits or BaseLimits()
        vx, vy, wz = vector((vx, vy, wz), 3, "twist")
        bounded(math.hypot(vx, vy), 0, limits.max_linear_speed, "linear speed")
        bounded(wz, -limits.max_yaw_rate, limits.max_yaw_rate, "yaw rate")
        wheels = self.inverse(vx, vy, wz)
        for speed in wheels:
            bounded(speed, -limits.max_wheel_speed, limits.max_wheel_speed, "wheel speed")
        return wheels

    def to_legacy_pulses(self, wheels):
        """Explicit truncation toward zero; reject byte overflow, never saturate."""
        fl, fr, rl, rr = vector(wheels, 4, "wheels")
        scale = self.geometry.pulses_per_revolution * self.geometry.command_period / (2*math.pi)
        values = tuple(int(finite(v*scale, "pulse rate")) for v in (-fr, rr, fl, -rl))
        for value in values:
            integer(value, -128, 127, "pulse/10ms")
        return values

    def from_legacy_pulses(self, pulses):
        values = tuple(pulses)
        if len(values) != 4:
            raise ValueError("four motor channels required")
        for value in values:
            integer(value, -128, 127, "pulse/10ms")
        m1, m2, m3, m4 = values
        scale = 2*math.pi / (self.geometry.pulses_per_revolution*self.geometry.command_period)
        return (m3*scale, -m1*scale, -m4*scale, m2*scale)

    @staticmethod
    def legacy_polar_to_twist(speed_mm_s, direction_deg, angular_deg_s):
        speed = bounded(speed_mm_s, 0, 1e6, "speed_mm_s") / 1000
        direction = math.radians(finite(direction_deg, "direction_deg"))
        return (speed*math.sin(direction), -speed*math.cos(direction),
                math.radians(finite(angular_deg_s, "angular_deg_s")))

    @staticmethod
    def twist_to_legacy_polar(vx, vy, wz):
        vx, vy, wz = vector((vx, vy, wz), 3, "twist")
        direction = math.degrees(math.atan2(vx, -vy)) % 360 if vx or vy else 0.0
        return (1000*math.hypot(vx, vy), direction, math.degrees(wz))


class MotorTransport(Protocol):
    def write_speeds(self, channel_values: tuple[int, int, int, int]) -> None: ...


@dataclass(frozen=True)
class BaseCommand:
    requested_twist: tuple[float, float, float]
    sent_pulses: tuple[int, int, int, int]
    effective_wheels: tuple[float, float, float, float]
    state_source: str = "command_cache_not_feedback"


class MecanumController:
    """Injected transport; cache changes only after the complete transport write."""
    def __init__(self, transport, kinematics=None, limits=None):
        self.transport = transport
        self.kinematics = kinematics or MecanumKinematics()
        self.limits = limits or BaseLimits()
        self.last_command = None

    def command(self, vx, vy, wz):
        wheels = self.kinematics.checked_inverse(vx, vy, wz, self.limits)
        pulses = self.kinematics.to_legacy_pulses(wheels)
        self.transport.write_speeds(pulses)
        self.last_command = BaseCommand((vx, vy, wz), pulses,
                                       self.kinematics.from_legacy_pulses(pulses))
        return self.last_command

    def reset_motors(self):
        # A full four-channel write avoids the old swapped (speed, motor_id) bug.
        return self.command(0.0, 0.0, 0.0)
