"""Hold position against what the camera sees, by leaning left/right and forward/back. No I/O here.

Throttle and yaw are not controlled: nothing on the quad measures height, so throttle is passed through.
"""
import math
from dataclasses import dataclass

from .motion import Drift
from .safety import Command

FOCAL_PX = 100.0  # image motion per radian at flow.SIZE, from motion.ROTATION_GAIN

# The quad's ANGLE mode, from its blackbox header: angle_limit 60, Actual rates, centre 70 and full 600 deg/s, no expo.
ANGLE_LIMIT_DEG, CENTRE_RATE, FULL_RATE = 60.0, 70.0, 600.0


def tilt_for_stick(us: float) -> float:
    """Steady tilt in degrees for a roll or pitch stick offset."""
    x = max(-1.0, min(1.0, us / 500))
    return ANGLE_LIMIT_DEG / FULL_RATE * (CENTRE_RATE * x + (FULL_RATE - CENTRE_RATE) * x * abs(x))


def stick_for_tilt(deg: float) -> float:
    """Inverse of tilt_for_stick."""
    c, d = CENTRE_RATE, FULL_RATE - CENTRE_RATE
    rate = min(abs(deg) / ANGLE_LIMIT_DEG, 1.0) * FULL_RATE
    return math.copysign(500 * (-c + math.sqrt(c * c + 4 * d * rate)) / (2 * d), deg)


@dataclass(frozen=True)
class Gains:
    """Degrees of tilt per unit of view motion. View motion is speed divided by distance to the scene, so the same gains
    act more strongly near a wall."""
    speed: float = 12.0
    position: float = 8.0
    trim: float = 0.3
    max_tilt: float = 6.0
    max_trim: float = 3.0
    stale_s: float = 0.35


class _Axis:
    def __init__(self, gains: Gains):
        self.gains = gains
        self.offset = self.speed = self.trim = 0.0

    def update(self, speed: float, dt: float) -> None:
        g = self.gains
        self.offset += (speed + self.speed) / 2 * dt
        self.speed = speed
        if abs(self.tilt()) < g.max_tilt:
            self.trim = max(-g.max_trim, min(g.max_trim, self.trim - g.trim * self.offset * dt))

    def tilt(self) -> float:
        g = self.gains
        return max(-g.max_tilt, min(g.max_tilt, self.trim - g.speed * self.speed - g.position * self.offset))


class HoverController:
    """Holds the place where it was last reset. right and forward say which axes it may move."""

    def __init__(self, gains: Gains = Gains(), right: bool = True, forward: bool = False):
        self.gains = gains
        self.use_right, self.use_forward = right, forward
        self.right, self.forward = _Axis(gains), _Axis(gains)
        self.tracking_at: float | None = None

    def reset(self) -> None:
        """Hold here from now on. Learned trim is kept."""
        for axis in (self.right, self.forward):
            axis.offset = axis.speed = 0.0
        self.tracking_at = None

    def update(self, drift: Drift) -> None:
        if not (math.isfinite(drift.sideways) and math.isfinite(drift.zoom)):
            return
        dt = drift.t - self.tracking_at if self.tracking_at is not None else 0.0
        if dt < 0:
            return
        if dt > self.gains.stale_s:
            self.reset()
            dt = 0.0
        self.tracking_at = drift.t
        # moving right slides the picture left; moving forward makes it grow
        self.right.update(-drift.sideways / FOCAL_PX, dt)
        self.forward.update(drift.zoom, dt)

    def command(self, now: float, throttle: float) -> Command:
        """Sticks for now. Without fresh tracking it only holds the learned trim; the safety gate decides when to stop."""
        fresh = self.tracking_at is not None and 0 <= now - self.tracking_at <= self.gains.stale_s
        roll, pitch = (stick_for_tilt(axis.tilt() if fresh else axis.trim) if used else 0.0
                       for axis, used in ((self.right, self.use_right), (self.forward, self.use_forward)))
        return Command(now, roll=roll, pitch=pitch, throttle=throttle)
