"""Hold position against what the camera sees, by leaning left/right and forward/back, and height by throttle. No I/O here.

Nothing on the quad measures height. HeightHold only keeps the picture from sliding up or down; it doesn't know how high it is.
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
    max_tilt: float = 10.0  # under the safety gate's 11
    max_trim: float = 6.0   # without a warm-up the quad's level has been 4 degrees off
    stale_s: float = 0.6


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


@dataclass(frozen=True)
class HeightGains:
    """Microseconds of throttle per unit of view motion. Chosen in a simulation made from the flight of 2026-12-29: 0.033 m/s2
    per microsecond, tilt data every 0.25 s, 0.27 s late. Higher gains swing at 1 m."""
    speed: float = 60.0
    position: float = 40.0
    trim: float = 6.0
    most: float = 45.0        # correction either way
    most_trim: float = 60.0   # on top, learned: the battery sags by about 10 us a minute


class HeightHold:
    """Throttle that keeps the height it was started at, around the throttle the pilot was hovering with."""

    def __init__(self, throttle: float, gains: HeightGains = HeightGains()):
        self.base, self.gains = throttle, gains
        self.offset = self.speed = self.trim = 0.0
        self._at: float | None = None

    def update(self, drift: Drift) -> None:
        if not math.isfinite(drift.vertical):
            return
        g, speed = self.gains, drift.vertical / FOCAL_PX  # rising slides the picture down, which is positive
        dt = drift.t - self._at if self._at is not None else 0.0
        if dt < 0:
            return
        self._at = drift.t
        self.offset += (speed + self.speed) / 2 * dt
        self.speed = speed
        if abs(g.speed * speed + g.position * self.offset) < g.most:
            self.trim = max(-g.most_trim, min(g.most_trim, self.trim - g.trim * self.offset * dt))

    def throttle(self) -> float:
        g = self.gains
        return self.base + self.trim + max(-g.most, min(g.most, -g.speed * self.speed - g.position * self.offset))


@dataclass(frozen=True)
class HeadingGains:
    """On 2026-12-30 the quad turned 0.17 degrees per second for each microsecond of yaw stick, 0.2 s after it."""
    per_degree: float = 3.0  # microseconds
    most: float = 40.0       # 7 degrees per second
    stale_s: float = 0.6     # without newer tilt data it stops turning


class HeadingHold:
    """Yaw stick that keeps the heading the quad reports. Its gyro drifts slowly, and so does the heading that is held."""

    def __init__(self, gains: HeadingGains = HeadingGains()):
        self.gains = gains
        self.target: float | None = None  # radians; None takes the next heading
        self._heading: tuple[float, float] | None = None

    def update(self, t: float, yaw: float) -> None:
        if math.isfinite(yaw):
            self._heading = t, yaw

    def yaw(self, now: float) -> float:
        g = self.gains
        if not self._heading or not 0 <= now - self._heading[0] <= g.stale_s:
            return 0.0
        if self.target is None:
            self.target = self._heading[1]
        off = math.degrees(math.remainder(self.target - self._heading[1], 2 * math.pi))
        return max(-g.most, min(g.most, g.per_degree * off))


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
