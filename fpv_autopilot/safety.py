"""Safety gate: the only place channel values for the radio may come from. No I/O and no clock here.

Every step returns 16 valid channels, disarmed unless everything is healthy. A fault while armed cuts the motors and
stays latched until reset. The gate can't act while the program is dead or frozen: then nothing is sent, and stopping
the motors is up to the receiver's failsafe.
"""
import math
from dataclasses import dataclass

MIN, MID, MAX = 1000, 1500, 2000
ROLL, PITCH, THROTTLE, YAW = range(4)
ANGLE, TURTLE, ARM = 5, 8, 9  # AUX2, AUX5, AUX6 in meteor75_20261225_164245.txt


@dataclass(frozen=True)
class Limits:
    tilt_us: float = 200
    yaw_us: float = 100
    throttle_us: float = 1400
    arm_throttle_us: float = 1010
    video_s: float = 0.25
    tracking_s: float = 0.5
    telemetry_s: float = 1.0
    command_s: float = 0.1
    step_s: float = 0.1


@dataclass(frozen=True)
class Command:
    """Requested sticks: roll, pitch and yaw as microseconds from centre, throttle as absolute microseconds."""
    t: float
    roll: float = 0
    pitch: float = 0
    throttle: float = MIN
    yaw: float = 0


@dataclass(frozen=True)
class Health:
    """When each input was last good, on the same clock as now. None means never.

    video is the last frame whose picture changed, so a frozen feed counts as lost.
    """
    video: float | None = None
    tracking: float | None = None
    telemetry: float | None = None


def _clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


class SafetyGate:
    def __init__(self, limits: Limits = Limits()):
        self.limits = limits
        self.armed = False
        self.fault: str | None = None
        self.refused: str | None = None
        self._released = False
        self._last: float | None = None

    def kill(self, reason: str = "kill key") -> None:
        self.armed = False
        self.fault = self.fault or reason

    def reset(self) -> None:
        """Clear a latched fault. The arm switch must then be seen off before it can arm again."""
        self.armed = self._released = False
        self.fault = self.refused = self._last = None

    def step(self, now: float, arm: bool | None, command: Command | None, health: Health) -> list[float]:
        """arm is the pilot's switch. None means unknown: it disarms, but doesn't count as having seen the switch off."""
        problem = self._problem(now, command, health)
        self._last = now
        if arm is None:
            self.armed = self._released = False
        elif not arm:
            self.armed, self._released, self.refused = False, True, None
        elif self.armed:
            if problem:
                self.kill(problem)
        elif self._released and not self.fault:
            self._released = False
            if not problem and command.throttle > self.limits.arm_throttle_us:
                problem = "throttle not low"
            self.armed, self.refused = not problem, problem
        if self.fault:
            self.armed = False
        return self._channels(command if self.armed else None)

    def _problem(self, now: float, command: Command | None, health: Health) -> str | None:
        lim = self.limits
        if not math.isfinite(now):
            return "bad clock"
        if self._last is not None and not 0 <= now - self._last <= lim.step_s:
            return "control loop stalled"
        if command is None:
            return "no command"
        if not all(map(math.isfinite, (command.roll, command.pitch, command.throttle, command.yaw))):
            return "command is not a number"
        for name, t, limit in (("command", command.t, lim.command_s), ("video", health.video, lim.video_s),
                               ("tracking", health.tracking, lim.tracking_s),
                               ("telemetry", health.telemetry, lim.telemetry_s)):
            if t is None or not 0 <= now - t <= limit:
                return f"{name} lost"
        return None

    def _channels(self, command: Command | None) -> list[float]:
        ch = [MID, MID, MIN, MID] + [MIN] * 12
        ch[ANGLE] = MAX
        if command:
            lim = self.limits
            ch[ROLL] = MID + _clamp(command.roll, -lim.tilt_us, lim.tilt_us)
            ch[PITCH] = MID + _clamp(command.pitch, -lim.tilt_us, lim.tilt_us)
            ch[YAW] = MID + _clamp(command.yaw, -lim.yaw_us, lim.yaw_us)
            ch[THROTTLE] = _clamp(command.throttle, MIN, lim.throttle_us)
            ch[ARM] = MAX
        return ch
