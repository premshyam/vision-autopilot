"""Assisted hover: the pilot flies, and a switch lends left/right, or that and forward/back, to the hover controller. No I/O.

With heading hold it also keeps the quad from turning, and the yaw stick still turns it. The pilot has throttle unless that is lent too. Anything unusual gives the rest back too, rather than cutting the motors, because
the pilot is flying and can see the quad. After that the switch has to go off and on again.
"""
import math
from collections import deque
from dataclasses import dataclass, replace

from .flow import Motion
from .hover import FOCAL_PX, Gains, HeadingHold, HeightHold, HoverController, tilt_for_stick
from .motion import ATTITUDE_LAG, Drift, MotionEstimator
from .safety import Command

SWITCH = 5  # index of channel 6, the pilot's ANGLE switch. The relay keeps ANGLE on whatever it says
ON_US = 1700


@dataclass(frozen=True)
class Terms:
    """When the controller may take over, and when it has to give back."""
    video_s: float = 0.5      # stricter than the safety gate. Play RX's stalls last 0.3 s, and ended a good hold at 0.25
    tracking_s: float = 0.95  # tilt data comes every 0.25 s and is 0.1 s old, and a stall spoils two of them
    agree: float = 0.57       # share of tracked points that move together, averaged over agree_s. 0.61 or more in flight; about
    agree_s: float = 0.33     # 0.5 with a hand over the lens, which was once taken for real movement for 2.7 s
    steady_s: float = 2.0     # video without a gap before it may start
    speed: float = 0.4        # sideways speed / distance to the wall, per second
    closing: float = 0.2      # the same towards or away from the wall
    strayed: float = 0.35     # how far from where it started, / distance to the wall
    climbed: float = 0.5      # the same up or down
    centred_us: float = 150.0 # roll stick at the start: the lean a cold gyro needs, not a manoeuvre
    stick_us: float = 60.0    # stick movement that takes control back; letting go of the stick doesn't
    turn_us: float = 20.0     # yaw stick beyond this turns the quad. It rests within 3, and that alone turned it 0.3 degrees a second
    settle_s: float = 0.8     # after a turn, before the new heading is held
    level_s: float = 2.0      # the pilot's average stick over this long is taken as level
    flying_us: float = 1150.0


class Assist:
    def __init__(self, act: bool, terms: Terms = Terms(), attitude_lag: float = ATTITUDE_LAG, forward: bool = False,
                 height: bool = False, heading: bool = False):
        """act=False only watches: it works out and reports the same commands, but the pilot's sticks are always sent.
        forward=True takes forward/back as well as left/right, height=True takes throttle too, and heading=True
        holds the heading whenever the yaw stick is centred."""
        self.act, self.terms, self.forward, self.height, self.heading = act, terms, forward, height, heading
        self.active = False
        self.why = "switch was already on"  # why the pilot has control
        self.throttle: float | None = None
        self.yaw: float | None = None  # None while the pilot turns it
        self.roll = self.pitch = 0.0  # what the controller wants, in microseconds from centre
        self.drift: Drift | None = None
        self._estimator = MotionEstimator(attitude_lag=attitude_lag)
        self._controller = HoverController(forward=forward)
        self._height = HeightHold(0.0)
        self._heading = HeadingHold()
        self._turned = -math.inf
        self._ready = False      # the switch has been seen off since the last hand-back
        self._start = (0.0, 0.0, 0.0)
        self._sticks: deque[tuple[float, float, float, float]] = deque()
        self._video: deque[float] = deque(maxlen=2)
        self._agree: deque[tuple[float, float]] = deque()
        self._steady: float | None = None
        self._heard: float | None = None

    def motion(self, t: float, motion: Motion | None) -> None:
        """Flow from the previous picture to the one at t, or None if it couldn't be tracked."""
        if motion is None or not self._video or t - self._video[-1] > self.terms.video_s:
            self._steady = t
        if motion is not None or not self._video:
            self._video.append(t)
        if motion is not None:
            self._agree.append((t, motion.inliers / motion.tracked))
            while t - self._agree[0][0] > self.terms.agree_s:
                self._agree.popleft()
        self._took(self._estimator.add_motion(t, motion))

    def attitude(self, heard: float | None, values: dict | None) -> None:
        if values and heard is not None and heard != self._heard:
            self._heard = heard
            self._heading.update(heard, values["yaw"])
            self._took(self._estimator.add_attitude(heard, values["roll"], values["pitch"], values["yaw"]))

    def _took(self, drift: Drift | None) -> None:
        if drift:
            self.drift = drift
            if self.active:
                self._controller.update(drift)
                self._height.update(drift)

    def _obstacle(self, now: float, pilot: Command, armed: bool) -> str | None:
        """Why the controller can't have control now, whether or not it already does."""
        t = self.terms
        if not armed:
            return "not armed"
        if pilot.throttle < t.flying_us:
            return "throttle low"
        if not self._video or now - self._video[-1] > t.video_s:
            return "video lost"
        if self.drift is None or now - self.drift.t > t.tracking_s:
            return "tracking lost"
        if sum(share for _, share in self._agree) < t.agree * len(self._agree):
            return "picture unclear"
        return None

    def step(self, now: float, pilot: Command, switch: bool, armed: bool) -> Command:
        """The command to send: the pilot's, with roll, and pitch if asked for, replaced while the controller has them."""
        self._sticks.append((now, pilot.roll, pilot.pitch, pilot.throttle))
        while now - self._sticks[0][0] > self.terms.level_s:
            self._sticks.popleft()
        t, why = self.terms, self._obstacle(now, pilot, armed)
        if not switch:
            self._ready, why = True, why or "switch off"
        if self.active:
            if self._moved(pilot.roll, self._start[0]):
                why = "you moved the roll stick"
            elif self.forward and self._moved(pilot.pitch, self._start[1]):
                why = "you moved the pitch stick"
            elif self.height and abs(pilot.throttle - self._start[2]) > t.stick_us:
                why = "you moved the throttle"
            elif self.height and abs(self._height.offset) > t.climbed:
                why = "it climbed or sank too far"
            elif max(abs(self._controller.right.offset), abs(self._controller.forward.offset) * self.forward) > t.strayed:
                why = "it strayed too far"
        elif switch and self._ready and not why:
            if self._steady is None or now - self._steady < t.steady_s:
                why = "video not steady yet"
            elif abs(self.drift.sideways) / FOCAL_PX > t.speed:
                why = "moving too fast"
            elif (self.forward and abs(self.drift.zoom) > t.closing) or (
                    self.height and abs(self.drift.vertical) / FOCAL_PX > t.closing):
                why = "moving too fast"
            elif abs(pilot.roll) > t.centred_us:
                why = "centre the roll stick"
            else:
                # a new one: it must not have learned a lean from anything that happened before
                self._controller = HoverController(forward=self.forward)
                if self.forward:
                    self._controller.right.trim, self._controller.forward.trim = self._level()
                self._height = HeightHold(self._mean(3))
                self._heading.target = None
                self._start = pilot.roll, pilot.pitch, pilot.throttle
        elif switch and not self._ready:
            why = self.why
        if switch and why:
            self._ready = False
        self.active, self.why = not why, why or ""
        self.roll, self.pitch, self.throttle, self.yaw = 0.0, 0.0, None, None
        if self.active:
            if self.height:
                self.throttle = max(t.flying_us, self._height.throttle())
            if self.heading:
                self.yaw = self._turn(now, pilot.yaw)
            wanted = self._controller.command(now, pilot.throttle)
            self.roll, self.pitch = wanted.roll, wanted.pitch
            if self.act:
                return replace(pilot, roll=self.roll, pitch=self.pitch if self.forward else pilot.pitch,
                               throttle=self.throttle if self.height else pilot.throttle,
                               yaw=pilot.yaw if self.yaw is None else self.yaw)
        return pilot

    def _turn(self, now: float, stick: float) -> float | None:
        """The yaw stick that holds the heading, or None while the pilot is turning."""
        if abs(stick) > self.terms.turn_us:
            self._turned = now
            return None
        if now - self._turned < self.terms.settle_s:
            self._heading.target = None
            return 0.0
        return self._heading.yaw(now)

    @property
    def strayed(self) -> tuple[tuple[str, float, float], ...]:
        """How far it has moved on each axis it holds, as a share of the distance ahead, and how far it may."""
        t = self.terms
        axes = (("right", self._controller.right.offset, t.strayed, True),
                ("forward", self._controller.forward.offset, t.strayed, self.forward),
                ("up", self._height.offset, t.climbed, self.height))
        return tuple(axis for *axis, held in axes if held)

    def _moved(self, stick: float, start: float) -> bool:
        return abs(stick - start) > self.terms.stick_us and abs(stick) > self.terms.stick_us

    def _level(self) -> list[float]:
        """Roll and pitch in degrees that the pilot needed to stay still: the quad's own idea of level is a bit off."""
        most = Gains().max_trim
        return [max(-most, min(most, tilt_for_stick(self._mean(k)))) for k in (1, 2)]

    def _mean(self, k: int) -> float:
        return sum(s[k] for s in self._sticks) / len(self._sticks)
