"""Assisted hover: the pilot flies, and a switch lends left/right to the hover controller. No I/O here.

The pilot always has throttle, yaw and forward/back. Anything unusual gives left/right back too, rather than cutting the
motors, because the pilot is flying and can see the quad. After that the switch has to go off and on again.
"""
from collections import deque
from dataclasses import dataclass, replace

from .flow import Motion
from .hover import FOCAL_PX, HoverController
from .motion import ATTITUDE_LAG, Drift, MotionEstimator
from .safety import Command

SWITCH = 5  # index of channel 6, the pilot's ANGLE switch. The relay keeps ANGLE on whatever it says
ON_US = 1700


@dataclass(frozen=True)
class Terms:
    """When the controller may have left/right, and when it has to give it back."""
    hold_s: float = 10.0
    video_s: float = 0.25     # stricter than the safety gate, because the pilot can take over at once
    tracking_s: float = 0.7   # tilt data comes every 0.25 s and is 0.1 s old
    steady_s: float = 2.0     # video without a gap before it may start
    speed: float = 0.4        # sideways speed / distance to the wall, per second
    stick_us: float = 60.0    # roll stick movement that takes control back
    flying_us: float = 1150.0


class Assist:
    def __init__(self, act: bool, terms: Terms = Terms(), attitude_lag: float = ATTITUDE_LAG):
        """act=False only watches: it works out and reports the same commands, but the pilot's sticks are always sent."""
        self.act, self.terms = act, terms
        self.active = False
        self.why = "switch was already on"  # why the pilot has left/right
        self.roll = 0.0          # what the controller wants, in microseconds from centre
        self.drift: Drift | None = None
        self._estimator = MotionEstimator(attitude_lag=attitude_lag)
        self._controller = HoverController()
        self._ready = False      # the switch has been seen off since the last hand-back
        self._since = self._stick = 0.0
        self._video: deque[float] = deque(maxlen=2)
        self._steady: float | None = None
        self._heard: float | None = None

    def motion(self, t: float, motion: Motion | None) -> None:
        """Flow from the previous picture to the one at t, or None if it couldn't be tracked."""
        if motion is None or not self._video or t - self._video[-1] > self.terms.video_s:
            self._steady = t
        if motion is not None or not self._video:
            self._video.append(t)
        self._took(self._estimator.add_motion(t, motion))

    def attitude(self, heard: float | None, values: dict | None) -> None:
        if values and heard is not None and heard != self._heard:
            self._heard = heard
            self._took(self._estimator.add_attitude(heard, values["roll"], values["pitch"], values["yaw"]))

    def _took(self, drift: Drift | None) -> None:
        if drift:
            self.drift = drift
            if self.active:
                self._controller.update(drift)

    def _obstacle(self, now: float, pilot: Command, armed: bool) -> str | None:
        """Why the controller can't have left/right now, whether or not it already does."""
        t = self.terms
        if not armed:
            return "not armed"
        if pilot.throttle < t.flying_us:
            return "throttle low"
        if not self._video or now - self._video[-1] > t.video_s:
            return "video lost"
        if self.drift is None or now - self.drift.t > t.tracking_s:
            return "tracking lost"
        return None

    def step(self, now: float, pilot: Command, switch: bool, armed: bool) -> Command:
        """The command to send: the pilot's, with roll replaced while the controller has it."""
        t, why = self.terms, self._obstacle(now, pilot, armed)
        if not switch:
            self._ready, why = True, why or "switch off"
        if self.active:
            if abs(pilot.roll - self._stick) > t.stick_us:
                why = "you moved the roll stick"
            elif now - self._since > t.hold_s:
                why = "time is up"
        elif switch and self._ready and not why:
            if self._steady is None or now - self._steady < t.steady_s:
                why = "video not steady yet"
            elif abs(self.drift.sideways) / FOCAL_PX > t.speed:
                why = "moving too fast"
            elif abs(pilot.roll) > t.stick_us:
                why = "centre the roll stick"
            else:
                # a new one: it must not have learned a lean from the pilot's own flying
                self._controller = HoverController()
                self._since, self._stick = now, pilot.roll
        elif switch and not self._ready:
            why = self.why
        if switch and why:
            self._ready = False
        self.active, self.why = not why, why or ""
        self.roll = self._controller.command(now, pilot.throttle).roll if self.active else 0.0
        return replace(pilot, roll=self.roll) if self.active and self.act else pilot
