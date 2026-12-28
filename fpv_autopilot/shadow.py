"""Shadow mode: replays a relay recording through the motion estimator and hover controller. Nothing here can transmit.

Pictures, tilt data and sticks are handled in the order they reached the Mac, so the controller knows no more than it
would have known live. The pilot flies, so the controller's own corrections never act: it starts a new hold every
HOLD_S, or its idea of the position would run away.
"""
import json
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import crsf
from .flow import Motion
from .hover import FOCAL_PX, HoverController, tilt_for_stick
from .motion import ATTITUDE_LAG, MotionEstimator
from .safety import MID, Limits

HOLD_S = 5.0
SAME_S = 0.15  # telemetry repeats the last attitude with every other message; after this long a repeat is a real sample
FLYING_US = 1150
WINDOW_S, REACTION_S = 1.0, 0.15


@dataclass
class Recording:
    """Everything is in seconds since the relay started."""
    attitude: np.ndarray  # time, roll, pitch, yaw
    sticks: np.ndarray    # time, roll, pitch, throttle, yaw in microseconds
    armed: np.ndarray     # time, 0 or 1

    def flying(self, t: np.ndarray) -> np.ndarray:
        """Whether the quad was armed with the throttle up. By eye it may still have been on the ground."""
        if not len(self.armed) or not len(self.sticks):
            return np.zeros(len(t), bool)
        on = self.armed[np.clip(np.searchsorted(self.armed[:, 0], t, "right") - 1, 0, None), 1] > 0
        return on & (t >= self.armed[0, 0]) & (np.interp(t, self.sticks[:, 0], self.sticks[:, 3]) > FLYING_US)


def load(path: Path) -> tuple[Recording, float]:
    """The recording, and the clock time that its zero stands for."""
    attitude, sticks, armed, zero = [], [], [], None
    for line in path.read_text().splitlines():
        try:
            e = json.loads(line)
        except json.JSONDecodeError:
            break  # the relay was killed while writing its last line
        zero = e["t"] if zero is None else zero
        if e["event"] == "sticks":
            sticks.append((e["read"] - zero, *e["ch"][:4]))
        elif e["event"] == "status":
            status = e["status"]
            if not armed or armed[-1][1] != status["armed"]:
                armed.append((e["t"] - zero, status["armed"]))
            if a := status["telemetry"].get(str(crsf.ATTITUDE)):
                t, now = status["quad_seen"] - zero, (a["roll"], a["pitch"], a["yaw"])
                if not attitude or now != attitude[-1][1:] or t - attitude[-1][0] >= SAME_S:
                    attitude.append((t, *now))
    if zero is None:
        raise ValueError(f"{path.name} is empty")
    return Recording(np.array(attitude, float).reshape(-1, 4), np.array(sticks, float).reshape(-1, 5),
                     np.array(armed, float).reshape(-1, 2)), zero


@dataclass
class Result:
    t: np.ndarray
    drift: np.ndarray    # sideways, vertical, zoom, with rotation removed
    raw: np.ndarray      # the same with rotation left in
    command: np.ndarray  # roll and pitch the autopilot would have sent, in microseconds from centre
    pilot: np.ndarray    # what the pilot sent at that moment


def replay(rec: Recording, times: np.ndarray, motions: Sequence[Motion | None], lag: float = ATTITUDE_LAG) -> Result:
    turned, plain = MotionEstimator(attitude_lag=lag), MotionEstimator(np.zeros((3, 3)), attitude_lag=lag)
    controller, held = HoverController(forward=True), -np.inf
    events = sorted([(t, 0, i) for i, t in enumerate(times)] + [(t, 1, i) for i, t in enumerate(rec.attitude[:, 0])])
    rows = []
    for t, kind, i in events:
        if kind:
            drift, raw = (e.add_attitude(t, *rec.attitude[i, 1:]) for e in (turned, plain))
        else:
            drift, raw = (e.add_motion(t, motions[i]) for e in (turned, plain))
        if not drift:
            continue
        if t - held >= HOLD_S:
            controller.reset()
            held = t
        controller.update(drift)
        # the drift is as old as its tilt data; the sticks to compare with are the ones of the moment it became known
        c = controller.command(drift.t, 0)
        rows.append((t, drift.sideways, drift.vertical, drift.zoom, raw.sideways, raw.vertical, raw.zoom, c.roll, c.pitch))
    r = np.array(rows).reshape(-1, 9)
    pilot = np.zeros((len(r), 2))
    if len(rec.sticks):
        pilot = np.stack([np.interp(r[:, 0], rec.sticks[:, 0], rec.sticks[:, k]) - MID for k in (1, 2)], 1)
    return Result(r[:, 0], r[:, 1:4], r[:, 4:7], r[:, 7:9], pilot)


def outages(times: np.ndarray, good: np.ndarray, limits: Limits = Limits()) -> tuple[list, list]:
    """(start, length) of every gap in the video, and in the tracking, that would have made the safety gate cut the motors."""
    def gaps(t, longest):
        d = np.diff(t)
        return [(float(t[i]), float(d[i])) for i in np.flatnonzero(d > longest)]
    return gaps(times, limits.video_s), gaps(times[good], limits.tracking_s)


def measure_lag(rec: Recording, times: np.ndarray, motions: Sequence[Motion | None]) -> tuple[float, float] | None:
    """How much later tilt data arrives than its picture, and how well the two then agree (R2, 1 is perfect). None if the
    quad didn't rotate enough to tell."""
    bad = np.array([m is None for m in motions])
    path = np.cumsum([(m.dx, m.dy, m.rot * FOCAL_PX) if m else (0, 0, 0) for m in motions], 0)
    gaps = np.cumsum(bad | (np.diff(times, prepend=times[0]) > 0.05))
    t, turn = rec.attitude[:, 0], np.unwrap(rec.attitude[:, 1:], axis=0)
    dt = np.diff(t)
    use = (dt > 0.03) & (dt < 0.3) & (t[1:] - 0.3 > times[0]) & (t[1:] + 0.1 < times[-1])
    if use.sum() < 50:
        return None
    x = np.diff(turn, axis=0) / dt[:, None]
    if np.sqrt((x[use] ** 2).sum(1).mean()) < 0.3:
        return None
    best = (0.0, -np.inf)
    for lag in np.arange(0, 0.3, 0.005):
        y = np.diff(np.stack([np.interp(t - lag, times, p) for p in path.T], 1), axis=0) / dt[:, None]
        ok = use & (np.diff(np.interp(t - lag, times, gaps)) == 0)
        if ok.sum() < 50:
            continue
        left = y[ok] - x[ok] @ np.linalg.lstsq(x[ok], y[ok], rcond=None)[0]
        fit = 1 - (left ** 2).sum() / ((y[ok] - y[ok].mean(0)) ** 2).sum()
        best = max(best, (float(lag), float(fit)), key=lambda b: b[1])
    return best if np.isfinite(best[1]) else None


def response(rec: Recording, result: Result, axis: int) -> tuple[float, int] | None:
    """Does the estimated speed rise in the direction the pilot leans? Axis 0 is right, 1 is forward.

    The controller leans against the estimated speed, so it corrects the right way only if this is positive. Returns the
    correlation between lean and change of speed over WINDOW_S while flying, and the number of windows. Windows are long
    because rotation that wasn't fully removed looks like short bursts of speed.
    """
    speed = -result.drift[:, 0] / FOCAL_PX if axis == 0 else result.drift[:, 2]
    rows = []
    if not len(result.t) or not len(rec.sticks):
        return None
    for start in np.arange(result.t[0], result.t[-1] - WINDOW_S, WINDOW_S):
        inside = (result.t >= start) & (result.t < start + WINDOW_S)
        stick = (rec.sticks[:, 0] >= start - REACTION_S) & (rec.sticks[:, 0] < start + WINDOW_S - REACTION_S)
        if inside.sum() < 6 or stick.sum() < 10 or not rec.flying(result.t[inside]).all():
            continue
        v, n = speed[inside], inside.sum() // 3
        lean = np.mean([tilt_for_stick(us - MID) for us in rec.sticks[stick, 1 + axis]])
        rows.append((lean, v[-n:].mean() - v[:n].mean(), v.mean()))
    if len(rows) < 15:
        return None
    lean, change, mean = np.array(rows).T
    other = np.stack([np.ones(len(rows)), mean], 1)  # a wrong level and air drag
    a, b = (y - other @ np.linalg.lstsq(other, y, rcond=None)[0] for y in (lean, change))
    size = np.sqrt((a @ a) * (b @ b))
    return (float(a @ b / size), len(rows)) if size > 0 else None
