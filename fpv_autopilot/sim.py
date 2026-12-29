"""A hovering whoop facing a flat wall, seen only through delayed frames and 10 Hz telemetry.

Runs the real MotionEstimator, HoverController and SafetyGate. Height is assumed perfect, the wall is flat and always
trackable, and air is a simple drag plus gusts, so passing here is necessary for flight, not proof that it will fly.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .flow import Motion
from .hover import HoverController, tilt_for_stick
from .motion import ROTATION_GAIN, MotionEstimator
from .safety import MID, PITCH, ROLL, Health, Limits, SafetyGate

G, STEP = 9.81, 1 / 240


@dataclass(frozen=True)
class World:
    distance: float = 2.5
    video_delay: float = 0.10
    telemetry_delay: float = 0.06
    lag_error: float = 0.0     # how wrongly the two are lined up
    radio_delay: float = 0.04
    tilt_time: float = 0.05    # after a 40 ms pure delay: about 90 ms in all, as the blackbox shows
    level_error: float = 0.6   # degrees the quad's idea of level is wrong, both axes
    drag: float = 0.25
    gust: float = 0.15         # m/s2
    flow_noise: float = 0.05   # px per frame; gives the 1-3 px/s seen in recordings
    zoom_noise: float = 0.0005
    push: float = 0.0          # m/s sideways and forward at 12 s
    telemetry_every: float = 0.1
    stall: float = 0.0         # seconds without video, every stall_every seconds from 10 s on
    stall_every: float = 8.0


def run(world: World, controller: HoverController, seconds: float = 40.0, seed: int = 0,
        limits: Limits = Limits()):
    """Times and true positions (right, forward) in metres, and the gate's fault if there was one."""
    rng = np.random.default_rng(seed)
    est = MotionEstimator(attitude_lag=world.telemetry_delay - world.video_delay + world.lag_error)
    gate = SafetyGate(limits)
    pos, vel, gust, tilt = np.zeros(2), np.zeros(2), np.zeros(2), np.zeros(2)
    bias = np.radians([world.level_error, world.level_error])
    sticks: deque = deque([(0.0, np.zeros(2))])
    frames: deque = deque()
    samples: deque = deque()
    target, last_view, video_at, heard_at = np.zeros(2), None, None, None
    times, path = [], []
    for n in range(int(seconds / STEP)):
        t = n * STEP
        while sticks and sticks[0][0] <= t:
            target = sticks.popleft()[1]
        tilt += (target + bias - tilt) * STEP / world.tilt_time
        gust += -gust * STEP / 1.5 + world.gust * math.sqrt(2 * STEP / 1.5) * rng.standard_normal(2)
        if n == int(12 / STEP):
            vel += world.push
        vel += (G * np.tan(tilt) - world.drag * vel + gust) * STEP
        pos += vel * STEP
        yaw = 0.05 * math.sin(0.4 * t)
        stalled = t >= 10 and (t - 10) % world.stall_every < world.stall
        if n % 4 == 0 and not stalled:
            # integrated view: rotation, plus translation divided by distance as it happens
            distance = max(world.distance - pos[1], 0.2)
            view = (np.array([tilt[0], tilt[1], yaw]), pos.copy(), distance, t)
            if last_view:
                d = ROTATION_GAIN @ (view[0] - last_view[0])
                d[0] -= 100 * (view[1][0] - last_view[1][0]) / distance
                d[:2] += world.flow_noise * rng.standard_normal(2)
                scale = last_view[2] / distance * math.exp(world.zoom_noise * rng.standard_normal())
                # after a stall the first picture is too different from the last one to be tracked
                fresh = view[3] - last_view[3] < 0.05
                frames.append((t + world.video_delay, Motion(d[0], d[1], d[2], scale, 100, 100) if fresh else None))
            last_view = view
        if n % round(world.telemetry_every / STEP) == 0:
            seen = np.round(np.degrees([*(tilt - bias), yaw]), 1)
            samples.append((t + world.telemetry_delay, np.radians(seen)))
        while frames and frames[0][0] <= t:
            video_at, motion = frames.popleft()
            if drift := est.add_motion(video_at, motion):
                controller.update(drift)
        while samples and samples[0][0] <= t:
            heard_at, attitude = samples.popleft()
            if drift := est.add_attitude(heard_at, *attitude):
                controller.update(drift)
        if n % 5 == 0:
            command = controller.command(t, 1000 if t < 1 else 1250)
            ch = gate.step(t, t > 0.8, command, Health(video_at, controller.tracking_at, heard_at))
            tilts = np.radians([tilt_for_stick(ch[ROLL] - MID), tilt_for_stick(ch[PITCH] - MID)])
            sticks.append((t + world.radio_delay + 0.04, tilts))
        times.append(t)
        path.append(pos.copy())
    return np.array(times), np.array(path), gate.fault or (None if gate.armed else gate.refused)
