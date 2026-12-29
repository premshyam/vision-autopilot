"""Image motion with the quad's own rotation removed, from optical flow and telemetry attitude. No I/O here.

Attitude arrives about 10 times a second and frames 60, so the work is done per attitude interval: the image motion
added up between two attitude samples, minus what the change in attitude explains. Nothing is extrapolated.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from .flow import Motion

# Image motion (dx px, dy px, rotation rad) per radian of roll, pitch and yaw, at flow.SIZE. Fitted on three flights of
# 2026-12-25 and 26 with tools/estimator_check.py; it depends on the lens and the camera angle. Signs are those of CRSF
# telemetry, where Betaflight counts yaw the opposite way to its blackbox (imu.c, imuUpdateEulerAngles).
ROTATION_GAIN = np.array([[-19.83, 6.44, -102.95],
                          [-4.06, -95.98, 5.65],
                          [-0.88, 0.03, 0.39]])

# Tilt data reaches the Mac this much later than the picture it belongs to. Measured on 2026-12-29 by tilting the quad by hand,
# with the Nomad's telemetry at 1:8 (it was 0.105 at 1:4);
# tools/shadow.py measures it again on every recording.
ATTITUDE_LAG = 0.14


@dataclass(frozen=True)
class Drift:
    """Motion not explained by rotation, over the interval ending at t. Sideways and vertical are pixels per second at
    flow.SIZE, not metres: the distance to what the camera sees is unknown. zoom is growth per second."""
    t: float
    sideways: float
    vertical: float
    zoom: float


class MotionEstimator:
    def __init__(self, gain: np.ndarray = ROTATION_GAIN, attitude_lag: float = 0.0, max_interval: float = 0.6):
        """attitude_lag: how much later than its frame an attitude sample arrives, in seconds."""
        self.gain = gain
        self.attitude_lag = attitude_lag
        self.max_interval = max_interval
        self._sum = np.zeros(4)
        self._gaps = 0
        self._path: deque[tuple[float, np.ndarray, int]] = deque(maxlen=120)
        self._waiting: deque[tuple[float, np.ndarray]] = deque(maxlen=20)
        self._last: tuple[float, np.ndarray, np.ndarray, int] | None = None

    def add_motion(self, t: float, motion: Motion | None) -> Drift | None:
        """Motion from the previous frame to the frame at t, or None if it couldn't be measured."""
        if self._path and t <= self._path[-1][0]:
            return None
        if motion is None:
            self._gaps += 1
        else:
            self._sum = self._sum + (motion.dx, motion.dy, motion.rot, math.log(motion.scale))
        self._path.append((t, self._sum, self._gaps))
        return self._update()

    def add_attitude(self, t: float, roll: float, pitch: float, yaw: float) -> Drift | None:
        """An attitude sample as crsf.decode gives it (radians), with its arrival time on the frames' clock."""
        self._waiting.append((t - self.attitude_lag, np.array((roll, pitch, yaw))))
        return self._update()

    def _update(self) -> Drift | None:
        """Handle every attitude sample that frames have caught up with; return the newest result."""
        drift = None
        while self._waiting and self._path and self._waiting[0][0] <= self._path[-1][0]:
            t, attitude = self._waiting.popleft()
            if (at := self._at(t)) is None:
                self._last = None
                continue
            total, gaps = at
            last, self._last = self._last, (t, attitude, total, gaps)
            if last is None or gaps != last[3] or not 0 < t - last[0] <= self.max_interval:
                continue
            turned = (attitude - last[1] + np.pi) % (2 * np.pi) - np.pi
            moved = total - last[2]
            moved[:3] -= self.gain @ turned
            sideways, vertical, _, zoom = moved / (t - last[0])
            drift = Drift(t, float(sideways), float(vertical), float(zoom))
        return drift

    def _at(self, t: float) -> tuple[np.ndarray, int] | None:
        """Added-up motion at time t, between the frames on either side."""
        for (t0, a, _), (t1, b, gaps) in zip(self._path, list(self._path)[1:]):
            if t0 <= t <= t1:
                return a + (b - a) * (t - t0) / (t1 - t0), gaps
        return None
