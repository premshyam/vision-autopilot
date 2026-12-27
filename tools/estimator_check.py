"""Check the motion estimator on recorded flights, using attitude sampled at 10 Hz as telemetry sends it.

    uv run tools/estimator_check.py VIDEO.mp4 LOG.csv [VIDEO.mp4 LOG.csv ...]

The rotation gain is fitted on all flights but one and tested on that one. Removing rotation should leave less image
motion, most clearly for quick movements; what is left includes the quad really moving. Prints the gain for motion.py.
"""
import csv
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from flow_vs_gyro import FS, resample, video_motion  # noqa: E402

from fpv_autopilot.flow import Motion  # noqa: E402
from fpv_autopilot.motion import MotionEstimator  # noqa: E402

TELEMETRY_HZ = 10
AXES = ("sideways", "vertical", "rotation")


def attitude(path):
    """Log time, and roll, pitch and yaw with the signs telemetry uses: yaw is the reverse of the logged quaternion's."""
    with open(path) as f:
        rows = csv.reader(f)
        head = [h.strip() for h in next(rows)]
        cols = [head.index(c) for c in ("time (us)", *(f"imuQuaternion[{i}]" for i in range(3)))]
        d = np.array([[float(r[c]) for c in cols] for r in rows if len(r) == len(head)])
    x, y, z = d[:, 1:].T / 32767
    w = np.sqrt(np.clip(1 - x * x - y * y - z * z, 0, 1))
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    yaw = -np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return (d[:, 0] - d[0, 0]) / 1e6, np.stack([roll, pitch, yaw], 1)


def quick(x, n):
    """x without anything slower than about n samples."""
    return x - np.stack([np.convolve(c, np.ones(n) / n, "same") for c in x.T], 1)


def offset(t, m, tg, att):
    """Seconds to add to log time to get video time, from quick motion on all three axes together."""
    grid = np.arange(t[0], t[-1], 1 / FS)
    v = quick(np.nan_to_num(np.stack([resample(t, m[:, k], grid) for k in range(3)], 1)), 31)
    log = np.arange(0, tg[-1], 1 / FS)
    g = quick(np.diff(np.stack([np.interp(log, tg, a) for a in att.T], 1), axis=0) * FS, 31)
    score = np.zeros(1)
    for a, b in ((0, 2), (1, 1), (2, 0)):
        p, q = (np.clip(s, *np.percentile(s, [0.5, 99.5])) for s in (v[:, a], g[:, b]))
        c = np.correlate(p, q, "full") / np.sqrt((p @ p) * (q @ q))
        score = score + np.abs(c)
    best = int(np.argmax(score))
    away = np.abs(np.arange(len(score)) - best) > FS / 2
    if score[best] < 1.5 * score[away].max():
        sys.exit("can't line up a video with its log")
    return grid[0] + (best - (len(g) - 1)) / FS


def intervals(t, m, tg, att, shift, gain, lag_error=0.0):
    """Run the estimator as it would run live. Returns image motion and attitude change per second, and the result."""
    est = MotionEstimator(gain)
    ts = np.arange(tg[0] + 15, tg[-1] - 5, 1 / TELEMETRY_HZ)
    samples = np.stack([np.interp(ts, tg, a) for a in att.T], 1)
    events = sorted([(x, 0, i) for i, x in enumerate(t)] + [(x + shift + lag_error, 1, i) for i, x in enumerate(ts)])
    out = []
    for when, kind, i in events:
        if kind:
            drift = est.add_attitude(when, *samples[i])
        else:
            drift = est.add_motion(when, None if np.isnan(m[i, 0]) else Motion(*m[i, :4], 0, 0))
        if drift:
            out.append((drift.t, drift.sideways, drift.vertical))
    return np.array(out)


def main():
    if len(sys.argv) < 5 or len(sys.argv) % 2 == 0:
        sys.exit(__doc__)
    flights = []
    for video, log in zip(sys.argv[1::2], sys.argv[2::2]):
        t, m, _ = video_motion(video)
        tg, att = attitude(log)
        shift = offset(t, m, tg, att)
        print(f"{Path(log).name}: video is {shift:+.2f} s from the log")
        total = np.vstack([np.zeros(3), np.nancumsum(m[:, :3], axis=0)])[1:]
        ts = np.arange(15, tg[-1] - 5, 1 / TELEMETRY_HZ)
        ts = ts[(ts + shift > t[0]) & (ts + shift < t[-1])]
        x = np.diff(np.stack([np.interp(ts, tg, a) for a in att.T], 1), axis=0) * TELEMETRY_HZ
        y = np.diff(np.stack([np.interp(ts + shift, t, a) for a in total.T], 1), axis=0) * TELEMETRY_HZ
        steady = (np.abs(x) < 5).all(1)
        flights.append((quick(x, 11)[steady], quick(y, 11)[steady], (t, m, tg, att, shift), Path(log).name))

    def fit(chosen):
        x, y = (np.concatenate([f[k] for f in chosen]) for k in (0, 1))
        return np.linalg.lstsq(x, y, rcond=None)[0].T

    for f in flights:
        gain = fit([g for g in flights if g is not f])
        print(f"{f[3]}, gain from the other flights: image motion left after removing rotation")
        raw = intervals(*f[2], np.zeros((3, 3)))
        for label, error in (("aligned", 0.0), ("50 ms off", 0.05), ("100 ms off", 0.1)):
            est = intervals(*f[2], gain, error)
            base = raw if not error else intervals(*f[2], np.zeros((3, 3)), error)
            parts = []
            for k in (1, 2):
                a, b = est[:, k:k + 1], base[:, k:k + 1]
                parts.append(f"{AXES[k - 1]} {a.std() / b.std():.0%} (quick {quick(a, 11).std() / quick(b, 11).std():.0%})")
            print(f"  attitude {label}: " + ", ".join(parts) + f", {len(est)} results")
    print("gain from all flights, rows sideways, vertical, rotation; columns roll, pitch, yaw:")
    print(np.array2string(fit(flights), precision=2, suppress_small=True, separator=", "))


if __name__ == "__main__":
    main()
