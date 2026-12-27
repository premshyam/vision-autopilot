"""Check optical flow from a DVR recording against the gyro in the blackbox log of the same flight.

    uv run tools/flow_vs_gyro.py DVR.mp4 LOG.csv [LOG.csv ...]

Finds which log matches the video and the time offset between them, then reports per-axis agreement.
The offset only lines up two recordings; it is not a latency measurement.
"""
import csv
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot.flow import FlowTracker  # noqa: E402
from fpv_autopilot.frames import replay  # noqa: E402

FS = 30.0


def video_motion(path):
    cache = Path(__file__).resolve().parents[1] / "out" / (Path(path).stem + ".npz")
    if cache.exists():
        d = np.load(cache)
        return d["t"], d["m"], d["ms"]
    tracker = FlowTracker()
    t, m, ms = [], [], []
    for frame in replay(path, step=2):
        t0 = time.perf_counter()
        r = tracker.update(frame.image)
        ms.append((time.perf_counter() - t0) * 1e3)
        t.append(frame.t)
        m.append([r.dx, r.dy, r.rot, r.scale, r.inliers] if r else [np.nan] * 5)
    cache.parent.mkdir(exist_ok=True)
    t, m, ms = map(np.array, (t, m, ms))
    np.savez(cache, t=t, m=m, ms=ms)
    return t, m, ms


def gyro(path):
    with open(path) as f:
        rows = csv.reader(f)
        head = [h.strip() for h in next(rows)]
        cols = [head.index(c) for c in ("time (us)", "gyroADC[0]", "gyroADC[1]", "gyroADC[2]")]
        d = np.array([[float(r[c]) for c in cols] for r in rows if len(r) == len(head)])
    return (d[:, 0] - d[0, 0]) / 1e6, d[:, 1:]


def resample(t, x, grid):
    """Mean of x in each 1/FS bin, so the gyro is averaged over a frame just as the flow is."""
    idx = np.floor((t - grid[0]) * FS).astype(int)
    ok = (idx >= 0) & (idx < len(grid)) & np.isfinite(x)
    n = np.bincount(idx[ok], minlength=len(grid))
    s = np.bincount(idx[ok], weights=x[ok], minlength=len(grid))
    return np.where(n > 0, s / np.maximum(n, 1), np.nan)


def best_lag(v, g):
    """Normalised cross-correlation of video series v against gyro series g over all offsets."""
    v, g = np.nan_to_num(v), np.nan_to_num(g)
    n = len(v) + len(g)
    def xc(a, b):
        return np.fft.irfft(np.fft.rfft(a, n) * np.conj(np.fft.rfft(b, n)), n)
    c = xc(v, g)
    e = np.sqrt(np.maximum(xc(v * v, np.ones_like(g)) * xc(np.ones_like(v), g * g), 1e-9))
    overlap = np.round(xc(np.ones_like(v), np.ones_like(g)))
    c = np.where(overlap > 45 * FS, c / e, 0)
    k = int(np.argmax(np.abs(c)))
    return (k if k < len(v) else k - n), float(c[k])


def main():
    video, logs = sys.argv[1], sys.argv[2:]
    t, m, ms = video_motion(video)
    dt = np.median(np.diff(t))
    valid = np.isfinite(m[:, 0])
    print(f"{Path(video).name}: {len(t)} frames at {1 / dt:.1f} Hz, flow usable {valid.mean():.1%}, "
          f"median inliers {np.nanmedian(m[:, 4]):.0f}, cost {np.median(ms):.1f} ms (p95 {np.percentile(ms, 95):.1f})")
    vg = np.arange(t[0], t[-1], 1 / FS)
    vs = np.stack([resample(t, m[:, k] / dt, vg) for k in (0, 1, 2)], 1)
    vs = np.clip(vs, -np.nanpercentile(np.abs(vs), 99, axis=0), np.nanpercentile(np.abs(vs), 99, axis=0))
    best = None
    for log in logs:
        tg, w = gyro(log)
        gg = np.arange(0, tg[-1], 1 / FS)
        if len(gg) < 45 * FS:
            continue
        gs = np.stack([resample(tg, w[:, k], gg) for k in range(3)], 1)
        lag, c = best_lag(vs[:, 0], np.clip(gs[:, 2], -300, 300))
        print(f"  {Path(log).name}: yaw correlation {c:+.2f} at offset {lag / FS:+.1f}s")
        if best is None or abs(c) > abs(best[0]):
            best = (c, lag, gs, log)
    if best is None or abs(best[0]) < 0.85:
        sys.exit("no log matches this video (best correlation below 0.85)")
    _, lag, gs, log = best
    i0, i1 = max(0, lag), min(len(vs), lag + len(gs))
    v, g = vs[i0:i1], gs[i0 - lag:i1 - lag]
    print(f"matched {Path(log).name}, {(i1 - i0) / FS:.0f}s overlap")
    print("  image motion explained by the three gyro axes together (the camera is tilted, so they mix):")
    for name, a in (("sideways", v[:, 0]), ("vertical", v[:, 1]), ("rotation", np.degrees(v[:, 2]))):
        ok = np.isfinite(a) & np.isfinite(g).all(1) & (np.abs(g) < 300).all(1)
        half = np.flatnonzero(ok)
        train, test = half[: len(half) // 2], half[len(half) // 2:]
        design = np.column_stack([g, np.ones(len(g))])
        k = np.linalg.lstsq(design[train], a[train], rcond=None)[0]
        pred = design[test] @ k
        print(f"    {name}: r={np.corrcoef(pred, a[test])[0, 1]:+.2f} on the unseen half, "
              f"gains roll {k[0]:+.2f} pitch {k[1]:+.2f} yaw {k[2]:+.2f}, "
              f"left over {np.std(a[test] - pred):.1f} of {np.std(a[test]):.1f}")


if __name__ == "__main__":
    main()
