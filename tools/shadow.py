"""Shadow mode: what would the autopilot have done during a recorded relay run? Only reads files; it can't transmit.

    uv run tools/shadow.py                                # the newest run recorded with relay.py --video
    uv run tools/shadow.py out/flights/relay_X.jsonl

Reports video and tracking losses that would have cut the motors, the delay of the tilt data, how much rotation is removed,
and, for a flight, whether the corrections point the right way. Writes every correction to out/shadow/ as CSV.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot import frames, shadow  # noqa: E402
from fpv_autopilot.flow import FlowTracker, Motion  # noqa: E402
from fpv_autopilot.motion import ATTITUDE_LAG  # noqa: E402

OUT = Path(__file__).resolve().parents[1] / "out"


def flow(video: Path, count: int) -> list[Motion | None]:
    """Optical flow of every picture. Kept in out/shadow/, because it takes a while."""
    cache = OUT / "shadow" / f"{video.stem}.npy"
    if cache.exists() and cache.stat().st_mtime > video.stat().st_mtime:
        rows = np.load(cache)
    else:
        tracker, rows = FlowTracker(), []
        for frame in frames.replay(video):
            m = tracker.update(frame.image)
            rows.append((m.dx, m.dy, m.rot, m.scale, m.inliers, m.tracked) if m else (np.nan,) * 6)
        rows = np.array(rows).reshape(-1, 6)
        cache.parent.mkdir(parents=True, exist_ok=True)
        np.save(cache, rows)
    return [None if np.isnan(r[0]) else Motion(*r) for r in rows[:count]]


def main():
    found = sorted(p for p in (OUT / "flights").glob("relay_*.jsonl") if p.with_suffix(".mkv").exists())
    if len(sys.argv) < 2 and not found:
        sys.exit("no relay run with video in out/flights/: record one with relay.py --video")
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else found[-1]
    if not path.with_suffix(".mkv").exists():
        sys.exit(f"{path.name} has no video")
    rec, zero = shadow.load(path)
    times = np.array([float(x) for x in path.with_suffix(".times").read_text().split()]) - zero
    motions = flow(path.with_suffix(".mkv"), len(times))
    times = times[:len(motions)]
    if len(times) < 2 or not len(rec.attitude):
        sys.exit(f"{path.name} has no video or no tilt data to work with")
    good = np.array([m is not None for m in motions])
    during = times >= rec.attitude[0, 0]
    video, tracking = shadow.outages(times[during], good[during])
    result = shadow.replay(rec, times, motions)
    flying = rec.flying(result.t)
    print(f"{path.name}: {times[-1] - times[0]:.0f} s of video, {good.mean():.1%} trackable, {len(result.t)} corrections, "
          f"{flying.sum()} of them while flying")

    for name, gaps in (("video", video), ("tracking", tracking)):
        text = ", ".join(f"{length:.2f} s at {t:.1f} s" for t, length in gaps[:8])
        print(f"{name} lost long enough to cut the motors: {len(gaps)} times{': ' + text if gaps else ''}")

    if lag := shadow.measure_lag(rec, times, motions):
        print(f"tilt data arrives {lag[0] * 1e3:.0f} ms after its picture (fit {lag[1]:.2f}); the autopilot assumes {ATTITUDE_LAG * 1e3:.0f} ms")
    else:
        print("the quad didn't rotate enough to measure the delay of the tilt data")
    if len(result.t):
        left = result.drift.std(0) / np.maximum(result.raw.std(0), 1e-9)
        print(f"image motion left after removing rotation: sideways {left[0]:.0%}, vertical {left[1]:.0%} (includes real movement)")

    if flying.sum() < 100:
        print("not enough flying to say whether the corrections point the right way")
    else:
        for axis, name in enumerate(("sideways", "forward")):
            seen = shadow.response(rec, result, axis)
            if not seen:
                print(f"{name}: too few clean seconds to judge")
                continue
            r, n = seen
            sure = abs(r) > 2.6 / np.sqrt(n)  # about 1 in 100 by chance
            verdict = ("corrections point the RIGHT way" if r > 0 else "corrections point the WRONG WAY: don't fly it") if sure else "NOT CLEAR"
            pilot = np.corrcoef(result.command[flying, axis], result.pilot[flying, axis])[0, 1]
            print(f"{name}: {verdict} (lean against change of speed r = {r:+.2f} over {n} s; against your sticks r = {pilot:+.2f})")

    out = OUT / "shadow" / f"{path.stem}.csv"
    np.savetxt(out, np.column_stack([result.t, result.drift, result.command, result.pilot, flying]), delimiter=",", fmt="%.4f", comments="",
               header="t,sideways_px_s,vertical_px_s,zoom_per_s,auto_roll_us,auto_pitch_us,pilot_roll_us,pilot_pitch_us,flying")
    print(f"every correction: {out}")


if __name__ == "__main__":
    main()
