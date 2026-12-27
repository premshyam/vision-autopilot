"""Check live video: rate, gaps, lock, freezes and optical flow. Close FPV_Snowcatcher first; it needs the same dongle.

    uv run tools/live_check.py                # channel A1 (5865 MHz) for 60 s
    uv run tools/live_check.py --test-card    # no hardware
"""
import argparse
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot.flow import FlowTracker  # noqa: E402
from fpv_autopilot.frames import LiveVideo  # noqa: E402
from fpv_autopilot.safety import Limits  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mhz", type=int, default=5865)
    ap.add_argument("--gain", type=int, default=30)
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--test-card", action="store_true")
    args = ap.parse_args()
    live = LiveVideo(*(["--test-card"] if args.test_card else [str(args.mhz), str(args.gain)]))
    out = Path(__file__).resolve().parents[1] / "out" / "live_check.png"
    try:
        frame = live.next(timeout=20)
        if not frame:
            sys.exit("no picture in 20 s: is the dongle plugged in, FPV_Snowcatcher closed and the quad powered?")
        tracker, start, times, ages, flow, bad = FlowTracker(), time.monotonic(), [], [], [], 0
        while time.monotonic() - start < args.seconds:
            new = live.next(frame.t, timeout=0.5)
            now = time.monotonic()
            bad += live.good_at is None or now - live.good_at > Limits().video_s
            if new:
                frame = new
                times.append(frame.t)
                flow.append(tracker.update(frame.image) is not None)
                ages.append(time.monotonic() - frame.t)
            elif live.process.poll() is not None:
                sys.exit("the video bridge stopped")
        gaps = np.diff(times)
        out.parent.mkdir(exist_ok=True)
        cv2.imwrite(str(out), frame.image)
        print(f"{len(times)} frames, {len(times) / args.seconds:.1f} per second, longest gap {gaps.max() * 1e3:.0f} ms, "
              f"skipped {live.skipped}")
        print(f"decoded to flow finished: median {np.median(ages) * 1e3:.1f} ms, 95% {np.percentile(ages, 95) * 1e3:.1f} ms")
        print(f"flow usable {np.mean(flow):.1%}; safety gate would call the video lost on {bad} checks\nlast frame: {out}")
    finally:
        live.close()


if __name__ == "__main__":
    main()
