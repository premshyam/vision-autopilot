"""Check live video: rate, gaps, lock, freezes and optical flow. Uses the Play RX app if it is running. Otherwise
close FPV_Snowcatcher first; it needs the same dongle.

    uv run tools/live_check.py                # channel A1 (5865 MHz) for 60 s
    uv run tools/live_check.py --test-card    # no hardware
"""
import argparse
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot import devices  # noqa: E402
from fpv_autopilot.flow import FlowTracker  # noqa: E402
from fpv_autopilot.frames import Frame, LiveVideo, PlayRX, playrx_naps, playrx_slot  # noqa: E402
from fpv_autopilot.safety import Limits  # noqa: E402


REPLUG = "unplug the dongle, wait 10 seconds and plug it back in"


@dataclass
class Seen:
    times: list[float]
    ages: list[float]
    flow: list[bool]
    losses: int
    last: Frame


def watch(live, frame: Frame, seconds: float) -> Seen:
    """Take frames for a while. Looks at the clock between frames too, so a stall counts even if it recovers."""
    tracker, start, lost = FlowTracker(), time.monotonic(), False
    seen = Seen([], [], [], 0, frame)
    while time.monotonic() - start < seconds:
        new = live.next(seen.last.t, timeout=0.02)
        now = time.monotonic()
        was, lost = lost, not new and (live.good_at is None or now - live.good_at > Limits().video_s)
        seen.losses += lost and not was
        if new:
            seen.last = new
            seen.times.append(new.t)
            seen.flow.append(tracker.update(new.image) is not None)
            seen.ages.append(time.monotonic() - new.t)
        elif live.process.poll() is not None:
            sys.exit("the video bridge stopped")
    return seen


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mhz", type=int, default=5865)
    ap.add_argument("--gain", type=int, default=30)
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--test-card", action="store_true")
    args = ap.parse_args()
    slot = None if args.test_card else playrx_slot()
    print(f"picture from {f'Play RX, feed {slot}' if slot else 'the video bridge'}", flush=True)
    if slot and (naps := playrx_naps()):
        print(naps)
    live = PlayRX(slot) if slot else LiveVideo(*(["--test-card"] if args.test_card else [str(args.mhz), str(args.gain)]))
    out = Path(__file__).resolve().parents[1] / "out" / "live_check.png"
    try:
        frame = live.next(timeout=20)
        if not frame:
            if not args.test_card and devices.dongle_is_slow():
                sys.exit(f"the dongle did not switch to USB 3: {REPLUG}")
            sys.exit("no picture in 20 s: is the dongle plugged in, FPV_Snowcatcher closed and the quad powered?")
        seen = watch(live, frame, args.seconds)
        times, ages, flow, frame = seen.times, seen.ages, seen.flow, seen.last
        gaps = np.diff(times)
        out.parent.mkdir(exist_ok=True)
        cv2.imwrite(str(out), frame.image)
        print(f"{len(times)} frames, {len(times) / args.seconds:.1f} per second, longest gap {gaps.max() * 1e3:.0f} ms, "
              f"skipped {live.skipped}")
        print(f"decoded to flow finished: median {np.median(ages) * 1e3:.1f} ms, 95% {np.percentile(ages, 95) * 1e3:.1f} ms")
        print(f"flow usable {np.mean(flow):.1%}; the safety gate would have lost the video {seen.losses} times\nlast frame: {out}")
        if seen.losses:
            print(f"NOT GOOD ENOUGH TO FLY ON: {REPLUG}, then check again")
    finally:
        live.close()


if __name__ == "__main__":
    main()
