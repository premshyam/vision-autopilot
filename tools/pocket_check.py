"""Show the Pocket's sticks and switches over USB. Reads only: nothing is transmitted and nothing is sent to the Pocket.

    uv run tools/pocket_check.py [--seconds 30]

Set the Pocket up first: a model with internal and external RF off, then plug in USB and choose "USB Joystick (HID)".
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot.pocket import Pocket  # noqa: E402

NAMES = ("roll", "pitch", "throttle", "yaw", "ch5", "ch6", "ch7", "ch8")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=30)
    args = ap.parse_args()
    try:
        pocket = Pocket()
    except OSError:
        sys.exit("no Pocket in joystick mode found: plug in USB and choose USB Joystick (HID) on its screen")
    print("connected over", "Bluetooth (bench only)" if pocket.wireless else "USB")
    start, last, gap, count, shown = time.monotonic(), None, 0.0, 0, 0.0
    low, high = [9999.0] * 8, [0.0] * 8
    seen = [set() for _ in range(24)]
    try:
        while (now := time.monotonic()) - start < args.seconds and pocket.alive:
            count += pocket.poll()
            s = pocket.latest
            if s and s.t != last:
                gap = max(gap, s.t - last) if last else gap
                last = s.t
                low, high = [min(p) for p in zip(low, s.channels)], [max(p) for p in zip(high, s.channels)]
                for states, on in zip(seen, s.switches):
                    states.add(on)
            if s and now - shown > 0.1:
                shown = now
                on = [i + 9 for i, v in enumerate(s.switches) if v]
                print("\r\033[K" + " ".join(f"{n} {v:.0f}" for n, v in zip(NAMES, s.channels)) + f" | on: {on}",
                      end="", flush=True)
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        pocket.close()
    took = time.monotonic() - start
    print(f"\n{count} reports, {count / took:.0f} per second, longest gap {gap * 1e3:.0f} ms, "
          f"unreadable {pocket.unreadable}, {'still connected' if pocket.alive else 'DISCONNECTED'}")
    if last:
        print("range: " + ", ".join(f"{n} {a:.0f}-{b:.0f}" for n, a, b in zip(NAMES, low, high)))
        print("switched during the test:", [i + 9 for i, s in enumerate(seen) if len(s) == 2] or "none")
    if pocket.unreadable:
        print("the reports aren't the classic kind: set the model's USB joystick mode to Classic")


if __name__ == "__main__":
    main()
