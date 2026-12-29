"""Fly the quad with the Pocket through the Mac: Pocket -> Mac -> safety gate -> Nomad. Records sticks and telemetry.

    uv run tools/relay.py PORT          # bench: PROPS OFF, throttle locked at minimum
    uv run tools/relay.py PORT --fly    # full sticks and throttle, as if flying with the Pocket directly
    uv run tools/relay.py PORT --video  # also record the quad's video, with or without --fly

The Pocket's own radio must be off. Bluetooth works for the bench, but --fly needs the USB cable. The Pocket's channel 10
switch arms. SPACE cuts the motors, r clears a fault, q ends. Losing the Pocket, or the
quad's telemetry for 1.5 seconds, cuts the motors. ANGLE is always on and turtle always off.
Recordings go to out/flights/. --video needs the dongle, so close FPV_Snowcatcher. It shows no picture, and losing the
video never cuts the motors: you are the one watching the quad. The video has to be steady before the radio starts, so
with --video power the quad first, and replug the Nomad when asked.
"""
import argparse
import os
import select
import signal
import sys
import termios
import time
import tty
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot import crsf, devices  # noqa: E402
from fpv_autopilot.frames import BRIDGE  # noqa: E402
from fpv_autopilot.pocket import Pocket  # noqa: E402
from fpv_autopilot.radio import RadioProcess  # noqa: E402
from fpv_autopilot.relay import ARM_CHANNEL, BENCH, FLY, Recorder, fly  # noqa: E402
from fpv_autopilot.video_log import VideoLog  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--fly", action="store_true")
    ap.add_argument("--video", nargs="?", const="5865", metavar="MHZ", help="record video (default 5865, channel A1), or test-card")
    ap.add_argument("--log-dir", type=Path, default=Path(__file__).resolve().parents[1] / "out" / "flights")
    args = ap.parse_args()
    if args.video:
        if not BRIDGE.exists():
            sys.exit("the video bridge isn't built. Run: cd video-bridge && cargo build --release")
        if args.video != "test-card" and "dongle" not in devices.connected():
            sys.exit("no video dongle found")
    path = args.log_dir / time.strftime("relay_%Y%m%d_%H%M%S.jsonl")
    if not args.video:
        return relay(args, path)
    reports = []
    video = VideoLog(path.with_suffix(".mkv"), "--test-card" if args.video == "test-card" else args.video,
                     on_report=lambda report: reports[-1](report) if reports else None)
    try:
        print("Power the quad now, with the arm switch off. Waiting for steady video...", flush=True)
        if not video.wait_steady():
            sys.exit(f"no steady video ({video.state()}). Details: {path.with_suffix('.log')}")
        print("The video is steady. Unplug the Nomad, plug it back in, and continue within a minute.")
        relay(args, path, video, reports)
    finally:
        video.close()
        print(f"video: {video.path} ({video.state()})")


def relay(args, path: Path, video: VideoLog | None = None, reports: list | None = None):
    word = "FLY" if args.fly else "PROPS OFF"
    print("The Pocket's model must have internal and external RF off." +
          (" Clear the room, and check that all four motors spin before adding throttle." if args.fly else ""))
    if input(f"Motors will spin. Type {word} to continue: ").strip() != word:
        sys.exit("not confirmed")
    try:
        pocket = Pocket(bluetooth=not args.fly)
    except OSError:
        sys.exit("no Pocket in joystick mode found" + (" over USB; flying over Bluetooth isn't allowed" if args.fly else ""))
    limits = FLY if args.fly else BENCH
    recorder = Recorder(path)
    if video:
        reports.append(lambda report: recorder.add("video", **report))
    recorder.add("start", wall=time.time(), fly=args.fly, bluetooth=pocket.wireless, limits=asdict(limits))
    shown, began = 0.0, time.monotonic()

    def key():
        return os.read(sys.stdin.fileno(), 1).decode(errors="replace") if select.select([sys.stdin], [], [], 0)[0] else ""

    def show(status, sticks):
        nonlocal shown
        now = time.monotonic()
        if now - shown < 0.25 or not status:
            return
        shown, tel = now, status.telemetry
        silent = " | NOMAD SILENT: it may be in Wi-Fi mode. Replug it and restart within a minute" if (
            not tel and now - began > 5) else ""
        heard = f"{now - status.quad_seen:.1f}s ago" if status.quad_seen else "never"
        pilot = " ".join(f"{c:.0f}" for c in sticks.channels[:4]) + \
            f" arm {'ON' if sticks.switch(ARM_CHANNEL) else 'off'}" if sticks else "no sticks yet"
        print(f"\r\033[K{'ARMED' if status.armed else 'disarmed'} | fault {status.fault} | refused {status.refused} | "
              f"{video.state() + ' | ' if video else ''}"
              f"sticks {pilot} | quad heard {heard} | battery {(tel.get(crsf.BATTERY) or {}).get('volts')} | "
              f"mode {(tel.get(crsf.FLIGHT_MODE) or {}).get('mode')}{silent}{' | ' + recorder.failed if recorder.failed else ''}",
              end="", flush=True)

    signal.signal(signal.SIGINT, signal.default_int_handler)  # a background shell passes on an ignored Ctrl-C
    saved, why, radio = termios.tcgetattr(sys.stdin), "stopped", None
    try:
        radio = RadioProcess(args.port, limits)
        print("arm with the Pocket | SPACE kill | r reset | q quit", flush=True)
        tty.setcbreak(sys.stdin)
        why = fly(pocket, radio, recorder, key, show)
    except KeyboardInterrupt:
        why = "Ctrl-C"
    finally:
        if radio:
            radio.close()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        pocket.close()
        recorder.add("stop", why=why)
        recorder.close()
        print(f"\nended: {why}\nrecording: {recorder.path}" + (f" ({recorder.failed})" if recorder.failed else ""))


if __name__ == "__main__":
    main()
