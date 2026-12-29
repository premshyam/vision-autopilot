"""Fly the quad with the Pocket through the Mac: Pocket -> Mac -> safety gate -> Nomad. Records sticks and telemetry.

    uv run tools/relay.py PORT          # bench: PROPS OFF, throttle locked at minimum
    uv run tools/relay.py PORT --fly    # full sticks and throttle, as if flying with the Pocket directly
    uv run tools/relay.py PORT --video  # also record the quad's video, with or without --fly
    uv run tools/relay.py PORT --fly --assist watch   # the hover controller works on live video, but only logs
    uv run tools/relay.py PORT --fly --assist hold    # the ANGLE switch lends it left/right for up to 10 s
    uv run tools/relay.py PORT --fly --assist full    # left/right and forward/back, for up to 30 s (--hold to change)

The Pocket's own radio must be off. Bluetooth works for the bench, but --fly needs the USB cable. The Pocket's channel 10
switch arms. SPACE cuts the motors, r clears a fault, q ends. Losing the Pocket, or the
quad's telemetry for 1.5 seconds, cuts the motors. ANGLE is always on and turtle always off.
Recordings go to out/flights/. --video needs the dongle, so close FPV_Snowcatcher. It shows no picture, and losing the
video never cuts the motors: you are the one watching the quad. The video has to be steady before the radio starts, so
with --video power the quad first, and replug the Nomad when asked.

With --assist (it includes --video) the Pocket's ANGLE switch asks the hover controller to hold position. You always keep
throttle and yaw, and forward/back too with hold. Flip the switch or move a stick it controls to take it back. Lost video,
lost tracking, straying too far or the time limit also give it back; then the switch has to go off and on again. The Mac says "auto" and "yours".
The throttle has to be above 1150 for it to take over.
"""
import argparse
import os
import select
import signal
import subprocess
import sys
import termios
import threading
import time
import tty
from dataclasses import asdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot import crsf, devices  # noqa: E402
from fpv_autopilot.assist import Assist, Terms  # noqa: E402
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
    ap.add_argument("--assist", choices=("watch", "hold", "full"))
    ap.add_argument("--hold", type=float, metavar="SECONDS", help="time limit of one hold, up to 60 (default 10, or 30 with full)")
    ap.add_argument("--log-dir", type=Path, default=Path(__file__).resolve().parents[1] / "out" / "flights")
    args = ap.parse_args()
    limit = args.hold or (30 if args.assist == "full" else 10)
    if not 1 <= limit <= 60:
        sys.exit("--hold has to be between 1 and 60 seconds")
    args.hold = limit
    if args.assist and not args.video:
        args.video = "5865"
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
                     on_report=lambda report: reports[-1](report) if reports else None, flow=bool(args.assist))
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
    assist = Assist(act=args.assist != "watch", terms=Terms(hold_s=args.hold), forward=args.assist == "full") if args.assist else None
    recorder.add("start", wall=time.time(), assist=args.assist, fly=args.fly, bluetooth=pocket.wireless, limits=asdict(limits))
    shown, began = 0.0, time.monotonic()

    def key():
        return os.read(sys.stdin.fileno(), 1).decode(errors="replace") if select.select([sys.stdin], [], [], 0)[0] else ""

    def helper():
        if not assist:
            return ""
        who = f"{'AUTO' if assist.act else 'auto would'} roll {assist.roll:+.0f} pitch {assist.pitch:+.0f}" if assist.active else f"YOURS: {assist.why}"
        return who + " | "

    def announce(active):
        # said aloud, because the pilot is looking at the quad; in a thread, because starting a program takes a while
        threading.Thread(target=subprocess.run, args=(["say", "auto" if active else "yours"],), daemon=True).start()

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
              f"{video.state() + ' | ' if video else ''}{helper()}"
              f"sticks {pilot} | quad heard {heard} | battery {(tel.get(crsf.BATTERY) or {}).get('volts')} | "
              f"mode {(tel.get(crsf.FLIGHT_MODE) or {}).get('mode')}{silent}{' | ' + recorder.failed if recorder.failed else ''}",
              end="", flush=True)

    signal.signal(signal.SIGINT, signal.default_int_handler)  # a background shell passes on an ignored Ctrl-C
    saved, why, radio = termios.tcgetattr(sys.stdin), "stopped", None
    try:
        radio = RadioProcess(args.port, limits)
        print("arm with the Pocket | SPACE kill | r reset | q quit", flush=True)
        tty.setcbreak(sys.stdin)
        why = fly(pocket, radio, recorder, key, show, assist, video.motions if video else None, announce if args.assist else lambda active: None)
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
