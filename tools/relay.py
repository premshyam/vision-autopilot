"""Fly the quad with the Pocket through the Mac: Pocket -> Mac -> safety gate -> Nomad. Records sticks and telemetry.

    uv run tools/relay.py PORT          # bench: PROPS OFF, throttle locked at minimum
    uv run tools/relay.py PORT --fly    # full sticks and throttle, as if flying with the Pocket directly
    uv run tools/relay.py PORT --video  # also record the quad's video, with or without --fly
    uv run tools/relay.py PORT --fly --assist watch   # the hover controller works on live video, but only logs
    uv run tools/relay.py PORT --fly --assist hold    # the ANGLE switch lends it left/right
    uv run tools/relay.py PORT --fly --assist full    # left/right and forward/back
    uv run tools/relay.py PORT --fly --assist all     # those and throttle

The Pocket's own radio must be off. Bluetooth works for the bench, but --fly needs the USB cable. The Pocket's channel 10
switch arms. SPACE cuts the motors, r clears a fault, q ends. Losing the Pocket, or the
quad's telemetry for 1.5 seconds, cuts the motors. ANGLE is always on and turtle always off.
Recordings go to out/flights/. --video needs the dongle, so close FPV_Snowcatcher; if the Play RX app is running, its
picture is used instead. It shows no picture, and losing the
video never cuts the motors: you are the one watching the quad. The video has to be steady before the radio starts, so
with --video power the quad first, and replug the Nomad when asked.

With --assist (it includes --video) the Pocket's ANGLE switch asks the hover controller to hold position. You always keep
throttle unless it is all, and forward/back and yaw too with hold. With full and all it holds the heading, and the yaw
stick still turns the quad without ending the hold. Flip the switch or move a stick it controls to take it back. Lost video,
lost tracking or straying too far also give it back. There is no time limit.
After a hand-back the switch has to go off and on again. The Mac says "auto" and "yours".
The throttle has to be above 1150 for it to take over.

In a terminal it shows a dashboard. --plain prints one status line instead.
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
from fpv_autopilot.assist import Assist  # noqa: E402
from fpv_autopilot.dashboard import DRAW_S, Auto, Dashboard, View  # noqa: E402
from fpv_autopilot.frames import BRIDGE, playrx_naps, playrx_slot  # noqa: E402
from fpv_autopilot.pocket import Pocket  # noqa: E402
from fpv_autopilot.radio import RadioProcess  # noqa: E402
from fpv_autopilot.relay import ARM_CHANNEL, BENCH, FLY, Recorder, fly  # noqa: E402
from fpv_autopilot.confirm import confirm  # noqa: E402
from fpv_autopilot.video_log import VideoLog  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--fly", action="store_true")
    ap.add_argument("--video", nargs="?", const="5865", metavar="MHZ", help="record video (default 5865, channel A1), or test-card")
    ap.add_argument("--assist", choices=("watch", "hold", "full", "all"))
    ap.add_argument("--confirmed", action="store_true", help="the terminal app has already shown the warning")
    ap.add_argument("--plain", action="store_true", help="one status line instead of the dashboard")
    ap.add_argument("--log-dir", type=Path, default=Path(__file__).resolve().parents[1] / "out" / "flights")
    args = ap.parse_args()
    if args.assist and not args.video:
        args.video = "5865"
    slot = playrx_slot() if args.video and args.video != "test-card" else None
    if args.video and not slot:
        if not BRIDGE.exists():
            sys.exit("the video bridge isn't built. Run: cd video-bridge && cargo build --release")
        if args.video != "test-card" and "dongle" not in devices.connected():
            sys.exit("no video dongle found")
    path = args.log_dir / time.strftime("relay_%Y%m%d_%H%M%S.jsonl")
    if not args.video:
        return relay(args, path)
    reports = []
    source = ("playrx", str(slot)) if slot else ("--test-card",) if args.video == "test-card" else (args.video,)
    if slot:
        if naps := playrx_naps():
            sys.exit(naps)
        print(f"Using the picture from Play RX, feed {slot}. Keep that app open; its channel setting is the one that counts.")
    video = VideoLog(path.with_suffix(".mkv"), *source,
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
    if video or not args.confirmed:
        print("MOTORS WILL SPIN. " + ("Clear the room, and check that all four motors spin before adding throttle." if args.fly else
                                      "TAKE THE PROPS OFF.") + " The Pocket's model must have internal and external RF off.")
        confirm()
    try:
        pocket = Pocket(bluetooth=not args.fly)
    except OSError:
        sys.exit("no Pocket in joystick mode found" + (" over USB; flying over Bluetooth isn't allowed" if args.fly else ""))
    limits = FLY if args.fly else BENCH
    recorder = Recorder(path)
    if video:
        reports.append(lambda report: recorder.add("video", **report))
    assist = Assist(act=args.assist != "watch", forward=args.assist in ("full", "all"), height=args.assist == "all",
                    heading=args.assist in ("full", "all")) if args.assist else None
    recorder.add("start", wall=time.time(), assist=args.assist, fly=args.fly, bluetooth=pocket.wireless, limits=asdict(limits))
    shown, began, armed_at, dashboard = 0.0, time.monotonic(), None, None

    def key():
        return os.read(sys.stdin.fileno(), 1).decode(errors="replace") if select.select([sys.stdin], [], [], 0)[0] else ""

    def helper():
        if not assist:
            return ""
        who = f"{'AUTO' if assist.act else 'auto would'} roll {assist.roll:+.0f} pitch {assist.pitch:+.0f}{f' throttle {assist.throttle:.0f}' if assist.throttle else ''}" if assist.active else f"YOURS: {assist.why}"
        return who + " | "

    def announce(active):
        # said aloud, because the pilot is looking at the quad; in a thread, because starting a program takes a while
        threading.Thread(target=subprocess.run, args=(["say", "auto" if active else "yours"],), daemon=True).start()

    def view(now, status, sticks):
        auto = assist and Auto(assist.active, assist.act, assist.why, assist.roll, assist.pitch if assist.forward else None,
                               assist.throttle, assist.strayed, assist.yaw)
        silent = "NOMAD SILENT: it may be in Wi-Fi mode. Replug it and restart within a minute"
        return View(now, began, status, sticks, armed_at, auto, video.state() if video else None,
                    (silent,) * (not status.telemetry and now - began > 5) + (recorder.failed,) * bool(recorder.failed))

    def show(status, sticks):
        nonlocal shown, armed_at
        now = time.monotonic()
        if now - shown < (DRAW_S if dashboard else 0.25) or not status:
            return
        shown, tel = now, status.telemetry
        armed_at = (armed_at or now) if status.armed else None
        if dashboard:
            return dashboard.show(view(now, status, sticks))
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
        if sys.stdout.isatty() and not args.plain and os.environ.get("TERM", "dumb") != "dumb":
            dashboard = Dashboard()
        why = fly(pocket, radio, recorder, key, show, assist, video.motions if video else None, announce if args.assist else lambda active: None)
    except KeyboardInterrupt:
        why = "Ctrl-C"
    finally:
        if radio:
            radio.close()
        if dashboard:
            dashboard.close()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        pocket.close()
        recorder.add("stop", why=why)
        recorder.close()
        print(f"\nended: {why}\nrecording: {recorder.path}" + (f" ({recorder.failed})" if recorder.failed else ""))


if __name__ == "__main__":
    main()
