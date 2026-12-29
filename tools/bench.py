"""Bench test of the radio link. PROPS OFF, Pocket off. Throttle is locked at minimum and sticks are centred.

    uv run tools/bench.py /dev/cu.usbserial-0001              # disarmed channels only
    uv run tools/bench.py /dev/cu.usbserial-0001 --allow-arm  # lets the 'a' key arm

There is no video here, so video and tracking are reported as healthy. Runs are logged to out/bench/ as JSON lines,
5 MB in all with the oldest dropped; read the last one with tools/bench_report.py.
"""
import argparse
import json
import logging
import os
import select
import signal
import sys
import termios
import time
import tty
from dataclasses import asdict
from logging.handlers import RotatingFileHandler
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot.confirm import confirm  # noqa: E402
from fpv_autopilot import crsf  # noqa: E402
from fpv_autopilot.radio import RATE_HZ, RadioProcess  # noqa: E402
from fpv_autopilot.safety import MIN, Command, Health, Limits  # noqa: E402

MAX_ARMED_S = 10
LOG_BYTES, LOG_FILES = 1_000_000, 5
KEYS = "a arm/disarm | SPACE kill | r reset | q quit | f freeze 5s | x crash this program | k kill radio process"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--allow-arm", action="store_true")
    ap.add_argument("--confirmed", action="store_true", help="the terminal app has already shown the warning")
    ap.add_argument("--telemetry-s", type=float, default=1.0, help="bench only: how old quad telemetry may be")
    ap.add_argument("--log-dir", type=Path, default=Path(__file__).resolve().parents[1] / "out" / "bench")
    args = ap.parse_args()
    if args.allow_arm and not args.confirmed:
        print("MOTORS WILL SPIN. TAKE THE PROPS OFF.")
        confirm()
    limits = Limits(tilt_us=0, yaw_us=0, throttle_us=MIN, telemetry_s=args.telemetry_s)
    args.log_dir.mkdir(parents=True, exist_ok=True)
    path = args.log_dir / "bench.jsonl"
    log = logging.getLogger("bench")
    log.propagate = False
    log.setLevel(logging.INFO)
    log.addHandler(RotatingFileHandler(path, maxBytes=LOG_BYTES, backupCount=LOG_FILES - 1))

    def record(**event):
        log.info(json.dumps({"t": time.monotonic()} | event))

    record(event="start", wall=time.time(), allow_arm=args.allow_arm, limits=asdict(limits))
    saved = termios.tcgetattr(sys.stdin)
    radio = RadioProcess(args.port, limits)
    arm, armed_at, seen, gap, status, shown = False, None, None, 0.0, None, 0.0
    logged, logged_at = None, 0.0
    print(KEYS if args.allow_arm else "disarmed only | q quit", flush=True)
    try:
        tty.setcbreak(sys.stdin)
        while radio.process.is_alive():
            now = time.monotonic()
            if select.select([sys.stdin], [], [], 0)[0]:
                key = os.read(sys.stdin.fileno(), 1).decode(errors="replace")
                record(event="key", key=key)
                if key == "q":
                    break
                if key == "a" and args.allow_arm:
                    arm = not arm
                elif key == "r":
                    arm = False
                    radio.reset()
                elif key == "f":
                    print("\nfrozen", flush=True)
                    time.sleep(5)
                elif key == "x":
                    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
                    os.kill(os.getpid(), signal.SIGKILL)
                elif key == "k":
                    radio.process.kill()
                elif key != "a":
                    arm = False
                    radio.kill()
            now = time.monotonic()
            radio.send(arm, Command(now), Health(now, now))
            new = radio.status()
            if new:
                status = new
                content = {k: v for k, v in asdict(new).items() if k != "t"}
                if (arm, content) != logged or now - logged_at > 1:
                    logged, logged_at = (arm, content), now
                    record(event="status", arm=arm, status=content)
            if status:
                armed_at = (armed_at or now) if status.armed else None
                if armed_at and now - armed_at > MAX_ARMED_S:
                    arm = False
                if status.quad_seen != seen:
                    gap, seen = max(gap, status.quad_seen - seen) if seen else gap, status.quad_seen
                if now - shown > 0.25:
                    shown, tel = now, status.telemetry
                    age = f"{now - seen:.1f}s ago, longest gap {gap:.1f}s" if seen else "never"
                    print(f"\r\033[K{'ARMED' if status.armed else 'disarmed'} | fault {status.fault} | refused "
                          f"{status.refused} | quad heard {age} | link {tel.get(crsf.LINK)} | "
                          f"battery {tel.get(crsf.BATTERY)} | mode {tel.get(crsf.FLIGHT_MODE)}", end="", flush=True)
            time.sleep(1 / RATE_HZ)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        radio.close()
        record(event="stop", exit_code=radio.process.exitcode)
        print(f"\nstopped, radio process exit code {radio.process.exitcode}, longest gap {gap:.1f}s\nlog: {path}")


if __name__ == "__main__":
    main()
