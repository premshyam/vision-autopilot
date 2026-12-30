"""Follows the live video in a process of its own, on the same clock as the relay's recording (time.monotonic).

    python -m fpv_autopilot.video_feed PATH.flow BRIDGE_ARGS...
    python -m fpv_autopilot.video_feed PATH.flow playrx SLOT

Pictures are only looked at in memory, never saved: Play RX can record them. PATH.flow gets one line per picture: when it
was decoded and its optical flow, or only the time if it couldn't be tracked. The same goes to stdout as JSON, with a line
every half second that says how it is going. It stops when stdin closes, so it can't outlive the relay.
"""
import json
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

from . import devices
from .flow import FlowTracker, Motion
from .frames import LiveVideo, PlayRX

REPORT_S = 0.5
STALE_S = 2.0
STEADY_FPS = 55
GAVE_UP = 3  # the bridge's exit code after too many stalls
MAX_RESTARTS = 20
GAP_S = 0.1
SWITCH_S = 10.0  # the bridge needs a few seconds to move the dongle from USB 2 to USB 3


def follow(connect, stopped, report, each) -> str:
    """Give each picture with a signal to each, until stopped() or something ends it; returns why.
    connect() starts the video. It is started again when the dongle's stream has stalled too often."""
    last, count, before, reported, restarts = -1.0, 0, 0, time.monotonic(), 0
    live = connect()
    try:
        while not stopped():
            frame = live.next(last, timeout=0.1)
            if frame:
                last = frame.t
                if frame.good:
                    each(frame)
                    count += 1
            elif live.process.poll() is not None:
                if live.process.returncode != GAVE_UP:
                    return "the video bridge stopped"
                if restarts == MAX_RESTARTS:
                    return "the dongle's stream kept stalling"
                restarts += 1
                live.close()
                live = connect()
            if (now := time.monotonic()) - reported >= REPORT_S:
                report({"fps": round((count - before) / (now - reported)), "frames": count, "skipped": live.skipped, "restarts": restarts})
                before, reported = count, now
        return "finished"
    finally:
        live.close()


def flow_lines(report, save=lambda line: None):
    """For follow's each: the flow from the picture before, or none after a gap, when that would be a guess."""
    tracker, last = FlowTracker(), -1.0

    def each(frame) -> None:
        nonlocal last
        if frame.t - last > GAP_S:
            tracker.prev = None
        last = frame.t
        m = tracker.update(frame.image)
        values = [m.dx, m.dy, m.rot, m.scale, m.inliers, m.tracked] if m else []
        report({"flow": [frame.t, *values]})
        save(" ".join([f"{frame.t:.6f}", *(f"{v:.6g}" for v in values)]) + "\n")
    return each


def load(path: Path) -> tuple[list[float], list[Motion | None]]:
    """The times and motions in a .flow file. A last line cut short by a crash is left out."""
    times, motions = [], []
    for line in path.read_text().splitlines():
        t, *values = map(float, line.split())
        if len(values) not in (0, 6):
            break
        times.append(t)
        motions.append(Motion(*values) if values else None)
    return times, motions


class VideoFeed:
    """The relay's side: starts the process and keeps its latest report. Nothing here waits for it until close."""

    def __init__(self, path: Path, *args: str, on_report=lambda report: None):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path, self._on_report = path, on_report
        self._report: dict = {}
        self.motions: deque[tuple[float, Motion | None]] = deque(maxlen=120)
        self._heard = time.monotonic()
        with path.with_suffix(".log").open("w") as log:
            # its own session, so Ctrl-C in the terminal reaches only the relay, which then closes this properly
            self.process = subprocess.Popen(
                [sys.executable, "-m", "fpv_autopilot.video_feed", str(path), *args], stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, stderr=log, text=True, cwd=Path(__file__).resolve().parents[1], start_new_session=True)
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self) -> None:
        for line in self.process.stdout:
            data, self._heard = json.loads(line), time.monotonic()
            if "flow" in data:
                t, *values = data["flow"]
                self.motions.append((t, Motion(*values) if values else None))
            else:
                self._report = data
                self._on_report(data)

    def state(self) -> str:
        if why := self._report.get("ended"):
            return "video ended" if why == "finished" else f"VIDEO STOPPED: {why}"
        if self.process.poll() is not None or time.monotonic() - self._heard > STALE_S and self._report:
            return f"VIDEO STOPPED: see {self.path.with_suffix('.log').name}"
        if self._report.get("usb2"):
            return "NO VIDEO: the dongle did not switch to USB 3. Unplug it for 10 seconds, then restart"
        return f"video {fps} fps" if (fps := self._report.get("fps")) else "NO VIDEO"

    def wait_steady(self, seconds: float = 3.0, timeout: float = 60.0) -> bool:
        """Wait for a picture that keeps up a full frame rate for a while. False if that doesn't happen."""
        end, since = time.monotonic() + timeout, None
        while (now := time.monotonic()) < end and self.process.poll() is None:
            since = (since or now) if self._report.get("fps", 0) >= STEADY_FPS and now - self._heard < STALE_S else None
            if since and now - since >= seconds:
                return True
            time.sleep(0.05)
        return False

    def close(self) -> None:
        self.process.stdin.close()
        try:
            self.process.wait(10)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self._thread.join(2)


def main() -> None:
    args = sys.argv[1:]
    path, *bridge = args
    path, closed, began = Path(path), threading.Event(), time.monotonic()

    def wait_for_parent():
        sys.stdin.read()
        closed.set()

    def report(data: dict) -> None:
        if data.get("fps") == 0 and time.monotonic() - began > SWITCH_S and devices.dongle_is_slow():
            data["usb2"] = True
        try:
            print(json.dumps(data), flush=True)
        except BrokenPipeError:
            closed.set()

    def connect():
        return PlayRX(int(bridge[1])) if bridge[0] == "playrx" else LiveVideo(*bridge)

    threading.Thread(target=wait_for_parent, daemon=True).start()
    try:
        with path.open("w", buffering=1) as saved:
            why = follow(connect, closed.is_set, report, flow_lines(report, saved.write))
    except OSError as e:
        why = str(e)
    report({"ended": why})


if __name__ == "__main__":
    main()
