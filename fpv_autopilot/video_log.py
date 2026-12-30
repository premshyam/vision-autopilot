"""Records live video in a process of its own, on the same clock as the relay's recording (time.monotonic).

    python -m fpv_autopilot.video_log [--flow] PATH.mkv BRIDGE_ARGS...
    python -m fpv_autopilot.video_log [--flow] PATH.mkv playrx SLOT

PATH.times has one line per picture in the video: when it was decoded. Pictures without a signal aren't recorded. Every
half second a line of JSON on stdout says how it is going. With --flow there is also a line per picture with its optical flow. It stops when stdin closes, so it can't outlive the relay.
"""
import json
import shutil
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2

from . import devices
from .flow import FlowTracker, Motion
from .frames import LiveVideo, PlayRX

MAX_BYTES = 2_000_000_000  # about 7 minutes
MIN_FREE_BYTES = 2_000_000_000
REPORT_S = 0.5
STALE_S = 2.0
STEADY_FPS = 55
GAVE_UP = 3  # the bridge's exit code after too many stalls
MAX_RESTARTS = 20
GAP_S = 0.1
SWITCH_S = 10.0  # the bridge needs a few seconds to move the dongle from USB 2 to USB 3


def record(path: Path, connect, stopped, report, max_bytes: int = MAX_BYTES, min_free: int = MIN_FREE_BYTES,
           each=lambda frame: None, go_on: bool = False) -> str:
    """Record until stopped() or something ends it; returns why. With go_on a full recording doesn't end it: each still gets
    every picture, because the hover controller needs them. Whole pictures only, so an interrupted file still opens.
    connect() starts the video. It is started again when the dongle's stream has stalled too often."""
    full = None
    writer, last, count, before, reported, restarts = None, -1.0, 0, 0, time.monotonic(), 0
    live = connect()
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with path.with_suffix(".times").open("w", buffering=1) as times:
            while not stopped():
                frame = live.next(last, timeout=0.1)
                if frame:
                    last = frame.t
                    if frame.good:
                        each(frame)
                        count += 1
                        if not full:
                            if not writer:
                                h, w = frame.image.shape[:2]
                                writer = cv2.VideoWriter(str(path), cv2.CAP_FFMPEG, cv2.VideoWriter_fourcc(*"MJPG"), 60, (w, h))
                                if not writer.isOpened():
                                    return "could not create the video file"
                                size = w, h
                            # the picture is taller while the camera has no power, and other sizes would be left out
                            writer.write(frame.image if frame.image.shape[1::-1] == size else cv2.resize(frame.image, size))
                            times.write(f"{frame.t:.6f}\n")
                elif live.process.poll() is not None:
                    if live.process.returncode != GAVE_UP:
                        return "the video bridge stopped"
                    if restarts == MAX_RESTARTS:
                        return "the dongle's stream kept stalling"
                    restarts += 1
                    live.close()
                    live = connect()
                if (now := time.monotonic()) - reported >= REPORT_S:
                    report({"fps": round((count - before) / (now - reported)), "frames": count, "skipped": live.skipped,
                            "restarts": restarts} | ({"full": full} if full else {}))
                    before, reported = count, now
                    if full:
                        continue
                    if path.exists() and path.stat().st_size > max_bytes:
                        full = "reached its size limit"
                    elif shutil.disk_usage(path.parent).free < min_free:
                        full = "the disk is almost full"
                    if full and not go_on:
                        return full
        return "finished"
    except OSError as e:
        return str(e)
    finally:
        live.close()
        if writer:
            writer.release()


class VideoLog:
    """The relay's side: starts the process and keeps its latest report. Nothing here waits for it until close."""

    def __init__(self, path: Path, *args: str, on_report=lambda report: None, flow: bool = False):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path, self._on_report = path, on_report
        self._report: dict = {}
        self.motions: deque[tuple[float, Motion | None]] = deque(maxlen=120)
        self._heard = time.monotonic()
        with path.with_suffix(".log").open("w") as log:
            # its own session, so Ctrl-C in the terminal reaches only the relay, which then closes this properly
            self.process = subprocess.Popen(
                [sys.executable, "-m", "fpv_autopilot.video_log", *["--flow"] * flow, str(path), *args], stdin=subprocess.PIPE,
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
            return "video saved" if why == "finished" else f"VIDEO STOPPED: {why}"
        if self.process.poll() is not None or time.monotonic() - self._heard > STALE_S and self._report:
            return f"VIDEO STOPPED: see {self.path.with_suffix('.log').name}"
        if self._report.get("usb2"):
            return "NO VIDEO: the dongle did not switch to USB 3. Unplug it for 10 seconds, then restart"
        full = f", recording stopped: {why}" if (why := self._report.get("full")) else ""
        return f"video {fps} fps{full}" if (fps := self._report.get("fps")) else "NO VIDEO"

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


def flow_lines(report):
    """For record's each: reports the flow from the picture before, or none after a gap, when that would be a guess."""
    tracker, last = FlowTracker(), -1.0

    def each(frame) -> None:
        nonlocal last
        if frame.t - last > GAP_S:
            tracker.prev = None
        last = frame.t
        m = tracker.update(frame.image)
        report({"flow": [frame.t, *([m.dx, m.dy, m.rot, m.scale, m.inliers, m.tracked] if m else [])]})
    return each


def main() -> None:
    args = sys.argv[1:]
    flow = args[0] == "--flow"
    path, *bridge = args[flow:]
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
    report({"ended": record(path, connect, closed.is_set, report,
                            each=flow_lines(report) if flow else lambda frame: None, go_on=flow)})


if __name__ == "__main__":
    main()
