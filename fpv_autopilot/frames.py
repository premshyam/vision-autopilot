"""Frame sources: every source yields Frame, so the rest of the program can't tell a recording from live video."""
import json
import os
import struct
import subprocess
import threading
import time
import urllib.request
from collections.abc import Iterator
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np


@dataclass
class Frame:
    t: float
    image: np.ndarray
    good: bool = True  # live video: locked to a signal, and not a repeat


def replay(path: str, step: int = 1) -> Iterator[Frame]:
    """Every step-th frame of a recording, timestamped in seconds of video time, as fast as it is consumed."""
    cap = cv2.VideoCapture(str(path))
    try:
        if not cap.isOpened():
            raise OSError(f"cannot open video: {path}")
        fps, i = cap.get(cv2.CAP_PROP_FPS), 0
        while True:
            ok, image = cap.read()
            if not ok:
                return
            i += 1
            if i % step == 0:
                yield Frame(cap.get(cv2.CAP_PROP_POS_MSEC) / 1e3 or (i - 1) / fps, image)
    finally:
        cap.release()


BRIDGE = Path(os.environ.get("VIDEO_BRIDGE") or
              Path(__file__).resolve().parents[1] / "video-bridge" / "target" / "release" / "video-bridge")
FIRMWARE = Path.home() / "Applications/FPV_Snowcatcher.app/Contents/Resources/firmware/rtw8822b_fw.bin"
HEADER = struct.Struct("<4sIdfII")


class LiveVideo:
    """Newest live frame from the video-bridge process, timestamped with time.monotonic when it was decoded.

    good_at is the time of the last frame that was locked to a signal and differed from the one before it: the value
    the safety gate wants for video. A real analog picture is never exactly the same twice, so a repeat means frozen.
    """

    def __init__(self, *args: str, min_lock: float = 0.5):
        env = {"RTL8822B_FIRMWARE": str(FIRMWARE)} | os.environ
        self.process = subprocess.Popen([str(BRIDGE), *args], stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env)
        self.min_lock = min_lock
        self.good_at: float | None = None
        self.received = self.skipped = 0
        self._frame: Frame | None = None
        self._changed = threading.Condition()
        self._ended = False
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self) -> None:
        out, seq, previous = self.process.stdout, None, None
        while len(head := out.read(HEADER.size)) == HEADER.size:
            magic, number, t, lock, w, h = HEADER.unpack(head)
            data = out.read(w * h * 4) if magic == b"FPV1" else b""
            if not data or len(data) != w * h * 4:
                break
            rgbx = np.frombuffer(data, np.uint8).reshape(h, w, 4)
            sample = rgbx[::8, ::8, :3].copy()
            fresh = previous is None or not np.array_equal(sample, previous)
            previous = sample
            image = cv2.cvtColor(rgbx, cv2.COLOR_RGBA2BGR)
            with self._changed:
                self.received += 1
                self.skipped += number - seq - 1 if seq is not None else 0
                seq = number
                good = lock >= self.min_lock and fresh
                if good:
                    self.good_at = t
                self._frame = Frame(t, image, good)
                self._changed.notify_all()
        with self._changed:
            self._ended = True
            self._changed.notify_all()

    def next(self, after: float = -1.0, timeout: float = 1.0) -> Frame | None:
        """The newest frame decoded later than after, waiting for one if needed. None on timeout or when it has ended."""
        with self._changed:
            self._changed.wait_for(lambda: self._ended or (self._frame and self._frame.t > after), timeout)
            return self._frame if self._frame and self._frame.t > after else None

    def close(self) -> None:
        self.process.stdin.close()
        try:
            self.process.wait(5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self._thread.join(2)


PLAYRX = os.environ.get("PLAYRX_URL", "http://127.0.0.1:8090")
RETRY_S = 0.2


def playrx_slot() -> int | None:
    """The first feed set up in the Play RX app, or None if the app isn't running. Only one program can use the dongle."""
    try:
        with urllib.request.urlopen(f"{PLAYRX}/api/slots", timeout=1) as reply:
            return next((s["slot"] for s in json.load(reply) if s["used"]), None)
    except (OSError, ValueError, KeyError, TypeError):
        return None


def playrx_naps() -> str | None:
    """What to do if macOS may slow the Play RX app down while its window is in the background, or None if it can't.
    On 2026-12-29 that took it from 50 pictures a second to 15 or none within minutes."""
    app = "io.github.playrx.playrx"
    found = subprocess.run(["defaults", "read", app, "NSAppSleepDisabled"], capture_output=True, text=True).stdout.strip()
    return None if found == "1" else ("macOS slows Play RX down when its window is in the background, and the video breaks up. Quit it, run\n"
                                      f"  defaults write {app} NSAppSleepDisabled -bool YES\nand open it again. Once is enough.")


class PlayRX:
    """Newest live frame from the Play RX app's Motion JPEG feed. Used like LiveVideo.

    The feed carries no times, so a frame is dated when it has arrived: after Play RX has decoded and compressed it.
    Without a signal Play RX sends a black picture twice a second, which is never good. If the feed breaks off it is
    opened again for as long as this is in use."""

    def __init__(self, slot: int = 1):
        self.url = f"{PLAYRX}/feed/{slot}.mjpg"
        self.process = self  # LiveVideo's callers ask its process whether the video has ended; this never does
        self.good_at: float | None = None
        self.received = self.skipped = 0
        self._frame: Frame | None = None
        self._changed = threading.Condition()
        self._closed = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def poll(self) -> None:
        return None

    def _run(self) -> None:
        while not self._closed.is_set():
            try:
                with urllib.request.urlopen(self.url, timeout=1) as feed:
                    self._read(feed)
            except (OSError, ValueError):
                pass
            self._closed.wait(RETRY_S)

    def _read(self, feed) -> None:
        previous = None
        while not self._closed.is_set() and (line := feed.readline()):
            name, _, value = line.partition(b":")
            if name.lower() != b"content-length":
                continue
            while feed.readline().strip():
                pass
            data, t = feed.read(int(value)), time.monotonic()
            image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR) if data else None
            if image is None:
                continue
            sample = image[::8, ::8]
            good = sample.max() > 40 and (previous is None or not np.array_equal(sample, previous))
            previous = sample.copy()
            with self._changed:
                self.received += 1
                if good:
                    self.good_at = t
                self._frame = Frame(t, image, bool(good))
                self._changed.notify_all()

    def next(self, after: float = -1.0, timeout: float = 1.0) -> Frame | None:
        """The newest frame that arrived later than after, waiting for one if needed. None on timeout."""
        with self._changed:
            self._changed.wait_for(lambda: self._closed.is_set() or (self._frame and self._frame.t > after), timeout)
            return self._frame if self._frame and self._frame.t > after else None

    def close(self) -> None:
        self._closed.set()
        self._thread.join(2)
