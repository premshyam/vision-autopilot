"""Frame sources: every source yields Frame, so the rest of the program can't tell a recording from live video."""
import os
import struct
import subprocess
import threading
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
