import os
import plistlib
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from fpv_autopilot import catalog, devices, frames
from fpv_autopilot.flow import SIZE, FlowTracker

built = pytest.mark.skipif(not frames.BRIDGE.exists(), reason="video-bridge is not built")


@pytest.fixture
def fake(tmp_path, monkeypatch):
    """A stand-in bridge: tuples of (lock, brightness) become 16x16 frames 20 ms apart."""
    def make(*pictures, after="time.sleep(30)"):
        script = tmp_path / "bridge"
        script.write_text(f"""#!{sys.executable}
import struct, sys, time
for i, (lock, level) in enumerate({pictures!r}):
    sys.stdout.buffer.write(struct.pack("<4sIdfII", b"FPV1", i, time.monotonic(), lock, 16, 16) + bytes([level]) * 1024)
    sys.stdout.buffer.flush()
    time.sleep(0.02)
{after}
""")
        script.chmod(0o755)
        monkeypatch.setattr(frames, "BRIDGE", script)
        live = frames.LiveVideo()
        opened.append(live)
        end = time.monotonic() + 10
        while live.received < len(pictures) and time.monotonic() < end:
            time.sleep(0.01)
        return live
    opened = []
    yield make
    for live in opened:
        live.process.kill()
        live.close()


@built
def test_test_card_rate_clock_and_motion():
    live = frames.LiveVideo("--test-card")
    try:
        assert live.next(timeout=5)
        tracker, t, times, dx = FlowTracker(), -1.0, [], []
        while len(times) < 120:
            f = live.next(t)
            assert f and f.image.shape == (480, 720, 3)
            assert 0 <= time.monotonic() - f.t < 0.05
            t = f.t
            times.append(t)
            if m := tracker.update(f.image):
                dx.append(m.dx)
        assert 1 / np.median(np.diff(times)) == pytest.approx(59.94, abs=2)
        assert np.median(dx) == pytest.approx(-2 * SIZE[0] / 720, abs=0.2)
        assert time.monotonic() - live.good_at < 0.1
    finally:
        live.close()
    assert live.process.returncode == 0 and live.next(time.monotonic()) is None


@built
def test_slow_reader_gets_the_newest_frame():
    live = frames.LiveVideo("--test-card")
    try:
        assert live.next(timeout=5)
        os.kill(live.process.pid, 0)
        time.sleep(1)
        assert time.monotonic() - live.next().t < 0.05
    finally:
        live.close()


@built
def test_bridge_quits_when_its_parent_dies():
    code = "import time;from fpv_autopilot.frames import LiveVideo as L;v=L('--test-card');print(v.process.pid,flush=True);time.sleep(60)"
    root = Path(__file__).resolve().parents[1]
    p = subprocess.Popen([sys.executable, "-c", code], cwd=root, stdout=subprocess.PIPE, text=True)
    pid = int(p.stdout.readline())
    time.sleep(0.5)
    p.send_signal(signal.SIGKILL)
    p.communicate()
    time.sleep(1)
    with pytest.raises(ProcessLookupError):
        os.kill(pid, 0)


def test_the_check_notices_a_stall_that_recovers(monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "tools"))
    from live_check import watch

    class Stalling:
        """60 frames a second, silent from 0.5 to 0.9 s."""
        process = type("P", (), {"poll": lambda self: None})()

        def __init__(self):
            self.start, self.good_at = time.monotonic(), None

        def next(self, after, timeout):
            end = time.monotonic() + timeout
            while (now := time.monotonic()) < end:
                if now - after >= 1 / 60 and not 0.5 < now - self.start < 0.9:
                    self.good_at = now
                    return frames.Frame(now, np.zeros((48, 64, 3), np.uint8))
                time.sleep(0.001)

    live = Stalling()
    seen = watch(live, live.next(-1.0, 1), 1.5)
    assert seen.losses == 1 and 0.38 < np.diff(seen.times).max() < 0.5


@pytest.mark.parametrize("speed,slow", [(2, True), (3, False), (4, False)])
def test_a_dongle_on_usb_2_is_noticed(speed, slow):
    ids = dict(zip(("idVendor", "idProduct"), next(k.ids for k in devices.KINDS if k.key == "dongle")))
    tree = plistlib.dumps({"IORegistryEntryChildren": [ids | {"Device Speed": speed}]})
    assert devices.dongle_is_slow(tree) is slow
    assert devices.dongle_is_slow(plistlib.dumps({})) is False


def test_frozen_picture_is_not_good(fake):
    live = fake(*[(1.0, i) for i in range(5)], *[(1.0, 9)] * 20)
    assert live.received == 25
    assert live.next().t - live.good_at > 0.3


def test_unlocked_picture_is_not_good(fake):
    live = fake(*[(0.1, i) for i in range(10)])
    assert live.received == 10 and live.good_at is None


def test_ended_or_garbled_stream_stops_cleanly(fake):
    live = fake((1.0, 1), after="sys.stdout.buffer.write(b'x' * 99)")
    t = live.next().t
    start = time.monotonic()
    assert live.next(t, timeout=5) is None and time.monotonic() - start < 1


def test_a_dongle_still_on_usb_2_does_not_stop_the_video_check(monkeypatch):
    """It starts there, and only the video bridge can move it to USB 3."""
    monkeypatch.setattr(devices, "dongle_is_slow", lambda: True)
    monkeypatch.setattr(catalog, "BRIDGE", Path(__file__))
    assert catalog.problems(catalog.BY_KEY["video"], frozenset({"dongle"})) == []
