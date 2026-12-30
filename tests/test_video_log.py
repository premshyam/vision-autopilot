import json
import os
import signal
import subprocess
import sys
import time

import cv2
import numpy as np
import pytest
from test_live_video import built
from test_radio import assert_cut
from test_relay import HOVER, REST, relay  # noqa: F401

from fpv_autopilot.flow import Likeness
from fpv_autopilot.frames import Frame
from fpv_autopilot.safety import ARM
from fpv_autopilot.video_log import VideoLog, record


class Pictures:
    """Hands out the given frames, then ends."""
    skipped = 0

    def __init__(self, frames):
        self.frames = list(frames)
        self.process = type("P", (), {"poll": lambda _: None if self.frames else 0, "returncode": 0})()

    def close(self):
        pass

    def next(self, after, timeout):
        time.sleep(0.002)
        return self.frames.pop(0) if self.frames else None


def picture(i, good=True):
    return Frame(100 + i / 60, np.full((48, 64, 3), i * 2, np.uint8), good)


def read(path):
    cap, out = cv2.VideoCapture(str(path)), []
    while (got := cap.read())[0]:
        out.append(got[1].mean())
    return out, [float(t) for t in path.with_suffix(".times").read_text().split()]


def test_each_picture_has_its_time_and_unlocked_ones_are_left_out(tmp_path):
    path = tmp_path / "a.mkv"
    why = record(path, lambda: Pictures(picture(i, good=i % 3 > 0) for i in range(90)), lambda: False, lambda r: None, min_free=0)
    pictures, times = read(path)
    kept = [i for i in range(90) if i % 3]
    assert why == "the video bridge stopped"
    assert times == pytest.approx([100 + i / 60 for i in kept], abs=1e-5)
    assert pictures == pytest.approx([i * 2 for i in kept], abs=2)


@pytest.mark.parametrize("limits,why", [({"max_bytes": 1, "min_free": 0}, "size limit"), ({"min_free": 1 << 62}, "almost full")])
def test_it_stops_before_filling_the_disk(tmp_path, limits, why):
    assert why in record(tmp_path / "a.mkv", lambda: Pictures(picture(i % 100) for i in range(2000)), lambda: False, lambda r: None, **limits)


def test_a_bad_path_is_reported_not_raised(tmp_path):
    (tmp_path / "a.times").mkdir()
    assert "directory" in record(tmp_path / "a.mkv", lambda: Pictures([picture(1)]), lambda: False, lambda r: None)


def children(pid):
    return [int(p) for p in subprocess.run(["pgrep", "-P", str(pid)], capture_output=True, text=True).stdout.split()]


def gone(pid, timeout=10):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        time.sleep(0.05)
    return False


def recorder_of(r):
    for pid in children(r.process.pid):
        if "video_log" in subprocess.run(["ps", "-o", "command=", "-p", str(pid)], capture_output=True, text=True).stdout:
            return pid
    pytest.fail("no video recorder is running")


def events(r):
    path = next(r.logs.glob("*.jsonl"))
    return path.with_suffix(".mkv"), [json.loads(line) for line in path.read_text().splitlines()]


@built
def test_the_relay_records_video_on_the_clock_of_the_sticks(relay):  # noqa: F811
    r = relay("--fly", "--video", "test-card")
    r.hover()
    time.sleep(3)
    r.put(REST)
    r.until(lambda ch: ch[ARM] < 1200)
    r.type(b"q")
    out = r.process.communicate(timeout=20)[0]
    path, log = events(r)
    pictures, times = read(path)
    sticks = [e["read"] for e in log if e["event"] == "sticks"]
    assert "(video saved)" in out and len(pictures) == len(times) > 150
    assert times[0] < sticks[0] < sticks[-1] < times[-1] < time.monotonic()
    assert np.median(np.diff(times)) == pytest.approx(1 / 59.94, abs=0.002)
    assert any(e["event"] == "video" and e.get("fps", 0) > 50 for e in log)


@built
@pytest.mark.parametrize("sig", [signal.SIGSTOP, signal.SIGKILL])
def test_a_frozen_or_dead_video_recorder_does_not_touch_the_sticks(relay, sig):  # noqa: F811
    r = relay("--fly", "--video", "test-card")
    r.hover()
    pid, t = recorder_of(r), time.monotonic()
    os.kill(pid, sig)
    time.sleep(3)
    assert all(r.nomad.armed(t))
    r.put(HOVER.replace("1250", "1300"))
    r.until(lambda ch: ch[2] > 1290, timeout=0.5)
    t = time.monotonic()
    r.type(b"q")
    assert "VIDEO STOPPED" in r.process.communicate(timeout=20)[0]
    assert_cut(r.nomad, t, within=0.25)
    assert gone(pid)


@built
def test_a_killed_relay_leaves_a_readable_video_and_no_process(relay):  # noqa: F811
    r = relay("--fly", "--video", "test-card")
    r.hover()
    time.sleep(2)
    pid = recorder_of(r)
    bridge = children(pid)
    r.process.kill()
    assert bridge and gone(pid) and all(gone(b) for b in bridge)
    pictures, times = read(events(r)[0])
    assert len(pictures) == len(times) > 100


@built
def test_a_killed_recorder_still_leaves_a_readable_video(tmp_path):
    log = VideoLog(tmp_path / "a.mkv", "--test-card")
    time.sleep(4)
    log.process.kill()
    log.close()
    pictures, times = read(log.path)
    assert "STOPPED" in log.state() and 100 < len(pictures) and abs(len(times) - len(pictures)) < 60


def gives_up(*frames):
    live = Pictures(frames)
    live.process = type("P", (), {"poll": lambda _: None if live.frames else 3, "returncode": 3})()
    return live


def test_recording_goes_on_in_the_same_file_after_the_stream_gave_up(tmp_path):
    path, sources = tmp_path / "a.mkv", [gives_up(picture(1), picture(2)), gives_up(picture(60)), Pictures([picture(90)])]
    assert record(path, lambda: sources.pop(0), lambda: False, lambda r: None, min_free=0) == "the video bridge stopped"
    pictures, times = read(path)
    assert times == pytest.approx([100 + i / 60 for i in (1, 2, 60, 90)], abs=1e-5) and pictures == pytest.approx([2, 4, 120, 180], abs=2)


def test_a_stream_that_never_recovers_is_named(tmp_path):
    starts = []
    why = record(tmp_path / "a.mkv", lambda: starts.append(1) or gives_up(picture(len(starts))), lambda: False, lambda r: None, min_free=0)
    assert "kept stalling" in why and len(starts) == 21


@pytest.mark.parametrize("exits,shown", [("sys.exit(3)", "kept stalling"), ("sys.exit(1)", "bridge stopped")])
def test_without_steady_video_the_radio_never_starts(relay, tmp_path, monkeypatch, exits, shown):  # noqa: F811
    bridge = tmp_path / "bridge"
    bridge.write_text(f"#!{sys.executable}\nimport sys, time\ntime.sleep(0.1)\n{exits}\n")
    bridge.chmod(0o755)
    monkeypatch.setenv("VIDEO_BRIDGE", str(bridge))
    r = relay("--fly", "--video", "test-card")
    out = r.process.communicate(timeout=20)[0]
    assert "no steady video" in out and shown in out and not r.nomad.frames


def test_likeness_notices_a_hand_but_not_light_or_a_slow_drift():
    room = cv2.GaussianBlur(np.random.default_rng(3).integers(0, 255, (480, 900, 3), np.uint8), (0, 0), 40)
    room = cv2.normalize(room, None, 0, 200, cv2.NORM_MINMAX)
    hand = np.full((480, 720, 3), 120, np.uint8)
    hand[200:, 300:] = 160
    likeness, t = Likeness(), 0.0
    for i in range(90):
        t += 1 / 60
        assert likeness.update(t, cv2.convertScaleAbs(room[:, i:i + 720], alpha=1 - i / 300)) > 0.8
    assert likeness.update(t + 1 / 60, hand) < 0.5
    likeness.reset()
    assert likeness.update(t + 2 / 60, hand) > 0.99
