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

from fpv_autopilot.frames import Frame
from fpv_autopilot.safety import ARM
from fpv_autopilot.video_feed import VideoFeed, flow_lines, follow, load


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


def test_every_picture_with_a_signal_is_followed():
    seen, reports = [], []
    why = follow(lambda: Pictures(picture(i % 100, good=i % 3 > 0) for i in range(600)), lambda: False, reports.append, seen.append)
    assert why == "the video bridge stopped" and len(seen) == 400 and all(f.good for f in seen)
    assert reports[-1]["fps"] > 0


def test_motion_is_saved_with_its_time_and_a_torn_last_line_is_left_out(tmp_path):
    path, sent, noise = tmp_path / "a.flow", [], cv2.resize(np.random.default_rng(0).integers(0, 255, (40, 60, 3), np.uint8), (720, 480))
    with path.open("w") as f:
        each = flow_lines(sent.append, f.write)
        for i, t in enumerate((100, 100 + 1 / 60, 100 + 2 / 60, 101)):
            each(Frame(t, np.roll(noise, 4 * i, axis=1)))
        f.write("102.0 1 2")
    times, motions = load(path)
    assert times == pytest.approx([100, 100 + 1 / 60, 100 + 2 / 60, 101], abs=1e-5)
    assert [m is None for m in motions] == [True, False, False, True]  # nothing to compare with at first, and after a gap
    assert motions[1].dx == pytest.approx(2, abs=0.1) and sent[1]["flow"][1] == pytest.approx(motions[1].dx, abs=1e-3)


def test_a_bad_path_is_reported(tmp_path):
    (tmp_path / "a.flow").mkdir()
    feed = VideoFeed(tmp_path / "a.flow", "--test-card")
    feed.process.wait(20)
    time.sleep(0.2)
    assert "directory" in feed.state()
    feed.close()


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


def feed_of(r):
    for pid in children(r.process.pid):
        if "video_feed" in subprocess.run(["ps", "-o", "command=", "-p", str(pid)], capture_output=True, text=True).stdout:
            return pid
    pytest.fail("no video process is running")


def events(r):
    path = next(r.logs.glob("*.jsonl"))
    return path.with_suffix(".flow"), [json.loads(line) for line in path.read_text().splitlines()]


@built
def test_the_relay_saves_motion_on_the_clock_of_the_sticks_and_no_video(relay):  # noqa: F811
    r = relay("--fly", "--video", "test-card")
    r.hover()
    time.sleep(3)
    r.put(REST)
    r.until(lambda ch: ch[ARM] < 1200)
    r.type(b"q")
    out = r.process.communicate(timeout=20)[0]
    path, log = events(r)
    times, motions = load(path)
    sticks = [e["read"] for e in log if e["event"] == "sticks"]
    assert "(video ended)" in out and len(times) > 150 and sum(m is not None for m in motions) > 140 and not list(r.logs.glob("*.mkv"))
    assert times[0] < sticks[0] < sticks[-1] < times[-1] < time.monotonic()
    assert np.median(np.diff(times)) == pytest.approx(1 / 59.94, abs=0.002)
    assert any(e["event"] == "video" and e.get("fps", 0) > 50 for e in log)


@built
@pytest.mark.parametrize("sig", [signal.SIGSTOP, signal.SIGKILL])
def test_a_frozen_or_dead_video_process_does_not_touch_the_sticks(relay, sig):  # noqa: F811
    r = relay("--fly", "--video", "test-card")
    r.hover()
    pid, t = feed_of(r), time.monotonic()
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
def test_a_killed_relay_leaves_readable_motion_and_no_process(relay):  # noqa: F811
    r = relay("--fly", "--video", "test-card")
    r.hover()
    time.sleep(2)
    pid = feed_of(r)
    bridge = children(pid)
    r.process.kill()
    assert bridge and gone(pid) and all(gone(b) for b in bridge)
    assert len(load(events(r)[0])[0]) > 100


def gives_up(*frames):
    live = Pictures(frames)
    live.process = type("P", (), {"poll": lambda _: None if live.frames else 3, "returncode": 3})()
    return live


def test_it_goes_on_after_the_stream_gave_up():
    seen, sources = [], [gives_up(picture(1), picture(2)), gives_up(picture(60)), Pictures([picture(90)])]
    assert follow(lambda: sources.pop(0), lambda: False, lambda r: None, seen.append) == "the video bridge stopped"
    assert [round((f.t - 100) * 60) for f in seen] == [1, 2, 60, 90]


def test_a_stream_that_never_recovers_is_named():
    starts = []
    why = follow(lambda: starts.append(1) or gives_up(picture(len(starts))), lambda: False, lambda r: None, lambda f: None)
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
