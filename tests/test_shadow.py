import json
import math
import re
import subprocess
import sys

import cv2
import numpy as np
import pytest
from test_radio import ROOT

from fpv_autopilot import shadow
from fpv_autopilot.flow import Motion
from fpv_autopilot.hover import FOCAL_PX, tilt_for_stick
from fpv_autopilot.motion import ROTATION_GAIN

FPS, LAG = 60, 0.105


def wobble(t):
    return 60 * np.sin(1.1 * t) + 40 * np.sin(0.37 * t + 1), 50 * np.sin(0.9 * t + 2) + 40 * np.sin(0.23 * t)


def flight(seconds=60, sign=1.0, throttle=1250.0, turn=0.1):
    """A quad that speeds up the way its pilot leans it, 2 m from a wall, while it rotates by itself."""
    t = np.arange(0, seconds, 1 / FPS)
    right, forward = wobble(t)
    speed = np.zeros((len(t), 2))
    for i in range(1, len(t)):
        lean = np.radians([tilt_for_stick(right[i]), tilt_for_stick(forward[i])])
        speed[i] = speed[i - 1] + (9.81 / 2 * lean - 0.5 * speed[i - 1]) / FPS
    att = np.stack([turn * np.sin(3 * t), turn * np.sin(4 * t + 1), turn * np.sin(2 * t)], 1)
    spin = np.diff(att, axis=0, prepend=att[:1]) @ ROTATION_GAIN.T
    rng = np.random.default_rng(0)
    motions = [Motion(d[0] - sign * v[0] * FOCAL_PX / FPS + e[0], d[1] + e[1], d[2], math.exp(sign * v[1] / FPS), 99, 99)
               for d, v, e in zip(spin, speed, rng.normal(0, 0.05, (len(t), 2)))]
    k = np.arange(0, len(t), 6)
    rec = shadow.Recording(np.column_stack([t[k] + LAG, att[k]]),
                           np.column_stack([t, 1500 + right, 1500 + forward, np.full(len(t), throttle), np.full(len(t), 1500)]),
                           np.array([[0.0, 1.0]]))
    return rec, t, motions


def test_corrections_that_point_the_right_way_are_recognised():
    rec, t, motions = flight()
    result = shadow.replay(rec, t, motions)
    for axis in (0, 1):
        r, n = shadow.response(rec, result, axis)
        assert r > 0.8 and n > 40
    fast = np.abs(result.drift[:, 0]) > 10
    assert fast.sum() > 50 and (np.sign(result.command[fast, 0]) == np.sign(result.drift[fast, 0])).mean() > 0.8


def test_corrections_that_point_the_wrong_way_are_recognised():
    rec, t, motions = flight(sign=-1.0)
    result = shadow.replay(rec, t, motions)
    assert all(shadow.response(rec, result, axis)[0] < -0.8 for axis in (0, 1))


def test_nothing_is_judged_on_the_ground():
    rec, t, motions = flight(throttle=988)
    result = shadow.replay(rec, t, motions)
    assert not rec.flying(result.t).any() and shadow.response(rec, result, 0) is None


def test_the_tilt_delay_is_measured_and_used():
    rec, t, motions = flight()
    lag, fit = shadow.measure_lag(rec, t, motions)
    assert lag == pytest.approx(LAG, abs=0.01) and fit > 0.8
    right, wrong = (shadow.replay(rec, t, motions, lag=x).drift[:, 1].std() for x in (LAG, 0))
    assert right < wrong / 3
    assert shadow.measure_lag(*flight(turn=0.0)) is None


def test_the_replay_never_looks_ahead():
    rec, t, motions = flight(seconds=20)
    whole, half = shadow.replay(rec, t, motions), shadow.replay(rec, t[:600], motions[:600])
    n = (half.t < 9.9).sum()
    assert n > 50 and np.array_equal(whole.command[:n], half.command[:n])


def test_gaps_that_would_cut_the_motors_are_found():
    t = np.concatenate([np.arange(0, 2, 1 / FPS), np.arange(2.4, 5, 1 / FPS)])
    video, tracking = shadow.outages(t, np.ones(len(t), bool))
    assert len(video) == 1 and video[0][1] == pytest.approx(0.4, abs=0.02) and not tracking
    video, tracking = shadow.outages(t, ~((t > 3) & (t < 3.8)))
    assert len(video) == len(tracking) == 1 and tracking[0][0] == pytest.approx(3, abs=0.02)


def write(path, attitudes, seen, armed):
    lines = [{"t": 100.0, "event": "start"}]
    for a, s, on in zip(attitudes, seen, armed):
        lines.append({"t": s, "event": "status", "status": {"armed": on, "quad_seen": s, "telemetry": {
            "30": {"roll": a, "pitch": 0.0, "yaw": 0.0}}}})
        lines.append({"t": s, "event": "sticks", "read": s, "ch": [1500, 1500, 1200, 1500, 988], "on": []})
    path.write_text("\n".join(map(json.dumps, lines)) + '\n{"t": 9')


def test_repeated_tilt_data_and_a_torn_last_line(tmp_path):
    write(tmp_path / "a.jsonl", [0.1, 0.1, 0.2, 0.2, 0.2], [101, 101.05, 101.1, 101.15, 101.3], [False, False, True, True, True])
    rec, zero = shadow.load(tmp_path / "a.jsonl")
    assert zero == 100 and rec.attitude[:, 0] == pytest.approx([1, 1.1, 1.3])
    assert list(rec.flying(np.array([0.5, 1.05, 1.2]))) == [False, False, True]


def test_the_tool_reads_a_recording(tmp_path):
    write(tmp_path / "relay_test.jsonl", [i / 100 for i in range(20)], [100.5 + i / 10 for i in range(20)], [False] * 20)
    writer = cv2.VideoWriter(str(tmp_path / "relay_test.mkv"), cv2.CAP_FFMPEG, cv2.VideoWriter_fourcc(*"MJPG"), 60, (720, 480))
    scene = cv2.resize(np.random.default_rng(0).integers(0, 255, (40, 60, 3), np.uint8), (720, 480))
    for _ in range(120):
        writer.write(scene)
    writer.release()
    (tmp_path / "relay_test.times").write_text("\n".join(str(100.5 + i / 60) for i in range(120)))
    out = subprocess.run([sys.executable, str(ROOT / "tools/shadow.py"), str(tmp_path / "relay_test.jsonl")], capture_output=True, text=True)
    for made in (ROOT / "out/shadow").glob("relay_test.*"):
        made.unlink()
    assert out.returncode == 0, out.stderr
    assert "not enough flying" in out.stdout and "100.0% trackable" not in out.stdout and "lost long enough to cut the motors: 0" in out.stdout


def test_shadow_mode_cannot_transmit():
    for name in ("fpv_autopilot/shadow.py", "tools/shadow.py"):
        assert not re.search(r"import.*\b(radio|relay)\b|open_serial|RadioProcess|serial", (ROOT / name).read_text()), name
