import json
import os
import pty
import signal
import subprocess
import sys
import threading
import time
from dataclasses import replace

import pytest
from test_radio import ROOT, FakeNomad, assert_cut, drain

from fpv_autopilot.pocket import Sticks
from fpv_autopilot.relay import BENCH, FLY, Recorder, command
from fpv_autopilot.safety import ANGLE, ARM, MIN, THROTTLE, TURTLE, Command, Health, Limits, SafetyGate

REST, ARMED, HOVER = "1500 1500 988 1500 0", "1500 1500 988 1500 1", "1550 1480 1250 1520 1"


class Relay:
    def __init__(self, tmp_path, *args, word, stdout=subprocess.PIPE):
        self.nomad, self.control, self.logs = FakeNomad(), tmp_path / "control", tmp_path / "logs"
        self.put(REST)
        self.master, slave = pty.openpty()
        threading.Thread(target=drain, args=(self.master,), daemon=True).start()
        self.process = subprocess.Popen(
            [sys.executable, str(ROOT / "tests/relay_stub.py"), str(self.control), self.nomad.path, "--log-dir",
             str(self.logs), *args], cwd=ROOT, stdin=slave, stdout=stdout, stderr=subprocess.STDOUT, text=True, env=os.environ | {"TERM": "xterm-256color"})
        self.slave = slave
        self.type(word.encode() + b"\n")

    def put(self, text):
        temporary = self.control.with_suffix(".new")
        temporary.write_text(text)
        os.replace(temporary, self.control)

    def type(self, keys):
        os.write(self.master, keys)

    def until(self, check, timeout=10):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.nomad.frames and check(self.nomad.frames[-1][1]):
                return time.monotonic()
            time.sleep(0.01)
        pytest.fail(f"never happened; last {self.nomad.frames[-1:]}")

    def arm(self):
        self.until(lambda ch: ch[ARM] < 1200, timeout=30)
        time.sleep(0.5)
        self.put(ARMED)
        return self.until(lambda ch: ch[ARM] > 1800)

    def hover(self):
        self.arm()
        self.put(HOVER)
        return self.until(lambda ch: ch[THROTTLE] > 1200)

    def log(self):
        return [json.loads(line) for line in next(self.logs.glob("*.jsonl")).read_text().splitlines()]

    def close(self):
        if self.process.poll() is None:
            self.process.kill()
        self.process.communicate()
        self.nomad.close()
        os.close(self.slave)


@pytest.fixture
def relay(tmp_path):
    made = []

    def go(*args, word="", **kwargs):
        made.append(Relay(tmp_path, *args, word=word, **kwargs))
        return made[-1]
    yield go
    for r in made:
        r.close()


def test_sticks_become_a_command_dated_when_they_were_read():
    c = command(Sticks(7.0, (1550, 1480, 1250, 1520, 0, 0, 0, 0), (False,) * 24))
    assert (c.t, c.roll, c.pitch, c.throttle, c.yaw) == (7.0, 50, -20, 1250, 20)


def test_only_stick_range_and_age_differ_from_the_autopilots_limits():
    auto = Limits()
    assert (auto.tilt_us, auto.yaw_us, auto.throttle_us, auto.command_s) == (200, 100, 1400, 0.1)
    assert replace(FLY, tilt_us=auto.tilt_us, yaw_us=auto.yaw_us, throttle_us=auto.throttle_us,
                   command_s=auto.command_s) == auto
    assert BENCH == replace(FLY, throttle_us=MIN, command_s=0.2)


@pytest.mark.parametrize("limits,age,armed", [(BENCH, 0.18, True), (BENCH, 0.22, False), (FLY, 0.13, True), (FLY, 0.17, False)])
def test_how_old_the_sticks_may_be(limits, age, armed):
    gate, t = SafetyGate(limits), 10.0
    for arm in (False, True):
        t += 0.02
        gate.step(t, arm, Command(t), Health(t, t, t))
    read = t
    while t < read + age:
        t += 0.01
        channels = gate.step(t, True, Command(read), Health(t, t, t))
    assert (channels[ARM] > 1800) == armed


def test_the_pilots_sticks_reach_the_quad_and_are_recorded(relay):
    r = relay("--fly")
    r.hover()
    time.sleep(0.5)
    ch = r.nomad.frames[-1][1]
    assert ch[:4] == pytest.approx([1550, 1480, 1250, 1520], abs=1) and ch[ANGLE] > 1800 and ch[TURTLE] < 1200
    r.put("2012 988 2012 2012 1")
    time.sleep(0.3)
    assert r.nomad.frames[-1][1][:4] == pytest.approx([2012, 988, 2012, 2012], abs=1)
    r.put(REST)
    r.until(lambda ch: ch[ARM] < 1200)
    r.type(b"q")
    out = r.process.communicate(timeout=10)[0]
    log = r.log()
    assert "ended: q pressed" in out and r.process.returncode == 0
    assert log[0]["event"] == "start" and log[-1]["event"] == "stop"
    assert any(e["event"] == "sticks" and e["ch"][2] == 1250 and e["on"] == [10] for e in log)
    assert any(e["event"] == "status" and e["status"]["armed"] and "30" in e["status"]["telemetry"] for e in log)


def test_bench_mode_never_leaves_minimum_throttle(relay):
    r = relay(word="")
    r.arm()
    r.put("1500 1500 2012 1500 1")
    time.sleep(0.5)
    assert r.nomad.armed()[-1] and max(ch[THROTTLE] for _, ch in r.nomad.frames) <= 1001


@pytest.mark.parametrize("args,word", [((), "n"), (("--fly",), "no"), (("--fly",), "q")])
def test_cancelling_transmits_nothing(relay, args, word):
    r = relay(*args, word=word)
    assert "not confirmed" in r.process.communicate(timeout=10)[0] and not r.nomad.frames


@pytest.mark.parametrize("talking", [True, False])
def test_a_silent_nomad_is_pointed_out(relay, monkeypatch, talking):
    real = FakeNomad
    monkeypatch.setitem(globals(), "FakeNomad", lambda: real(talking))
    r = relay("--fly")
    r.until(lambda ch: True)
    time.sleep(6)
    r.type(b"q")
    assert ("NOMAD SILENT" in r.process.communicate(timeout=10)[0]) != talking


def test_flying_over_bluetooth_is_refused(relay, tmp_path):
    (tmp_path / "only_bluetooth").touch()
    r = relay("--fly")
    assert "Bluetooth isn't allowed" in r.process.communicate(timeout=10)[0] and not r.nomad.frames


def test_starting_with_the_arm_switch_on_does_not_arm(relay, tmp_path):
    r = relay("--fly", word="n")
    r.process.communicate(timeout=10)
    r.put(ARMED)
    master, slave = pty.openpty()
    threading.Thread(target=drain, args=(master,), daemon=True).start()
    p = subprocess.Popen([sys.executable, str(ROOT / "tests/relay_stub.py"), str(r.control), r.nomad.path, "--fly",
                          "--log-dir", str(tmp_path / "two")], cwd=ROOT, stdin=slave, stdout=subprocess.DEVNULL)
    os.write(master, b"FLY\n")
    r.until(lambda ch: True)
    time.sleep(1.5)
    assert not any(r.nomad.armed())
    os.write(master, b"q")
    p.wait(10)
    os.close(slave)


@pytest.mark.parametrize("how", ["unplugged", "silent"])
def test_losing_the_pocket_cuts_the_motors(relay, how):
    r = relay("--fly")
    r.hover()
    r.put(how)
    t = time.monotonic()
    time.sleep(1)
    assert_cut(r.nomad, t, within=0.25)
    if how == "unplugged":
        assert "disconnected" in r.process.communicate(timeout=10)[0]
    else:
        r.put(HOVER)
        time.sleep(0.5)
        assert_cut(r.nomad, t, within=0.25)


@pytest.mark.parametrize("sig", [signal.SIGSTOP, signal.SIGKILL, signal.SIGINT, signal.SIGTERM])
def test_a_frozen_or_dead_relay_cuts_the_motors(relay, sig):
    r = relay("--fly")
    r.hover()
    os.kill(r.process.pid, sig)
    t = time.monotonic()
    time.sleep(1)
    assert_cut(r.nomad, t, within=0.25)
    assert len(r.nomad.armed(t)) >= 20
    os.kill(r.process.pid, signal.SIGCONT) if sig == signal.SIGSTOP else None


@pytest.mark.parametrize("how", ["unplugged", "q"])
def test_the_recording_shows_the_disarm_at_the_end(relay, how):
    r = relay("--fly")
    r.hover()
    r.put(how) if how == "unplugged" else r.type(b"q")
    t = time.monotonic()
    r.process.communicate(timeout=10)
    assert_cut(r.nomad, t, within=0.25)
    states = [(e["t"], e["status"]) for e in r.log() if e["event"] == "status"]
    assert not states[-1][1]["armed"] and states[-1][1]["quad_seen"] > t + 0.3


def test_kill_key_stays_off_until_reset_and_switch_cycled(relay):
    r = relay("--fly")
    r.hover()
    r.type(b" ")
    t = time.monotonic()
    time.sleep(0.5)
    assert_cut(r.nomad, t)
    r.put(ARMED)
    time.sleep(0.3)
    r.type(b"r")
    time.sleep(0.3)
    assert not r.nomad.armed()[-1]
    r.put(REST)
    time.sleep(0.2)
    r.put(ARMED)
    r.until(lambda ch: ch[ARM] > 1800)


def test_recorder_stops_at_its_limit_and_survives_a_bad_disk(tmp_path):
    rec = Recorder(tmp_path / "a.jsonl", max_bytes=1000)
    for _ in range(100):
        rec.add("x", pad="y" * 50)
    rec.close()
    assert (tmp_path / "a.jsonl").stat().st_size <= 1000 and "limit" in rec.failed
    (tmp_path / "d").mkdir()
    rec = Recorder(tmp_path / "d")
    time.sleep(0.1)
    rec.add("x")
    rec.close()
    assert "stopped" in rec.failed


def test_the_reset_key_does_not_disarm_a_flying_quad(relay):
    r = relay("--fly")
    r.hover()
    t = time.monotonic()
    r.type(b"r")
    time.sleep(0.5)
    assert all(r.nomad.armed(t))
