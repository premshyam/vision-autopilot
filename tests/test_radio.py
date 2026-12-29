import json
import os
import pty
import signal
import struct
import subprocess
import sys
import threading
import time
import tty
from pathlib import Path

import pytest

from fpv_autopilot import crsf
from fpv_autopilot.radio import Radio, Request, open_serial
from fpv_autopilot.safety import ARM, THROTTLE, Command, Health, SafetyGate

ROOT = Path(__file__).resolve().parents[1]
ENV = os.environ | {"PYTHONPATH": str(ROOT)}


class FakeNomad:
    """The far end of a pseudo serial port: records channel frames and sends attitude at 10 Hz."""

    def __init__(self, talking=True):
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.path = os.ttyname(self.slave)
        os.set_blocking(self.master, False)
        self.frames, self.parser, self.talking, self.running = [], crsf.Parser(), talking, True
        self.thread = threading.Thread(target=self._run)
        self.thread.start()

    def _run(self):
        sent = 0
        while self.running:
            now = time.monotonic()
            try:
                for ftype, p in self.parser.feed(os.read(self.master, 4096)):
                    if ftype == crsf.RC_CHANNELS:
                        bits = int.from_bytes(p, "little")
                        ch = [round((bits >> 11 * i & 0x7FF) / 1.6 - 620 + 1500) for i in range(16)]
                        self.frames.append((now, ch))
            except OSError:
                pass
            if self.talking and now - sent > 0.1:
                sent = now
                os.write(self.master, crsf.frame(crsf.ATTITUDE, struct.pack(">3h", 0, 0, 0), 0xC8))
            time.sleep(0.002)

    def armed(self, since=0.0):
        return [ch[ARM] > 1800 for t, ch in list(self.frames) if t >= since]

    def wait_hover(self):
        end = time.monotonic() + 10
        while time.monotonic() < end:
            if self.frames and self.frames[-1][1][ARM] > 1800 and self.frames[-1][1][THROTTLE] > 1200:
                return time.monotonic()
            time.sleep(0.01)
        pytest.fail("never reached hover")

    def close(self):
        self.running = False
        self.thread.join()
        os.close(self.master)
        os.close(self.slave)


@pytest.fixture
def nomad(tmp_path):
    n = FakeNomad()
    n.logs = str(tmp_path)
    yield n
    n.close()


@pytest.fixture
def start(nomad):
    started = []

    def go(*args):
        p = subprocess.Popen([sys.executable, str(ROOT / "tests/vision_stub.py"), nomad.path, *args], cwd=ROOT, env=ENV,
                             stdout=subprocess.PIPE, text=True, start_new_session=True)
        started.append(p)
        p.radio_pid = int(p.stdout.readline())
        return p

    yield go
    for p in started:
        for sig in (signal.SIGCONT, signal.SIGKILL):
            try:
                os.killpg(p.pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
        p.wait()
        p.stdout.close()


def assert_cut(nomad, since, within=0.2):
    assert not any(nomad.armed(since + within))
    late = [t - since for t, ch in list(nomad.frames) if t >= since and ch[ARM] > 1800]
    assert max(late, default=0) < within


def gone(pid):
    end = time.monotonic() + 3
    while time.monotonic() < end:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        time.sleep(0.02)
    return False


def test_starts_disarmed_then_flies_at_the_right_rate(nomad, start):
    start()
    t = nomad.wait_hover()
    assert not any(nomad.armed()[:20])
    time.sleep(1)
    assert 40 <= sum(t <= at < t + 1 for at, _ in nomad.frames) <= 55
    assert all(nomad.armed(t))


def test_frozen_vision_program_disarms_and_keeps_sending(nomad, start):
    p = start()
    t = nomad.wait_hover()
    os.kill(p.pid, signal.SIGSTOP)
    time.sleep(12)
    assert_cut(nomad, t)
    assert len(nomad.armed(t + 11)) > 30
    os.kill(p.pid, signal.SIGCONT)
    time.sleep(0.5)
    assert_cut(nomad, t)


@pytest.mark.parametrize("sig", [signal.SIGKILL, signal.SIGHUP, signal.SIGINT])
def test_dead_vision_program_disarms_then_stops(nomad, start, sig):
    p = start()
    t = nomad.wait_hover()
    (os.kill if sig == signal.SIGKILL else os.killpg)(p.pid, sig)
    p.wait(5)
    assert gone(p.radio_pid)
    assert_cut(nomad, t)
    assert len(nomad.armed(t)) - sum(nomad.armed(t)) >= 20


@pytest.mark.parametrize("how", ["kill", "quit"])
def test_kill_and_quit_disarm(nomad, start, how):
    start(how)
    nomad.wait_hover()
    time.sleep(2)
    assert not any(nomad.armed()[-20:])


def test_radio_process_terminated_disarms(nomad, start):
    p = start()
    t = nomad.wait_hover()
    os.kill(p.radio_pid, signal.SIGTERM)
    time.sleep(1)
    assert_cut(nomad, t)
    assert len(nomad.armed(t)) - sum(nomad.armed(t)) >= 20


def test_silent_quad_disarms(nomad, start):
    start()
    t = nomad.wait_hover()
    nomad.talking = False
    time.sleep(2.5)
    assert_cut(nomad, t, within=1.9)


@pytest.mark.parametrize("first", [Request(), Request(kill=True), Request(reset=True)])
def test_a_message_without_the_switch_never_allows_arming(first):
    gate = SafetyGate()
    for i, r in enumerate((first, *[Request(True, Command(0))] * 5)):
        t = 1 + i / 50
        if r.reset:
            gate.reset()
        assert gate.step(t, r.arm, Command(t), Health(t, t, t))[ARM] < 1200


def test_port_is_exclusive_and_unplugging_is_noticed():
    master, slave = pty.openpty()
    radio = Radio(open_serial(os.ttyname(slave)))
    with pytest.raises(OSError):
        open_serial(os.ttyname(slave))
    radio.poll(1.0)
    assert radio.alive and radio.quad_seen is None
    os.write(master, crsf.frame(crsf.LINK, bytes(10), 0xC8))
    time.sleep(0.05)
    radio.poll(2.0)
    assert crsf.LINK in radio.state and radio.quad_seen is None
    os.close(slave)
    os.close(master)
    radio.poll(3.0)
    radio.send([1500] * 16)
    assert not radio.alive
    radio.close()


def drain(fd):
    try:
        while os.read(fd, 1024):
            pass
    except OSError:
        pass


def bench(nomad, *args):
    master, slave = pty.openpty()
    threading.Thread(target=drain, args=(master,), daemon=True).start()
    p = subprocess.Popen([sys.executable, str(ROOT / "tools/bench.py"), nomad.path, "--log-dir", nomad.logs, *args], cwd=ROOT, stdin=slave,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    return p, master, slave


def test_bench_arms_at_zero_throttle_and_kills(nomad):
    p, master, slave = bench(nomad, "--allow-arm")
    os.write(master, b"PROPS OFF\n")
    time.sleep(2)
    assert nomad.frames and not any(nomad.armed())
    os.write(master, b"a")
    time.sleep(0.5)
    assert nomad.armed()[-1]
    os.write(master, b" ")
    t = time.monotonic()
    time.sleep(0.5)
    assert_cut(nomad, t)
    os.write(master, b"q")
    out = p.communicate(timeout=10)[0]
    assert "exit code 0" in out, out
    log = [json.loads(line) for line in (Path(nomad.logs) / "bench.jsonl").read_text().splitlines()]
    assert [e["key"] for e in log if e["event"] == "key"] == ["a", " ", "q"]
    states = [(e["status"]["armed"], e["status"]["fault"]) for e in log if e["event"] == "status"]
    assert (True, None) in states and states[-1] == (False, "kill key")
    assert log[0]["event"] == "start" and log[-1]["event"] == "stop"
    report = subprocess.run([sys.executable, str(ROOT / "tools/bench_report.py"), nomad.logs], capture_output=True,
                            text=True, check=True).stdout
    assert "armed True" in report and "fault kill key" in report and "longest" in report
    assert all(ch[THROTTLE] <= 1001 and ch[:2] == [1500, 1500] for _, ch in nomad.frames)
    os.close(slave)


@pytest.mark.parametrize("key", [b"f", b"x"])
def test_bench_freeze_and_crash_keys_disarm(nomad, key):
    p, master, slave = bench(nomad, "--allow-arm")
    os.write(master, b"PROPS OFF\n")
    time.sleep(2)
    os.write(master, b"a")
    time.sleep(0.5)
    assert nomad.armed()[-1]
    os.write(master, key)
    t = time.monotonic()
    time.sleep(1.5)
    assert_cut(nomad, t)
    assert len(nomad.armed(t)) >= 20
    p.kill()
    p.communicate(timeout=10)
    os.close(slave)


def test_bench_disarms_itself_after_ten_seconds(nomad):
    p, master, slave = bench(nomad, "--allow-arm")
    os.write(master, b"PROPS OFF\n")
    time.sleep(2)
    os.write(master, b"a")
    time.sleep(11)
    assert sum(nomad.armed()) > 400 and not any(nomad.armed()[-20:])
    os.write(master, b"q")
    p.communicate(timeout=10)
    os.close(slave)


def test_bench_log_rotates(nomad):
    log = Path(nomad.logs) / "bench.jsonl"
    for name in ("", ".1", ".2", ".3", ".4"):
        log.with_name(log.name + name).write_text(('{"t": 0, "event": "old"}\n' * 40000)[:999_975])
    p, master, slave = bench(nomad)
    time.sleep(2)
    os.write(master, b"q")
    p.communicate(timeout=10)
    os.close(slave)
    files = list(Path(nomad.logs).iterdir())
    assert len(files) == 5 and sum(f.stat().st_size for f in files) <= 5_000_000
    assert '"stop"' in log.read_text()


def test_bench_cannot_arm_without_the_flag(nomad):
    p, master, slave = bench(nomad)
    time.sleep(2)
    os.write(master, b"a")
    time.sleep(0.5)
    os.write(master, b"q")
    p.communicate(timeout=10)
    assert nomad.frames and not any(nomad.armed())
    os.close(slave)
