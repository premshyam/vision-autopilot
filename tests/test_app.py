import asyncio
import os
import plistlib
import pty
import re
import select
import signal
import struct
import subprocess
import sys
import termios
import time
from fcntl import ioctl
from pathlib import Path

import pytest

from fpv_autopilot import app as app_module
from fpv_autopilot import bench_log, catalog, devices
from fpv_autopilot.app import VIEWS, Autopilot
from fpv_autopilot.pocket import Sticks

ROOT = Path(__file__).resolve().parents[1]
ALL = frozenset(k.key for k in devices.KINDS)


def screen(app):
    return "\n".join("".join(s.text for s in strip) for strip in app.screen._compositor.render_strips())


@pytest.fixture
def drive(monkeypatch, tmp_path):
    """Run keys through the app with chosen devices; returns the app, its last screen and what it launched."""
    monkeypatch.setattr(devices, "nomad_port", lambda: "/dev/fake")
    monkeypatch.setattr(catalog, "BRIDGE", ROOT)

    def go(*keys, plugged=frozenset(), size=(120, 34)):
        monkeypatch.setattr(devices, "connected", lambda: plugged)
        app, launched = Autopilot(), []
        app.launch = lambda name, args: launched.append(args)

        async def main():
            async with app.run_test(size=size, notifications=True) as pilot:
                await pilot.pause(0.2)
                for key in keys:
                    await pilot.press(key)
                await pilot.pause(0.3)
                return screen(app)
        text = asyncio.run(main())
        return app, text, launched
    return go


def test_first_screen_tells_a_newcomer_what_to_do(drive):
    for size in ((120, 34), (80, 24)):
        _, text, _ = drive(size=size)
        for words in ("1 Tools", "2 Devices", "3 Flights", "4 Bench runs", "Enter to run this tool", "? for help",
                      "Hover simulator", "Filter", "Go to", "Quit"):
            assert words in text, (size, words)


def test_what_spins_the_motors_is_never_cut_off(drive):
    for size in ((120, 34), (80, 24)):
        rows = drive(size=size)[1].splitlines()
        for name in ("Arming test", "Pocket relay"):
            assert any(name in r and "MOTORS" in r for r in rows), (size, name)
        assert any("Radio link" in r and "sends" in r for r in rows), size


def test_every_view_opens_and_escape_returns(drive):
    for i, view in enumerate(VIEWS, 1):
        app, text, _ = drive(str(i))
        assert app.view == view and VIEWS[view] in text
        assert drive(str(i), "escape")[0].view == "tools"


def test_help_opens_and_closes(drive):
    assert "Moving around" in drive("question_mark")[1]
    assert "Moving around" not in drive("question_mark", "escape")[1]


def test_filter_and_go_to(drive):
    app, text, _ = drive("slash", *"pocket", "enter")
    assert {"sticks", "relay"} <= set(app.rows) and len(app.rows) < len(catalog.TOOLS)
    assert len(drive("slash", *"pocket", "enter", "escape")[0].rows) == len(catalog.TOOLS)
    assert "Nothing matches" in drive("slash", *"zzz")[1]
    assert drive("colon", *"dev", "enter")[0].view == "devices"
    assert drive("colon", *"arm", "enter")[0].chosen_key() == "arm"
    assert "No single match" in drive("colon", *"zzz", "enter")[1]


def test_typing_in_the_filter_never_launches_or_switches_view(drive):
    app, _, launched = drive("slash", *"4jq")
    assert app.view == "tools" and app.filter == "4jq" and not launched


def test_enter_runs_a_ready_tool(drive):
    assert drive("enter")[2] == [["hover_sim.py"]]


def test_a_tool_missing_its_device_explains_instead_of_starting(drive):
    _, text, launched = drive("colon", *"arm", "enter", "enter")
    assert not launched and "can't start yet" in text and "Nomad not found" in text


@pytest.mark.parametrize("key,name", [("arm", "Arming test"), ("relay", "Pocket relay"), ("hover", "Hover hold + height")])
def test_what_spins_the_motors_warns_and_asks_first(drive, key, name):
    go = ("colon", *key, "enter", "enter")
    for size in ((120, 34), (80, 24)):
        _, text, launched = drive(*go, plugged=ALL, size=size)
        assert "MOTORS WILL SPIN" in text and "Enter to start, Esc to cancel" in text and not launched
    assert drive(*go, "escape", plugged=ALL)[2] == []
    assert drive(*go, "enter", plugged=ALL)[2] == [[*catalog.BY_KEY[key].args(), "--confirmed"]]


class FakePocket:
    """alive goes False when lost is set; missing makes it impossible to open."""
    missing, lost, opened, closed = False, False, 0, 0

    def __init__(self):
        if FakePocket.missing:
            raise OSError
        FakePocket.opened += 1
        self.alive, self.wireless, self.unreadable = True, False, 0
        self.latest = Sticks(0.0, (1900.0, 1300.0, 1100.0, 1500.0, 988.0, 2012.0, 988.0, 988.0), tuple(i in (1, 4) for i in range(24)))

    def poll(self):
        self.alive = not FakePocket.lost

    def close(self):
        FakePocket.closed += 1


@pytest.fixture
def pocket(monkeypatch):
    monkeypatch.setattr(app_module, "Pocket", FakePocket)
    for name, value in {"missing": False, "lost": False, "opened": 0, "closed": 0}.items():
        monkeypatch.setattr(FakePocket, name, value)
    return FakePocket


@pytest.mark.parametrize("size", [(120, 34), (80, 24)])
def test_sticks_are_shown_live_inside_the_app(drive, pocket, size):
    go = ("colon", *"sticks", "enter", "enter")
    _, text, launched = drive(*go, plugged=ALL, size=size)
    assert not launched and text.count("●") == 2
    for words in ("roll", "1900", "1100", "ARM ON", "ANGLE ON", "other switches on: 13", "Esc", "Back"):
        assert words in text, words
    _, text, _ = drive(*go, "escape", plugged=ALL, size=size)
    assert "Hover simulator" in text and pocket.opened == pocket.closed == 2


def test_other_keys_and_newly_plugged_devices_are_harmless_while_sticks_are_shown(drive, pocket):
    app, text, _ = drive("colon", *"sticks", "enter", "enter", "slash", "2", "j", "colon", plugged=ALL)
    assert "roll" in text and "Filter" not in text and app.view == "tools"

    async def main():
        app = Autopilot()
        async with app.run_test(size=(80, 24)) as pilot:
            app.push_screen(app_module.LiveSticks())
            await pilot.pause(0.2)
            app.found(frozenset({"dongle"}))
            await pilot.pause(0.2)
            assert "roll" in screen(app)
            await pilot.press("escape")
            await pilot.pause(0.2)
            assert "● Dongle" in screen(app)
    asyncio.run(main())


def test_sticks_say_when_the_pocket_is_missing_or_lost(drive, pocket):
    go = ("colon", *"sticks", "enter", "enter")
    for name in ("missing", "lost"):
        pocket.missing = pocket.lost = False
        setattr(pocket, name, True)
        assert "No Pocket in joystick mode" in drive(*go, plugged=ALL)[1]
    assert pocket.opened == pocket.closed


def test_what_can_arm_is_marked_and_nothing_changes_the_nomad():
    for tool in catalog.TOOLS:
        args = tool.args()
        assert ("--allow-arm" in args or args[0] == "relay.py") == (tool.radio == catalog.ARMS)
        assert "--set" not in args and ("--fly" in args) == (tool.group == "Fly") and "--confirmed" not in args
        assert (args[0] in ("bench.py", "nomad_telemetry.py", "relay.py")) == (tool.radio != catalog.NOTHING)
        assert tool.radio != catalog.ARMS or ("Props on" if tool.group == "Fly" else "PROPS OFF") in " ".join(tool.steps)
        assert (ROOT / "tools" / args[0]).exists()
    assert "PROPS" in " ".join(catalog.BY_KEY["arm"].steps)


def test_the_app_itself_cannot_transmit():
    for name in ("app.py", "drawing.py", "pocket.py", "catalog.py", "devices.py", "bench_log.py"):
        text = (ROOT / "fpv_autopilot" / name).read_text()
        assert not re.search(r"import.*\b(radio|crsf|safety)\b|open_serial|RadioProcess", text), name


def test_devices_come_from_the_usb_tree():
    def node(kind=None, *children):
        ids = dict(zip(("idVendor", "idProduct"), kind.ids)) if kind else {}
        return ids | {"IORegistryEntryChildren": list(children)}
    nomad, pocket = devices.KINDS[:2]
    assert devices.connected(plistlib.dumps(node(None, node(nomad, node(pocket))))) == {"nomad", "pocket"}
    assert devices.connected(plistlib.dumps(node())) == devices.connected(b"") == frozenset()


def test_flights_are_matched_to_logs_by_day(tmp_path):
    video = tmp_path / "v" / "FPV_2026-12-26_13-12-30_A1.mp4"
    log = tmp_path / "l" / "quad" / "2026-12-26" / "btfl_007.01.csv"
    other = tmp_path / "l" / "quad" / "2026-12-25" / "btfl_001.01.csv"
    for p in (video, log, other):
        p.parent.mkdir(parents=True, exist_ok=True)
        p.touch()
    (tmp_path / "v" / "folder.mp4").mkdir()
    flight, = catalog.flights(tmp_path / "v", tmp_path / "l")
    assert flight.args() == ["flow_vs_gyro.py", str(video), str(log)]


def test_damaged_and_missing_bench_logs_are_survivable(tmp_path):
    assert bench_log.load_runs(tmp_path) == []
    (tmp_path / "bench.jsonl").write_text('{"t": 1, "event": "stop", "exit_code": 0}\nhalf a li\n'
                                          '{"t": 2, "event": "start", "wall": 1, "allow_arm": false}\n')
    runs = bench_log.load_runs(tmp_path)
    assert len(runs) == 2 and all(bench_log.describe(r) for r in runs)


class Terminal:
    """The real app in a real pseudo terminal."""

    def __init__(self, tool_code, tmp_path):
        script = tmp_path / "tool.py"
        script.write_text(tool_code)
        code = (f"import sys; from fpv_autopilot import app, catalog\n"
                f"catalog.command = lambda args: [sys.executable, {str(script)!r}]\napp.Autopilot().run()")
        self.master, slave = pty.openpty()
        ioctl(slave, termios.TIOCSWINSZ, struct.pack("4H", 34, 120, 0, 0))
        self.process = subprocess.Popen([sys.executable, "-c", code], cwd=ROOT, stdin=slave, stdout=slave, stderr=slave,
                                        start_new_session=True, env=os.environ | {"TERM": "xterm-256color"},
                                        preexec_fn=lambda: ioctl(0, termios.TIOCSCTTY, 0))
        os.close(slave)
        self.text = ""

    def expect(self, words, timeout=15):
        end = time.monotonic() + timeout
        while words not in self.text:
            assert time.monotonic() < end, f"no {words!r} in {self.text[-1500:]!r}"
            if select.select([self.master], [], [], 0.1)[0]:
                self.text += os.read(self.master, 65536).decode(errors="replace")
        self.text = self.text.split(words, 1)[1]

    def type(self, keys):
        os.write(self.master, keys)


@pytest.mark.parametrize("how", ["finish", "ctrl-c", "crash"])
def test_a_tool_gets_the_terminal_and_the_app_comes_back(tmp_path, how):
    code = {"finish": "print('GOT', input('TOOL ASKS '))",
            "ctrl-c": "import time\ntry:\n    print('TOOL ASKS', flush=True); time.sleep(30)\nexcept KeyboardInterrupt:\n    print('GOT x')",
            "crash": "print('TOOL ASKS', flush=True); input(); print('GOT x', flush=True); raise SystemExit(3)"}[how]
    t = Terminal(code, tmp_path)
    try:
        t.expect("Hover simulator")
        time.sleep(0.5)
        t.type(b"\r")
        t.expect("TOOL ASKS")
        t.type(b"\x03" if how == "ctrl-c" else b"x\r")
        t.expect("GOT x")
        t.expect("code 3" if how == "crash" else "finished")
        t.type(b"\r")
        t.expect("Hover simulator")
        time.sleep(0.5)
        t.type(b"q")
        end = time.monotonic() + 10
        while t.process.poll() is None and time.monotonic() < end:
            if select.select([t.master], [], [], 0.1)[0]:
                os.read(t.master, 65536)
        assert t.process.returncode == 0
    finally:
        if t.process.poll() is None:
            os.killpg(t.process.pid, signal.SIGKILL)
        t.process.wait()
        os.close(t.master)


def test_shortcut_refuses_when_a_device_is_missing(monkeypatch):
    monkeypatch.setattr(devices, "connected", lambda: frozenset())
    monkeypatch.setattr(sys, "argv", ["autopilot", "arm"])
    monkeypatch.setattr(catalog, "run", lambda args: pytest.fail("started"))
    with pytest.raises(SystemExit, match="Nomad not found"):
        app_module.main()
