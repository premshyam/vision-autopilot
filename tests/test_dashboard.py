import math
import os
import pty
import threading
import time

import pytest
from test_relay import relay  # noqa: F401

from fpv_autopilot import crsf
from fpv_autopilot.dashboard import SKY_H, Auto, View, ansi, draw, horizon, stick_box
from fpv_autopilot.pocket import Sticks
from fpv_autopilot.radio import Status
from fpv_autopilot.safety import ARM, THROTTLE

NOW = 100.0


def view(armed=True, fault=None, volts=4.0, seen=NOW - 0.1, t=NOW, roll=0.0, pitch=0.0, **kwargs):
    telemetry = {crsf.ATTITUDE: {"roll": math.radians(roll), "pitch": math.radians(pitch), "yaw": 0.0},
                 crsf.BATTERY: {"volts": volts, "amps": 4.2, "mah": 120}, crsf.LINK: {"lq": 97}, crsf.FLIGHT_MODE: {"mode": "ANGL"}}
    sticks = Sticks(t, (1550.0, 1480.0, 1250.0, 1520.0, 1500.0, 988.0, 988.0, 988.0), (False,) * 24)
    return View(t, 40.0, Status(t, armed, fault, None, seen, 0, telemetry), sticks, 80.0, **kwargs)


def words(v, width=80, height=24):
    return "\n".join(line.plain for line in draw(v, NOW, width, height))


def spot(box, mark):
    return next((r, row.plain.index(mark)) for r, row in enumerate(box) if mark in row.plain)


def test_it_shows_the_live_numbers():
    text = words(view(roll=3, pitch=-2, video="video 60 fps"))
    for part in ("ARMED 0:20", "YOU HAVE CONTROL", "throttle 1250", "roll +50  pitch -20", "4.0 V", "97%", "60 fps",
                 "3.0° right", "2.0° nose up", "SPACE cuts the motors"):
        assert part in text


@pytest.mark.parametrize("width,height", [(80, 24), (78, 21), (60, 15), (200, 60), (20, 5)])
def test_it_fits_the_window(width, height):
    auto = Auto(True, True, "", 10, -10, 1240, (("right", 0.1, 0.35), ("forward", 0.1, 0.35), ("up", 0.1, 0.5)))
    v = view(fault="kill key", volts=3.2, seen=NOW - 3, t=NOW - 2, auto=auto, video="NO VIDEO", alerts=("one", "two"))
    lines = draw(v, NOW, width, height)
    assert len(lines) <= height and "ARMED" in lines[0].plain
    assert ansi(lines, width).count("\n") == len(lines) - 1


def test_a_stick_mark_moves_the_way_the_stick_does():
    middle = spot(stick_box("s", 1500, 1500), "●")
    assert spot(stick_box("s", 1900, 1500), "●")[1] > middle[1]
    assert spot(stick_box("s", 1500, 1900), "●")[0] < middle[0]
    assert spot(stick_box("s", 5000, -5000), "●")


def ground(roll, pitch):
    """How many cells of ground there are on the left and on the right."""
    rows = [[span.style for span in row.spans if "▀" in row.plain[span.start:span.end]] for row in horizon(roll, pitch, True)[1:SKY_H + 1]]
    return sum(r[0].count("yellow") for r in rows), sum(r[-1].count("yellow") for r in rows)


def test_the_horizon_leans_like_the_view_from_the_quad():
    level = ground(0, 0)
    assert level[0] == level[1]
    left, right = ground(20, 0)
    assert right > left  # leaning right brings the ground up on the right
    assert ground(0, 10)[0] > level[0] > ground(0, -10)[0]  # nose down shows more ground


def test_it_says_who_has_control_and_marks_what_is_sent():
    text = words(view(auto=Auto(True, True, "", 100, -200, 1300, (("right", 0.05, 0.35),))))
    assert "AUTOPILOT HAS ROLL + PITCH + THROTTLE" in text and text.count("◆") == 2 and "right +0.05/0.35" in text
    text = words(view(auto=Auto(True, True, "", 100, -200, 1300, yaw=-12)))
    assert "THROTTLE + YAW" in text and "auto thr 1300 yaw -12" in text
    assert words(view(auto=Auto(True, True, "", 100, -200, yaw=-12))).count("◆") == 2
    text = words(view(auto=Auto(True, True, "", 100)))
    assert "AUTOPILOT HAS ROLL " in text and text.count("◆") == 1
    assert "only watching" in words(view(auto=Auto(True, False, "", 100)))
    assert "autopilot off: throttle low" in words(view(auto=Auto(False, True, "throttle low", 0)))


@pytest.mark.parametrize("change,warning", [
    ({"fault": "telemetry lost", "armed": False}, "MOTORS CUT: telemetry lost"), ({"volts": 3.5}, "LAND NOW: 3.5 V"),
    ({"seen": NOW - 2}, "NOTHING HEARD FROM THE QUAD for 2.0 s"), ({"seen": NOW - 2}, "tilt: OLD"),
    ({"t": NOW - 3}, "THIS SCREEN IS 3 s OLD"), ({"video": "NO VIDEO"}, " NO VIDEO "), ({"alerts": ("NOMAD SILENT",)}, "NOMAD SILENT")])
def test_warnings(change, warning):
    assert warning in words(view(**change)) and warning not in words(view(video="video 60 fps"))


def test_nothing_known_yet():
    assert "no tilt data yet" in words(View(NOW, NOW, Status(NOW, False, None, None, None, 0, {})))


def test_a_frozen_terminal_does_not_hold_up_the_sticks(relay):  # noqa: F811
    master, slave = pty.openpty()  # nobody reads it, so writing to it soon blocks
    try:
        r = relay("--fly", stdout=slave)
        r.hover()
        time.sleep(3)
        r.put("1550 1480 1400 1520 1")
        r.until(lambda ch: ch[THROTTLE] > 1390 and ch[ARM] > 1800, timeout=1)
        r.type(b" ")
        r.until(lambda ch: ch[ARM] < 1200, timeout=1)
    finally:
        os.close(slave)
        os.close(master)


def test_the_terminal_is_given_back(relay):  # noqa: F811
    master, slave = pty.openpty()
    seen = bytearray()

    def read():
        while True:
            try:
                seen.extend(os.read(master, 65536))
            except OSError:
                return
    threading.Thread(target=read, daemon=True).start()
    r = relay("--fly", stdout=slave)
    r.hover()
    time.sleep(0.5)
    r.type(b"q")
    assert r.process.wait(10) == 0
    time.sleep(0.2)
    text = seen.decode()
    assert "\033[?1049h" in text and "YOU HAVE CONTROL" in text
    assert "ended: q pressed" in text.split("\033[?25h\033[?1049l")[1]
    os.close(slave)
    os.close(master)
