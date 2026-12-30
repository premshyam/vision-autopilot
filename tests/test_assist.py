import json
import math
import sys
import time
from dataclasses import replace

import numpy as np
import pytest
from test_radio import assert_cut
from test_relay import relay  # noqa: F401

from fpv_autopilot.assist import Assist, Terms
from fpv_autopilot.flow import Motion
from fpv_autopilot.hover import FOCAL_PX, Gains, HeadingHold, HeightHold, HoverController, stick_for_tilt
from fpv_autopilot.motion import ROTATION_GAIN, Drift
from fpv_autopilot.safety import ANGLE, ARM, THROTTLE, Command
from fpv_autopilot.sim import World, run

HOVER = Command(0.0, roll=8, pitch=-20, throttle=1250, yaw=5)


class Flight:
    """Feeds an Assist at 60 pictures and 4 tilt samples a second, the quad level and drifting sideways."""

    def __init__(self, act=True, drift=-20.0, closing=0.0, rising=0.0, **kwargs):
        self.assist, self.t, self.n, self.drift, self.closing, self.rising = Assist(act, **kwargs), 100.0, 0, drift, closing, rising
        self.pilot, self.switch, self.armed, self.video, self.tracked, self.tilt = HOVER, False, True, True, True, True

    def go(self, seconds, **change):
        for name, value in change.items():
            setattr(self, name, value)
        for _ in range(round(seconds * 60)):
            self.t += 1 / 60
            self.n += 1
            if self.video:
                self.assist.motion(self.t, Motion(self.drift / 60, self.rising / 60, 0, math.exp(self.closing / 60), 99, 99) if self.tracked else None)
            if self.tilt and self.n % 15 == 0:
                self.assist.attitude(self.t, {"roll": 0.0, "pitch": 0.0, "yaw": 0.0})
            self.sent = self.assist.step(self.t, replace(self.pilot, t=self.t), self.switch, self.armed)
        return self.assist

    def holding(self, **kwargs):
        self.go(3, **kwargs)
        assert self.go(1, switch=True).active
        return self


def test_only_roll_is_taken_and_it_leans_against_the_drift():
    f = Flight(drift=-20).holding()  # the picture slides left: the quad drifts right
    assert -stick_for_tilt(10) <= f.sent.roll < -10
    assert (f.sent.pitch, f.sent.throttle, f.sent.yaw, f.sent.t) == (-20, 1250, 5, f.t)
    assert Flight(drift=20).holding().sent.roll > 10


def test_watching_never_changes_the_sticks():
    f = Flight(act=False).holding()
    assert f.assist.active and f.assist.roll < -10 and f.sent == replace(HOVER, t=f.t)


@pytest.mark.parametrize("change,seconds,why", [
    ({"switch": False}, 0.02, "switch off"),
    ({"pilot": replace(HOVER, roll=80)}, 0.02, "you moved the roll stick"),
    ({"pilot": replace(HOVER, throttle=1000)}, 0.02, "throttle low"),
    ({"armed": False}, 0.02, "not armed"),
    ({"video": False}, 0.55, "video lost"),
    ({"tracked": False}, 0.55, "video lost"),
    ({"tilt": False}, 1.1, "tracking lost"),
])
def test_control_goes_back_to_the_pilot(change, seconds, why):
    f = Flight(drift=0).holding()
    f.go(seconds, **change)
    assert not f.assist.active and f.assist.why == why and f.sent == replace(f.pilot, t=f.t)


def test_a_covered_lens_gives_back_though_something_is_still_tracked():
    f = Flight(forward=True).holding()
    for i in range(40):  # what a hand over the lens looked like on 2026-12-30: half of the points agree, on nonsense
        f.t += 1 / 60
        f.assist.motion(f.t, Motion(3, 2, 0, 1.01, 35 if i % 2 else 55, 90))
        f.assist.step(f.t, replace(f.pilot, t=f.t), True, True)
        if not f.assist.active:
            break
    assert f.assist.why == "picture unclear" and i / 60 < 0.4
    assert not f.go(3).active and f.go(1, switch=False) and f.go(1, switch=True).active


def test_a_hold_survives_a_short_stall():
    f = Flight(drift=0.0, forward=True, height=True).holding()
    f.go(0.33, video=False)
    assert f.go(2, video=True).active


def test_it_starts_from_the_lean_a_cold_gyro_needs():
    f = Flight(drift=0.0, forward=True)
    f.pilot = replace(HOVER, roll=-90, pitch=-115)
    f.holding()
    assert f.sent.roll == pytest.approx(-90, abs=8) and f.sent.pitch == pytest.approx(-115, abs=8)
    assert f.go(1, pilot=replace(HOVER, roll=0, pitch=0)).active  # the stick may then be let go


def test_a_few_bad_pictures_do_not_end_a_hold():
    f = Flight(drift=0.0).holding()
    for i in range(120):
        f.t += 1 / 60
        f.assist.motion(f.t, Motion(0, 0, 0, 1, 30 if i % 10 < 3 else 88, 90))
        if i % 15 == 0:
            f.assist.attitude(f.t, {"roll": 0.0, "pitch": 0.0, "yaw": 0.0})
        assert f.assist.step(f.t, replace(f.pilot, t=f.t), True, True) and f.assist.active


def test_after_a_hand_back_the_switch_must_go_off_and_on():
    f = Flight(drift=0).holding()
    f.go(0.6, video=False)
    f.go(5, video=True)
    assert not f.assist.active and f.assist.why == "video lost"
    f.go(0.1, switch=False)
    assert f.go(0.1, switch=True).active


def test_what_happened_before_the_switch_does_not_make_it_lean():
    """On the bench it took over with 3 degrees of lean, learned while the quad was being carried about."""
    f = Flight(drift=-80)
    f.go(20)
    f.go(3, drift=0)
    f.go(0.5, switch=True)
    assert f.assist.active and abs(f.sent.roll) < 1


def full(**kwargs):
    return Flight(forward=True, **kwargs)


def test_full_also_takes_pitch_and_leans_away_from_the_wall_it_nears():
    f = full(drift=0, closing=0.05).holding()
    assert f.sent.pitch < HOVER.pitch - 5 and (f.sent.throttle, f.sent.yaw) == (1250, 5)
    f = full(drift=0, closing=-0.05).holding()
    assert f.sent.pitch > HOVER.pitch + 5


def test_full_starts_from_the_lean_the_pilot_needed():
    leaning = replace(HOVER, roll=-20, pitch=-55)
    f = full(drift=0)
    f.go(3, pilot=leaning)
    f.go(0.02, switch=True)
    assert f.assist.active and (f.sent.roll, f.sent.pitch) == pytest.approx((-20, -55), abs=1)
    f.go(1, pilot=replace(HOVER, roll=0, pitch=0))  # letting go of the sticks is not taking over
    assert f.assist.active and f.sent.pitch == pytest.approx(-55, abs=5)


@pytest.mark.parametrize("pitch", [90, -130])
def test_full_gives_back_when_the_pitch_stick_moves(pitch):
    f = full(drift=0).holding()
    f.go(0.02, pilot=replace(HOVER, pitch=pitch))
    assert not f.assist.active and f.assist.why == "you moved the pitch stick" and f.sent.pitch == pitch


def test_full_gives_back_when_it_strays_and_will_not_start_while_closing_in():
    f = full(drift=0, closing=0.15).holding()
    f.go(3)
    assert not f.assist.active and f.assist.why == "it strayed too far"
    f = full(drift=0, closing=0.3)
    f.go(3)
    f.go(0.1, switch=True)
    assert not f.assist.active and f.assist.why == "moving too fast"


def everything(**kwargs):
    return Flight(forward=True, height=True, drift=0, **kwargs)


def test_height_works_against_the_climb_around_the_pilots_throttle():
    assert 1150 < everything(rising=5).holding().sent.throttle < 1247
    assert 1253 < everything(rising=-5).holding().sent.throttle < 1355
    f = everything().holding()
    assert f.sent.throttle == pytest.approx(1250) and f.sent.yaw == 5


def test_height_only_leaves_the_throttle_alone_when_not_asked():
    assert full(drift=0, rising=5).holding().sent.throttle == 1250


@pytest.mark.parametrize("throttle", [1180, 1320, 988])
def test_moving_the_throttle_takes_over(throttle):
    f = everything().holding()
    f.go(0.02, pilot=replace(HOVER, throttle=throttle))
    assert not f.assist.active and f.sent.throttle == throttle


def test_height_gives_back_when_it_climbs_too_far_and_will_not_start_while_climbing():
    f = everything(rising=15).holding()
    f.go(4)
    assert not f.assist.active and f.assist.why == "it climbed or sank too far" and f.sent.throttle == 1250
    f = everything(rising=30)
    f.go(3)
    f.go(0.1, switch=True)
    assert f.assist.why == "moving too fast"


def test_what_it_reports_as_up_is_a_climb():
    axes = {name: (offset, limit) for name, offset, limit in everything(rising=5).holding().assist.strayed}
    assert axes["up"][0] > 0 and axes["up"][1] == Terms().climbed and axes["right"][1] == Terms().strayed
    assert [name for name, *_ in Flight().holding().assist.strayed] == ["right"]


def turning(bias=1.7, seconds=60, turn=None, act=True):
    """Fly the measured yaw response with heading hold: 0.17 degrees per second per microsecond, all of it 0.35 s late."""
    assist, t, heading, sent, late, seen = Assist(act, heading=True, attitude_lag=0.0), 0.0, 170.0, 0.0, [0.0] * 21, []
    for n in range(round(seconds * 60)):
        t += 1 / 60
        stick = 100.0 if turn and turn[0] < t < turn[1] else bias
        turned = 0.17 * late[0] / 60
        heading += turned
        late = [*late[1:], sent]
        assist.motion(t, Motion(*ROTATION_GAIN[:, 2] * math.radians(turned), 1, 99, 99))
        if n % 15 == 0:
            assist.attitude(t, {"roll": 0.0, "pitch": 0.0, "yaw": math.remainder(math.radians(heading), 2 * math.pi)})
        sent = assist.step(t, replace(HOVER, t=t, yaw=stick), t > 3, True).yaw
        seen.append((t, heading, sent, assist.active, assist.yaw))
    return seen


def test_a_stick_that_rests_off_centre_no_longer_turns_the_quad():
    held, watched = turning(), turning(act=False)
    assert abs(held[-1][1] - held[240][1]) < 1 and watched[-1][1] - watched[240][1] > 14


def test_the_yaw_stick_still_turns_the_quad_and_the_new_heading_is_held():
    seen = turning(turn=(20, 25))  # 85 degrees, through the jump from 180 to -180
    assert all(active for t, _, _, active, _ in seen if t > 3.1)
    assert all(sent == 100 and yaw is None for t, _, sent, _, yaw in seen if 20.05 < t < 24.95)
    after = [heading for t, heading, *_ in seen if t > 27]
    assert after[0] - seen[19 * 60][1] > 75 and max(after) - min(after) < 2
    assert max(abs(sent) for t, _, sent, _, _ in seen if t > 26) <= 40


def test_heading_hold_stops_turning_without_fresh_tilt_data():
    hold = HeadingHold()
    hold.update(1.0, 0.0)
    assert hold.yaw(1.0) == 0
    hold.update(1.2, math.radians(-90))
    assert hold.yaw(1.3) == 40 and hold.yaw(1.9) == 0


def test_height_can_never_command_more_than_its_share():
    h = HeightHold(1250)
    for i in range(400):
        h.update(Drift(i / 4, 0, -500, 0))
    assert h.throttle() <= 1250 + 45 + 60
    h.update(Drift(200, 0, math.nan, 0))
    assert math.isfinite(h.throttle())


@pytest.mark.parametrize("distance", [1.0, 2.0, 4.0])
def test_height_holds_on_the_measured_quad(distance):
    """0.033 m/s2 per us of throttle and 0.25 s tilt data, 0.27 s late, as flown; a sagging battery, light gusts, and a first
    throttle that is 10 us off."""
    worst = []
    for seed in range(6):
        rng, h, dt = np.random.default_rng(seed), HeightHold(1250), 0.005
        z = v = gust = seen = 0.0
        waiting, sent, path = [], [1250.0] * 20, []
        for i in range(12000):
            t = i * dt
            gust += -gust * dt / 1.5 + 0.1 * math.sqrt(2 * dt / 1.5) * rng.standard_normal()
            sent.append(h.throttle())
            v += (0.033 * (sent.pop(0) - 1260 - 0.17 * t) + gust - 0.25 * v) * dt
            z += v * dt
            if i % 50 == 0 and i:
                waiting.append((t + 0.27, (z - seen) / 0.25 / distance * FOCAL_PX + 0.6 * rng.standard_normal()))
                seen = z
            while waiting and waiting[0][0] <= t:
                at, speed = waiting.pop(0)
                h.update(Drift(at, 0, speed, 0))
            path.append(abs(z) / distance)
        worst.append(max(path))
    assert np.median(worst) < 0.4 and max(worst) < 0.55


def test_a_hold_has_no_time_limit():
    f = full(drift=0).holding()
    assert f.go(300).active


@pytest.mark.parametrize("change,why", [
    ({"pilot": replace(HOVER, roll=160)}, "centre the roll stick"),
    ({"drift": -60.0}, "moving too fast"),
    ({"armed": False}, "not armed"),
    ({"pilot": replace(HOVER, throttle=1100)}, "throttle low"),
    ({"tilt": False}, "tracking lost"),
])
def test_it_does_not_start_unless_all_is_well(change, why):
    f = Flight(drift=0)
    f.go(3, **change)
    f.go(0.1, switch=True)
    assert not f.assist.active and f.assist.why == why


def test_it_does_not_start_with_the_switch_already_on_or_new_video():
    f = Flight()
    f.go(5, switch=True)
    assert not f.assist.active and f.assist.why == "switch was already on"
    f = Flight()
    f.go(1)
    f.go(0.1, switch=True)
    assert not f.assist.active and f.assist.why == "video not steady yet"


@pytest.mark.parametrize("distance", [1.0, 1.5])
def test_left_and_right_alone_hold_in_the_simulator_at_the_real_telemetry_rate(distance):
    """Forward/back is left alone here, so the quad also drifts away from the wall, which a pilot would prevent."""
    world = World(distance=distance, video_delay=0.05, telemetry_delay=0.155, telemetry_every=0.25, level_error=0.0)
    strayed = {}
    for gains in (Gains(), Gains(0, 0, 0)):
        runs = [run(world, HoverController(gains), seconds=25, seed=seed) for seed in range(4)]
        strayed[gains] = max(np.abs(path[(t > 5) & (t < 15), 0]).max() for t, path, _ in runs)
    assert strayed[Gains()] < 0.9 and strayed[Gains(0, 0, 0)] > 2 * strayed[Gains()]


BRIDGE = """#!{python}
import struct, sys, threading, time, os
import numpy as np
threading.Thread(target=lambda: (sys.stdin.buffer.read(), os._exit(0)), daemon=True).start()
scene = np.kron(np.random.default_rng(0).integers(0, 255, (20, 60, 4), np.uint8), np.ones((24, 24, 1), np.uint8))
n, start = 0, time.monotonic()
while True:
    if not os.path.exists({stall!r}):
        t = time.monotonic()
        # one pixel a frame to the left: the camera drifts right
        picture = np.ascontiguousarray(np.roll(scene, -n, 1)[:, :720])
        picture[0, 0, 0] = n % 256  # never the same twice, or it would count as frozen
        sys.stdout.buffer.write(struct.pack("<4sIdfII", b"FPV1", n, t, 1.0, 720, 480) + picture.tobytes())
        sys.stdout.buffer.flush()
    n += 1
    time.sleep(max(0, start + n / 60 - time.monotonic()))
"""


@pytest.fixture
def bridge(tmp_path, monkeypatch):
    script = tmp_path / "bridge"
    script.write_text(BRIDGE.format(python=sys.executable, stall=str(tmp_path / "stall")))
    script.chmod(0o755)
    monkeypatch.setenv("VIDEO_BRIDGE", str(script))
    return tmp_path / "stall"


def sticks(roll=1500, switch=988, arm=1):
    return f"{roll} 1480 1250 1520 {arm} {switch}"


def fly(relay, *args):  # noqa: F811
    r = relay("--fly", "--video", "test-card", *args)
    r.arm()
    r.put(sticks())
    r.until(lambda ch: ch[THROTTLE] > 1200)
    time.sleep(3)
    r.put(sticks(switch=2012))
    return r


def test_the_whole_program_holds_and_gives_back(relay, bridge):  # noqa: F811
    r = fly(relay, "--assist", "hold")
    r.until(lambda ch: ch[0] < 1450)
    ch = r.nomad.frames[-1][1]
    assert ch[1:4] == pytest.approx([1480, 1250, 1520], abs=1) and ch[ANGLE] > 1800 and ch[ARM] > 1800
    assert ch[0] >= 1500 - stick_for_tilt(10) - 1
    r.put(sticks(roll=1600, switch=2012))
    r.until(lambda ch: ch[0] == pytest.approx(1600, abs=1), timeout=0.5)
    r.put(sticks())
    r.until(lambda ch: ch[0] == pytest.approx(1500, abs=1))
    time.sleep(0.3)
    r.put(sticks(switch=2012))
    r.until(lambda ch: ch[0] < 1450)
    bridge.touch()  # the video stops
    r.until(lambda ch: ch[0] == pytest.approx(1500, abs=1), timeout=0.6)
    assert r.nomad.armed()[-1]
    bridge.unlink()
    r.type(b" ")
    t = time.monotonic()
    time.sleep(0.5)
    assert_cut(r.nomad, t)
    r.type(b"q")
    r.process.communicate(timeout=20)
    log = [json.loads(line) for line in next(r.logs.glob("*.jsonl")).read_text().splitlines()]
    why = [e["why"] for e in log if e["event"] == "assist"]
    assert "you moved the roll stick" in why and "video lost" in why
    assert min(e["roll"] for e in log if e["event"] == "drift") < -50


def test_the_whole_program_only_watches(relay, bridge):  # noqa: F811
    r = fly(relay, "--assist", "watch")
    time.sleep(2)
    assert {ch[0] for t, ch in r.nomad.frames[-80:]} == {1500}
    r.type(b"q")
    r.process.communicate(timeout=20)
    log = [json.loads(line) for line in next(r.logs.glob("*.jsonl")).read_text().splitlines()]
    assert min(e["roll"] for e in log if e["event"] == "drift") < -50 and log[0]["assist"] == "watch"


def test_terms_are_stricter_than_the_safety_gate():
    from fpv_autopilot.safety import Limits
    assert Terms().video_s < Limits().video_s and Terms().tracking_s < Limits().tracking_s and FOCAL_PX == 100


def test_the_whole_program_holds_both_ways(relay, bridge):  # noqa: F811
    r = fly(relay, "--assist", "full")
    r.until(lambda ch: ch[0] < 1450)
    ch = r.nomad.frames[-1][1]
    assert ch[1] == pytest.approx(1480, abs=15) and ch[2:4] == pytest.approx([1250, 1500], abs=1)  # heading held
    r.put("1500 1600 1250 1520 1 2012")
    r.until(lambda ch: ch[:2] == pytest.approx([1500, 1600], abs=1), timeout=0.5)
