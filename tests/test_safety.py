import math
import random
from dataclasses import replace

import pytest

from fpv_autopilot import crsf
from fpv_autopilot.safety import ANGLE, ARM, MAX, MIN, PITCH, ROLL, THROTTLE, TURTLE, YAW, Command, Health, SafetyGate

DT = 0.02


class Rig:
    """Steps a gate with everything healthy unless a test says otherwise."""

    def __init__(self):
        self.gate, self.now = SafetyGate(), 100.0

    def step(self, arm=True, dt=DT, health=None, command=None, **sticks):
        self.now += dt
        good = Health(self.now, self.now, self.now)
        cmd = replace(Command(self.now), **sticks) if command is None else command
        return self.gate.step(self.now, arm, cmd, replace(good, **(health or {})))

    def arm(self):
        self.step(arm=False)
        assert is_armed(self.step())
        return self


def is_armed(ch):
    return ch[ARM] > 1800


def assert_safe(ch):
    assert len(ch) == 16 and ch[ARM] == MIN and ch[THROTTLE] == MIN and ch[TURTLE] == MIN and ch[ANGLE] == MAX


def test_starts_disarmed_and_needs_switch_seen_off():
    r = Rig()
    for _ in range(5):
        assert_safe(r.step())
    assert_safe(r.step(arm=False))
    assert is_armed(r.step())


def test_switch_off_disarms_at_once_even_mid_flight():
    r = Rig().arm()
    assert r.step(throttle=1250)[THROTTLE] == 1250
    assert_safe(r.step(arm=False, throttle=1250))
    assert r.gate.fault is None


@pytest.mark.parametrize("name", ["video", "tracking", "telemetry"])
def test_lost_input_cuts_motors_and_stays_latched(name):
    r = Rig().arm()
    lost_at, limit = r.now, getattr(r.gate.limits, f"{name}_s")
    while r.now + DT - lost_at <= limit:
        assert is_armed(r.step(health={name: lost_at}, throttle=1250))
    assert_safe(r.step(health={name: lost_at}, throttle=1250))
    assert r.gate.fault == f"{name} lost"
    assert_safe(r.step(throttle=1250))
    r.step(arm=False)
    assert_safe(r.step())


@pytest.mark.parametrize("name", ["video", "tracking", "telemetry"])
def test_never_seen_or_future_input_refuses_to_arm(name):
    for bad in (None, 1e9, math.nan):
        r = Rig()
        r.step(arm=False)
        assert_safe(r.step(health={name: bad}))
        assert r.gate.refused == f"{name} lost"


def test_refused_arming_needs_switch_cycled():
    r = Rig()
    r.step(arm=False)
    assert_safe(r.step(throttle=1200))
    assert r.gate.refused == "throttle not low"
    assert_safe(r.step())
    r.step(arm=False)
    assert is_armed(r.step())


def test_stale_or_missing_command_cuts_motors():
    r = Rig().arm()
    old = Command(r.now, throttle=1250)
    while r.now + DT - old.t <= r.gate.limits.command_s:
        assert is_armed(r.step(command=old))
    assert_safe(r.step(command=old))
    r = Rig().arm()
    assert_safe(r.gate.step(r.now + DT, True, None, Health(r.now, r.now, r.now)))
    assert r.gate.fault == "no command"


@pytest.mark.parametrize("axis", ["roll", "pitch", "throttle", "yaw"])
@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_not_a_number_cuts_motors(axis, bad):
    assert_safe(Rig().arm().step(**{axis: bad}))


@pytest.mark.parametrize("dt", [0.5, -0.01, math.nan])
def test_stalled_loop_or_bad_clock_cuts_motors(dt):
    r = Rig().arm()
    assert_safe(r.step(dt=dt))
    assert r.gate.fault


def test_kill_is_latched_until_reset_and_switch_cycled():
    r = Rig().arm()
    r.gate.kill()
    assert_safe(r.step(throttle=1250))
    r.step(arm=False)
    assert_safe(r.step())
    r.gate.reset()
    assert_safe(r.step())
    r.step(arm=False)
    assert is_armed(r.step())


def test_an_unknown_switch_is_not_a_switch_seen_off():
    r = Rig()
    assert_safe(r.step(arm=None))
    assert_safe(r.step())
    r.step(arm=False)
    assert is_armed(r.step())
    assert_safe(r.step(arm=None))
    assert_safe(r.step())


def test_kill_works_before_arming():
    r = Rig()
    r.gate.kill()
    r.step(arm=False)
    assert_safe(r.step())


def test_kill_during_arming_wins():
    r = Rig()
    r.step(arm=False)

    class KillsOnSecondRead(Command):
        reads = 0

        def __getattribute__(self, name):
            if name == "throttle":
                KillsOnSecondRead.reads += 1
                if KillsOnSecondRead.reads == 2:
                    r.gate.kill()
            return super().__getattribute__(name)

    assert_safe(r.step(command=KillsOnSecondRead(r.now + DT)))
    assert r.gate.fault == "kill key" and not r.gate.armed
    assert_safe(r.step())


def test_sticks_are_limited():
    r = Rig().arm()
    hi = r.step(roll=9e9, pitch=9e9, throttle=9e9, yaw=9e9)
    lo = r.step(roll=-9e9, pitch=-9e9, throttle=-9e9, yaw=-9e9)
    assert [hi[i] for i in (ROLL, PITCH, THROTTLE, YAW)] == [1700, 1700, 1400, 1600]
    assert [lo[i] for i in (ROLL, PITCH, THROTTLE, YAW)] == [1300, 1300, 1000, 1400]


def test_random_faults_never_leave_motors_on():
    rng = random.Random(0)
    armed_steps = 0
    for _ in range(300):
        r = Rig()
        r.step(arm=False)
        for _ in range(100):
            bad = rng.random() < 0.02
            kw = {}
            if bad:
                kw = rng.choice([{"dt": 1.0}, {"health": {"video": r.now - 1}}, {"health": {"tracking": None}},
                                 {"health": {"telemetry": r.now - 5}}, {"pitch": math.nan}, {"command": Command(0)}])
            arm = rng.random() > 0.05
            ch = r.step(arm=arm, **({"throttle": rng.choice([1000, 1250, 5000])} | kw if "command" not in kw else kw))
            assert ch[TURTLE] == MIN and ch[ANGLE] == MAX and MIN <= ch[THROTTLE] <= 1400
            crsf.rc_frame(ch)
            if bad or not arm or r.gate.fault:
                assert_safe(ch)
            armed_steps += is_armed(ch)
    assert armed_steps > 1000
