import math

import numpy as np
import pytest

from fpv_autopilot.flow import Motion
from fpv_autopilot.motion import ROTATION_GAIN, MotionEstimator

FPS, TLM = 60, 10


def attitude(t):
    return np.array([0.1 * math.sin(3 * t), 0.08 * math.sin(4 * t + 1), 0.5 * t])


def fly(est, seconds=3.0, velocity=(0.0, 0.0), zoom=0.0, lag=0.0, lost=(), silent=(), turn=attitude):
    """Frames and attitude in arrival order; attitude arrives lag seconds after the moment it describes."""
    events = [(i / FPS, 0) for i in range(1, int(seconds * FPS))]
    events += [(i / TLM + 0.004 + lag, 1) for i in range(1, int(seconds * TLM)) if i not in silent]
    out = []
    for t, kind in sorted(events):
        if kind:
            out.append(est.add_attitude(t, *turn(t - lag)))
        elif round(t * FPS) in lost:
            out.append(est.add_motion(t, None))
        else:
            dx, dy, rot = ROTATION_GAIN @ (turn(t) - turn(t - 1 / FPS))
            out.append(est.add_motion(t, Motion(dx + velocity[0] / FPS, dy + velocity[1] / FPS, rot,
                                                math.exp(zoom / FPS), 100, 100)))
    return [d for d in out if d]


def test_pure_rotation_leaves_no_drift():
    drifts = fly(MotionEstimator())
    assert len(drifts) >= 25
    assert max(abs(d.sideways) for d in drifts) < 1 and max(abs(d.vertical) for d in drifts) < 1


def test_real_motion_survives_while_rotating():
    drifts = fly(MotionEstimator(), velocity=(12, -7), zoom=0.2)
    for d in drifts:
        assert (d.sideways, d.vertical, d.zoom) == pytest.approx((12, -7, 0.2), abs=1)


def test_telemetry_yaw_sign():
    """Turning right makes telemetry yaw rise and the picture slide left (Betaflight's yaw is a compass heading)."""
    assert ROTATION_GAIN[0, 2] < -50


def test_known_attitude_lag_is_corrected():
    assert max(abs(d.vertical) for d in fly(MotionEstimator(), lag=0.1)) > 5
    assert max(abs(d.vertical) for d in fly(MotionEstimator(attitude_lag=0.1), lag=0.1)) < 1


def test_yaw_wrapping_past_180_degrees_is_not_a_spin():
    def turn(t):
        return np.array([0, 0, (3 + 0.5 * t + math.pi) % (2 * math.pi) - math.pi])

    est, wrapped = MotionEstimator(), []
    for i in range(1, 60):
        est.add_motion(i / FPS, Motion(ROTATION_GAIN[0, 2] * 0.5 / FPS, 0, 0, 1, 100, 100))
        if i % 6 == 5:
            wrapped.append(est.add_attitude(i / FPS, *turn(i / FPS)))
    assert turn(0.1)[2] > 0 > turn(0.9)[2]
    assert max(abs(d.sideways) for d in wrapped if d) < 1


def test_lost_flow_gives_no_result_for_that_interval():
    whole, broken = fly(MotionEstimator()), fly(MotionEstimator(), lost={60})
    assert len(whole) - len(broken) == 1
    assert max(abs(d.sideways) for d in broken) < 1


def test_long_attitude_gap_gives_no_result_across_it():
    drifts = fly(MotionEstimator(), velocity=(10, 0), silent=range(10, 16))
    assert not [d.t for d in drifts if 0.95 < d.t < 1.65] and drifts[-1].t > 2
    assert all(d.sideways == pytest.approx(10, abs=1) for d in drifts)


def test_waits_for_frames_and_ignores_stale_ones():
    est = MotionEstimator()
    still = Motion(0, 0, 0, 1, 100, 100)
    assert est.add_attitude(0.1, 0, 0, 0) is None and est.add_attitude(0.2, 0, 0, 0) is None
    assert est.add_motion(0.05, still) is None and est.add_motion(0.15, still) is None
    assert est.add_motion(0.25, still).t == 0.2
    assert est.add_motion(0.25, Motion(99, 99, 0, 1, 100, 100)) is None
    est.add_motion(0.35, still)
    assert est.add_attitude(0.3, 0, 0, 0).sideways == 0
