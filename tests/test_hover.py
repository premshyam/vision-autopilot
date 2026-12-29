from dataclasses import replace

import numpy as np
import pytest

from fpv_autopilot.hover import Gains, HoverController, stick_for_tilt, tilt_for_stick
from fpv_autopilot.motion import Drift
from fpv_autopilot.sim import World, run

CALM = World(gust=0, flow_noise=0, zoom_noise=0, level_error=0)


def strays(world, controller=None, seed=0, axis=slice(None)):
    t, path, fault = run(world, controller or HoverController(forward=True), seed=seed)
    assert fault is None
    settled = path[t > 15]
    return np.abs(settled - settled.mean(0))[:, axis].max()


def fed(controller, sideways=0.0, zoom=0.0, n=5):
    for i in range(n):
        controller.update(Drift(i / 10, sideways, 0, zoom))
    return controller.command((n - 1) / 10, 1250)


def test_stick_curve_matches_the_quad():
    assert tilt_for_stick(-122) == pytest.approx(-4.8, abs=0.1)  # btfl_007 hovered at -122 us and -4.8 degrees
    for deg in (-60, -6, -0.5, 0, 0.5, 6, 60):
        assert tilt_for_stick(stick_for_tilt(deg)) == pytest.approx(deg)


def test_leans_against_the_motion():
    assert fed(HoverController(forward=True), sideways=-20).roll < 0  # drifting right: lean left
    assert fed(HoverController(forward=True), sideways=20).roll > 0
    assert fed(HoverController(forward=True), zoom=0.2).pitch < 0  # drifting forward: lean back
    assert fed(HoverController(forward=True), zoom=-0.2).pitch > 0


def test_forward_is_off_unless_asked_for_and_throttle_is_untouched():
    c = fed(HoverController(), sideways=20, zoom=0.5)
    assert c.roll and c.pitch == 0 and c.yaw == 0 and c.throttle == 1250
    c = fed(HoverController(right=False, forward=True), sideways=20, zoom=0.5)
    assert c.roll == 0 and c.pitch


def test_tilt_is_limited():
    limit = stick_for_tilt(Gains().max_tilt)
    c = fed(HoverController(forward=True), sideways=1e6, zoom=-1e6, n=50)
    assert (c.roll, c.pitch) == pytest.approx((limit, limit))
    assert limit < 200


def test_stale_tracking_drops_to_trim_and_a_gap_starts_a_new_hold():
    h = HoverController()
    fed(h, sideways=15, n=10)
    trim = stick_for_tilt(h.right.trim)
    assert h.command(1.0, 1250).roll > trim > 0
    assert h.command(1.6, 1250).roll == pytest.approx(trim)
    h.update(Drift(2.0, 0, 0, 0))
    assert h.command(2.0, 1250).roll == pytest.approx(trim)


@pytest.mark.parametrize("bad", [np.nan, np.inf, -np.inf])
def test_a_bad_number_is_ignored(bad):
    good, h = HoverController(forward=True), HoverController(forward=True)
    for c in (good, h):
        fed(c, sideways=5, zoom=0.05)
    h.update(Drift(0.45, bad, 0, 0))
    h.update(Drift(0.45, 0, 0, bad))
    assert h.command(0.45, 1250) == good.command(0.45, 1250)


def test_holds_in_still_air_and_drifts_away_without_control():
    assert strays(CALM) < 0.1
    assert strays(World(), HoverController(Gains(0, 0, 0), forward=True)) > 2


@pytest.mark.parametrize("distance", [1.0, 2.5])
@pytest.mark.parametrize("delay", [0.05, 0.2])
@pytest.mark.parametrize("lag_error", [-0.05, 0.05])
def test_holds_across_delays_and_distances(distance, delay, lag_error):
    world = World(distance=distance, video_delay=delay, lag_error=lag_error)
    assert strays(world) < 0.35 * distance


@pytest.mark.parametrize("every", [0.1, 0.2, 0.3])
def test_short_video_stalls_are_ridden_out_with_slow_telemetry(every):
    """The dongle's stream has stalled for 0.4 s at a time. Telemetry at 1:8 is expected about every 0.2 s."""
    world = World(distance=1.5, video_delay=0.05, telemetry_delay=0.155, telemetry_every=every, stall=0.45)
    assert strays(world) < 0.8


def test_a_long_video_stall_still_cuts_the_motors():
    assert run(World(stall=0.8), HoverController(forward=True))[2] == "video lost"


def test_learns_a_wrong_level():
    controller = HoverController(forward=True)
    t, path, fault = run(replace(CALM, level_error=1.5), controller, seconds=60)
    assert fault is None and np.abs(path[-1]).max() < 0.15
    assert (controller.right.trim, controller.forward.trim) == pytest.approx((-1.5, -1.5), abs=0.4)


def test_returns_after_a_shove():
    t, path, fault = run(replace(CALM, push=0.4), HoverController(forward=True))
    assert np.abs(path).max() > 0.15 and np.abs(path[t > 32] - path[t < 12][-1]).max() < 0.15


def test_too_much_delay_near_a_wall_is_a_known_failure():
    assert strays(World(distance=1.0, video_delay=0.6)) > 1
