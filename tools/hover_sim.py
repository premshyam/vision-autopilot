"""Fly the hover controller in the simulator and report how well it holds, and where it stops holding.

    uv run tools/hover_sim.py
"""
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot.hover import Gains, HoverController  # noqa: E402
from fpv_autopilot.sim import World, run  # noqa: E402

SEEDS = range(5)


def swing(world, gains=Gains()):
    """Furthest it strays from where it settles, over 25 s, worst of several runs. Metres."""
    worst = 0.0
    for seed in SEEDS:
        t, path, fault = run(world, HoverController(gains, forward=True), seed=seed)
        settled = path[t > 15]
        worst = max(worst, np.abs(settled - settled.mean(0)).max(), np.inf if fault else 0)
    return worst


def main():
    base = World()
    print(f"no control: strays {swing(base, Gains(0, 0, 0)):.1f} m")
    for name, field, values in (
        ("distance to the wall, m", "distance", (0.6, 0.8, 1, 1.5, 2.5, 4, 6)),
        ("video delay, s", "video_delay", (0.05, 0.1, 0.15, 0.2, 0.3, 0.4)),
        ("tilt data out of step with video, s", "lag_error", (-0.15, -0.1, -0.05, 0, 0.05, 0.1, 0.15)),
        ("gusts, m/s2", "gust", (0, 0.15, 0.3, 0.6)),
        ("quad's level wrong by, degrees", "level_error", (0, 0.6, 1.5, 3, 5)),
        ("flow noise, px per frame", "flow_noise", (0.05, 0.1, 0.2)),
        ("zoom noise per frame", "zoom_noise", (0.0005, 0.0015, 0.003)),
    ):
        print(f"{name}: " + ", ".join(f"{v:g} -> {swing(replace(base, **{field: v})):.2f} m" for v in values))
    near = replace(base, distance=1.0)
    print("1 m from the wall, video delay, s: " +
          ", ".join(f"{v:g} -> {swing(replace(near, video_delay=v)):.2f} m" for v in (0.05, 0.1, 0.15, 0.2, 0.3)))


if __name__ == "__main__":
    main()
