# Contributing

This code can arm a real quad. Safety comes before features.

## Safety rules

- **Props off** for every bench test. Stand next to the quad with the battery plug in reach.
- Every channel value sent to the radio goes through `SafetyGate`. Don't add another way to transmit.
- The MCP server must never be able to arm or to change the Nomad's settings.
- Don't loosen a limit, timeout or arming check without saying why in the pull request, with the measurement behind it.
- Changes to `radio.py`, `safety.py`, `crsf.py`, `tools/bench.py` or `tools/nomad_telemetry.py` need tests for the
  failure case, and a props-off bench run before merging. Say in the pull request what you ran and what happened. If you
  don't have the hardware, say so and a maintainer will run it.
- Follow the phases in `README.md`. A phase starts only when the one before it has passed.

## Setup

```bash
uv sync
uv run pytest                                      # about 2.5 minutes, no hardware needed
(cd video-bridge && cargo build --release)         # live video; without it, three tests are skipped
```

The project is developed on macOS. Other systems are untested, and `video-bridge` relies on a macOS clock.

## Branches

- `main` always passes the tests. Nobody commits to it directly; changes arrive by pull request.
- Branch from the latest `main`, keep it short-lived, and do one thing per branch.
- Name it `type/short-description`, in lower case with hyphens:

| Type | For | Example |
|---|---|---|
| `feat/` | New behaviour | `feat/motion-estimator` |
| `fix/` | Bug fixes | `fix/battery-sign` |
| `safety/` | Anything that changes limits, arming or cut-offs | `safety/video-timeout` |
| `docs/` | Documentation only | `docs/setup-linux` |
| `chore/` | Dependencies, tooling, clean-up | `chore/update-opencv` |

- Rebase on `main` to update a branch. Force-push only your own branches, never `main`.
- Pull requests are squash-merged and the branch is deleted.
- Tag a version when a phase passes: `phase-1`, `phase-2` and so on.

## Commits and pull requests

- Start with a short summary in the imperative: "Cut motors when video freezes". Explain why in the body.
- A pull request says what changed, why, and how it was tested. Keep measured results separate from guesses.
- A bug fix comes with a test that fails without it.
- Match the code around you: type hints, short functions, comments only where the reason isn't obvious.

## Never commit

- Nomad or flight controller exports, and bind phrases or IDs. With them, someone else could control the quad.
- Flight videos and blackbox logs.
- Tokens, passwords or Wi-Fi details.

## Licence and credit

Contributions to the Python code are accepted under GPL-2.0-or-later, and to `video-bridge/` under GPL-2.0-only. Don't paste code from projects with an incompatible licence or none:
GPL-3.0 code can't be included here. Add anything you use or learn from to `NOTICE.md`.
