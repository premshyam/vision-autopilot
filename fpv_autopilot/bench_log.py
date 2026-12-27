"""Read the logs tools/bench.py writes."""
import json
import time
from pathlib import Path

FOLDER = Path(__file__).resolve().parents[1] / "out" / "bench"


def load_runs(folder: Path = FOLDER) -> list[list[dict]]:
    """Every run still in the rotating log, oldest first. The first may have lost its beginning."""
    files = sorted(folder.glob("bench.jsonl*"), key=lambda p: int(p.suffix[1:]) if p.suffix[1:].isdigit() else 0)
    runs: list[list[dict]] = []
    for file in reversed(files):
        for line in file.read_text().splitlines():
            try:
                event = json.loads(line)
            except ValueError:
                continue
            if event["event"] == "start" or not runs:
                runs.append([])
            runs[-1].append(event)
    return runs


def started(run: list[dict]) -> str:
    wall = run[0].get("wall")
    return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(wall)) if wall else "start rotated away"


def outcome(run: list[dict]) -> str:
    status = [e["status"] for e in run if e["event"] == "status"]
    if any(s["armed"] for s in status):
        return "armed"
    return "disarmed throughout" if status else "no data"


def describe(run: list[dict]) -> list[str]:
    t0, last, seen = run[0]["t"], None, []
    lines = [f"{started(run)} allow_arm {run[0].get('allow_arm')} {run[-1]['t'] - t0:.1f}s"]
    for e in run:
        at = f"{e['t'] - t0:7.2f}s"
        if e["event"] == "status":
            s = e["status"]
            state = (e["arm"], s["armed"], s["fault"], s["refused"])
            if state != last:
                lines.append(at + " arm switch %s, armed %s, fault %s, refused %s" % state)
                last = state
            if s["quad_seen"] and (not seen or s["quad_seen"] != seen[-1]):
                seen.append(s["quad_seen"])
        elif e["event"] != "start":
            lines.append(f"{at} {({k: v for k, v in e.items() if k != 't'})}")
    gaps = sorted(b - a for a, b in zip(seen, seen[1:]))
    if gaps:
        lines.append(f"quad heard {len(seen)} times, gap median {gaps[len(gaps) // 2]:.2f}s, "
                     f"95% {gaps[int(len(gaps) * .95)]:.2f}s, longest {gaps[-1]:.2f}s, over 1s {sum(g > 1 for g in gaps)}")
    else:
        lines.append(f"quad heard {len(seen)} times")
    final = [e["status"] for e in run if e["event"] == "status"]
    if final:
        lines.append(f"dropped frames {final[-1]['dropped']} last telemetry {final[-1]['telemetry']}")
    return lines
