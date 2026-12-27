"""Summarise the last bench run: telemetry gaps, key presses, and every change of arm state or fault.

    uv run tools/bench_report.py [LOG_DIR]     # out/bench if none is given
"""
import json
import sys
import time
from pathlib import Path


def main():
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / "out" / "bench"
    files = sorted(folder.glob("bench.jsonl*"), key=lambda p: int(p.suffix[1:]) if p.suffix[1:].isdigit() else 0)
    events = [json.loads(line) for f in reversed(files) for line in f.read_text().splitlines()]
    starts = [i for i, e in enumerate(events) if e["event"] == "start"]
    events = events[starts[-1] if starts else 0:]
    t0, last, seen = events[0]["t"], None, []
    wall = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(events[0]["wall"])) if starts else "start rotated away"
    print(wall, "allow_arm", events[0].get("allow_arm"), f"{events[-1]['t'] - t0:.1f}s")
    for e in events:
        at = f"{e['t'] - t0:7.2f}s"
        if e["event"] == "status":
            s = e["status"]
            state = (e["arm"], s["armed"], s["fault"], s["refused"])
            if state != last:
                print(at, "arm switch %s, armed %s, fault %s, refused %s" % state)
                last = state
            if s["quad_seen"] and (not seen or s["quad_seen"] != seen[-1]):
                seen.append(s["quad_seen"])
        elif e["event"] != "start":
            print(at, {k: v for k, v in e.items() if k != "t"})
    gaps = sorted(b - a for a, b in zip(seen, seen[1:]))
    if gaps:
        print(f"quad heard {len(seen)} times, gap median {gaps[len(gaps) // 2]:.2f}s, "
              f"95% {gaps[int(len(gaps) * .95)]:.2f}s, longest {gaps[-1]:.2f}s, over 1s {sum(g > 1 for g in gaps)}")
    else:
        print("quad heard", len(seen), "times")
    final = [e["status"] for e in events if e["event"] == "status"]
    if final:
        print("dropped frames", final[-1]["dropped"], "last telemetry", final[-1]["telemetry"])


if __name__ == "__main__":
    main()
