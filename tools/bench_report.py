"""Summarise the last bench run: telemetry gaps, key presses, and every change of arm state or fault.

    uv run tools/bench_report.py [LOG_DIR]     # out/bench if none is given
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot.bench_log import FOLDER, describe, load_runs  # noqa: E402


def main():
    runs = load_runs(Path(sys.argv[1]) if len(sys.argv) > 1 else FOLDER)
    if not runs:
        sys.exit("no bench runs logged yet")
    print("\n".join(describe(runs[-1])))


if __name__ == "__main__":
    main()
