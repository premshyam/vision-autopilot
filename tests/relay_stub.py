"""Runs tools/relay.py for test_relay.py with a Pocket whose sticks come from a file."""
import os
import runpy
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fpv_autopilot import pocket  # noqa: E402

CONTROL = Path(sys.argv.pop(1))


class FilePocket:
    def __init__(self, bluetooth=True):
        if CONTROL.with_name("only_bluetooth").exists() and not bluetooth:
            raise OSError
        self.alive, self.latest, self.wireless = True, None, False

    def poll(self):
        word = CONTROL.read_text()
        if word == "unplugged":
            self.alive = False
        elif word and word != "silent":
            *axes, arm, angle = [*word.split(), "988"][:6]
            switches = tuple(ch == 10 and arm == "1" for ch in range(9, 33))
            self.latest = pocket.Sticks(time.monotonic(), (*map(float, axes), 1500, float(angle), 988, 988), switches)

    def close(self):
        pass


if __name__ == "__main__":
    os.environ["PATH"] = str(CONTROL.parent)  # so that the tests don't speak
    pocket.Pocket = FilePocket
    script = str(ROOT / "tools" / "relay.py")
    sys.argv[0] = script
    runpy.run_path(script, run_name="__main__")
