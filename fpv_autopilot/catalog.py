"""The tools the terminal app offers: what each does, what it needs, and how to start it. No UI here."""
import os
import subprocess
import sys
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

from . import devices
from .frames import BRIDGE

ROOT = Path(__file__).resolve().parents[1]
VIDEOS = Path(os.environ.get("AUTOPILOT_VIDEOS", "~/Movies/FPV DVR")).expanduser()
LOGS = Path(os.environ.get("AUTOPILOT_LOGS", ROOT.parent / "blackbox")).expanduser()

NOTHING, TRANSMITS, ARMS = "off", "sends", "MOTORS"  # what a tool does with the radio


@dataclass(frozen=True)
class Tool:
    key: str
    group: str
    name: str
    about: str
    steps: tuple[str, ...]
    args: Callable[[], list[str]]
    needs: tuple[str, ...] = ()
    radio: str = NOTHING
    needs_bridge: bool = False


def _nomad(*extra: str) -> Callable[[], list[str]]:
    return lambda: [devices.nomad_port() or "", *extra]


FLYING = (
    "Props on, in a clear room. Pocket by USB: a model with internal and external RF off, arm and ANGLE switches off.",
    "Warm the quad up for 2-3 minutes first, then unplug its battery.",
    "Power the quad when asked. Replug the Nomad when the video is steady.",
    "Arm, and look at all four motors. If one isn't spinning, disarm before touching the throttle.",
    "SPACE on the Mac or the arm switch cuts the motors: the quad drops. q ends.",
)
HOLDING = (
    "Hover 1.5-2 m from something with detail, as still as you can, then turn ANGLE on. The Mac says auto.",
    "Turn ANGLE off or push the right stick to take over. The Mac says yours. The yaw stick still turns the quad during a hold.",
)

TOOLS = (
    Tool("sim", "Try it", "Hover simulator",
         "Flies a simulated quad with the real hover controller and shows how far it strays. A good first thing to run.",
         ("Takes about 10 seconds.", "Smaller distances are better."), lambda: ["hover_sim.py"]),
    Tool("testcard", "Try it", "Video test pattern",
         "Runs the live video path on a moving test pattern, to check that it works on this Mac.",
         ("Takes 10 seconds.", "Expect about 60 frames per second."),
         lambda: ["live_check.py", "--test-card", "--seconds", "10"], needs_bridge=True),
    Tool("video", "Check", "Live video",
         "Receives the quad's video for 60 seconds and reports frame rate, freezes and tracking.",
         ("Open Play RX to use its picture, or close it to use the video bridge.", "Power the quad. It doesn't need to arm.",
          "Keep air moving over it so it doesn't overheat."),
         lambda: ["live_check.py"], needs=("dongle",), needs_bridge=True),
    Tool("sticks", "Check", "Pocket sticks",
         "Shows the Pocket's sticks and switches live, inside this app. Only reads.",
         ("Choose a Pocket model with internal and external RF off.", "Move every stick fully and flip every switch."),
         lambda: ["pocket_check.py"], needs=("pocket",)),
    Tool("nomad", "Check", "Nomad settings",
         "Reads the Nomad's settings and changes nothing. It sends disarmed channels while it reads.",
         ("Switch the Pocket's radio off.", "Takes about 20 seconds."),
         lambda: ["nomad_telemetry.py", *_nomad()()], needs=("nomad",), radio=TRANSMITS),
    Tool("link", "Bench", "Radio link",
         "Sends disarmed channels to the quad and shows what it reports back. It cannot arm.",
         ("Take the props off.", "Switch the Pocket's radio off.", "Power the quad.", "Press q to stop."),
         lambda: ["bench.py", *_nomad()()], needs=("nomad",), radio=TRANSMITS),
    Tool("arm", "Bench", "Arming test",
         "Arms the real quad at minimum throttle to test starting and stopping the motors. MOTORS WILL SPIN.",
         ("TAKE THE PROPS OFF.",
          "Switch the Pocket's radio off, and turn Caps Lock off.",
          "Hold the quad down, on its battery, with its USB cable unplugged.",
          "Wait for ANGL* before pressing a.", "a arms and disarms, SPACE kills, q quits.",
          "If the motors don't stop, unplug the battery."),
         lambda: ["bench.py", *_nomad("--allow-arm")()], needs=("nomad",), radio=ARMS),
    Tool("relay", "Bench", "Pocket relay",
         "Passes the Pocket's sticks through the Mac and the safety gate to the quad, with throttle locked at minimum, and "
         "records them. MOTORS WILL SPIN when you arm with the Pocket.",
         ("TAKE THE PROPS OFF.",
          "Pocket by USB: use a model with internal and external RF off. By Bluetooth: start BLE Joystick first.",
          "Plug the Nomad in just before starting: after a minute without a signal it goes into Wi-Fi mode.",
          "Power the quad last. Hold it down, on its battery, with its USB cable unplugged.",
          "Arm with the Pocket's arm switch. SPACE kills, r resets, q quits.",
          "If the motors don't stop, unplug the battery.",
          "Afterwards, unplug the quad's battery before switching the Pocket back on."),
         lambda: ["relay.py", *_nomad()()], needs=("nomad", "pocket"), radio=ARMS),
    Tool("fly", "Fly", "Fly by hand",
         "You fly with the Pocket through the Mac, with full sticks and throttle. Records sticks, tilt and video. MOTORS WILL SPIN.",
         FLYING, lambda: ["relay.py", *_nomad("--fly", "--video")()], needs=("nomad", "pocket", "dongle"), radio=ARMS, needs_bridge=True),
    Tool("hold", "Fly", "Hover hold",
         "You take off and hover. The Pocket's ANGLE switch gives the autopilot left/right, forward/back and heading; you keep the throttle. "
         "MOTORS WILL SPIN.",
         (*FLYING, *HOLDING), lambda: ["relay.py", *_nomad("--fly", "--assist", "full")()], needs=("nomad", "pocket", "dongle"),
         radio=ARMS, needs_bridge=True),
    Tool("hover", "Fly", "Hover hold + height",
         "As hover hold, but the autopilot also has the throttle. First flown on 2026-12-30. It can't land or avoid anything. MOTORS WILL SPIN.",
         (*FLYING, *HOLDING, "Keep a hand on the throttle: moving it also takes control back, at the stick's position."),
         lambda: ["relay.py", *_nomad("--fly", "--assist", "all")()], needs=("nomad", "pocket", "dongle"), radio=ARMS, needs_bridge=True),
    Tool("report", "Analyse", "Last bench run",
         "Summarises the latest bench run: key presses, arming, faults and telemetry gaps.",
         ("The Bench runs view shows earlier ones.",), lambda: ["bench_report.py"]),
    Tool("shadow", "Analyse", "Shadow mode",
         "Works out what the autopilot would have done during the newest relay run recorded with video. Only reads files.",
         ("Record a run first with relay.py --video.", "The first look at a recording takes about 20 seconds."),
         lambda: ["shadow.py"]),
)
BY_KEY = {t.key: t for t in TOOLS}


def problems(tool: Tool, plugged: frozenset[str]) -> list[str]:
    """What stops this tool from starting now, each with what to do about it."""
    out = [f"{k.name} not found. {k.missing}" for k in devices.KINDS if k.key in tool.needs and k.key not in plugged]
    if "nomad" in tool.needs and "nomad" in plugged and not devices.nomad_port():
        out.append("The Nomad is plugged in but has no serial port yet. Wait a moment or plug it in again.")
    if tool.needs_bridge and not BRIDGE.exists():
        out.append("The video bridge isn't built. Run: cd video-bridge && cargo build --release")
    return out


def warnings(tool: Tool, plugged: frozenset[str]) -> list[str]:
    if tool.radio == ARMS and "quad" in plugged:
        return ["The quad is on USB. Betaflight may refuse to arm until it is unplugged and restarted."]
    return []


def command(args: list[str]) -> list[str]:
    return [sys.executable, str(ROOT / "tools" / args[0]), *args[1:]]


def run(args: list[str]) -> int:
    """Run a tool in this terminal, as its own process, and wait for it."""
    return subprocess.run(command(args), cwd=ROOT).returncode


@dataclass(frozen=True)
class Flight:
    video: Path
    date: str
    logs: tuple[Path, ...]

    def args(self) -> list[str]:
        return ["flow_vs_gyro.py", str(self.video), *map(str, self.logs)]


def flights(videos: Path = VIDEOS, logs: Path = LOGS) -> list[Flight]:
    """Recordings, newest first, with the decoded blackbox logs of the same day. Dates come from the names
    FPV_Snowcatcher gives its files and from the log folders."""
    by_day: dict[str, list[Path]] = {}
    for log in sorted(logs.glob("**/*.[0-9][0-9].csv")):
        by_day.setdefault(log.parent.name, []).append(log)
    found = [p for p in videos.glob("**/*.mp4") if p.is_file()]
    return [Flight(p, day := p.name[4:14], tuple(by_day.get(day, ()))) for p in sorted(found, key=lambda p: p.name, reverse=True)]
