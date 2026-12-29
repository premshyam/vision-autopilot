"""The live screen while flying: sticks, the quad's tilt, battery, link, video and who has control.

It draws in a thread of its own from the newest View, so a slow or frozen terminal can't hold up the sticks.
"""
import io
import math
import os
import shutil
import sys
import threading
import time
from dataclasses import dataclass

from rich.console import Console
from rich.text import Text

from . import crsf
from .pocket import Sticks
from .radio import Status

DRAW_S = 0.1
OLD_S = 0.5       # the relay hasn't updated the view for this long
SILENT_S = 1.0    # the quad's telemetry comes about four times a second
LAND_VOLTS, LOW_VOLTS, EMPTY_VOLTS, FULL_VOLTS = 3.5, 3.6, 3.3, 4.35
STICK_W, STICK_H = 21, 9
SKY_W, SKY_H = 30, 9
DEGREES_PER_DOT = 3
WIDTH, HEIGHT = 78, 20
KEYS = "arm with the Pocket   SPACE cuts the motors   r clears a fault   q ends"


@dataclass(frozen=True)
class Auto:
    """What the hover controller is doing. The commands are microseconds from centre, and None if it leaves them alone."""
    active: bool
    acts: bool
    why: str
    roll: float | None = None
    pitch: float | None = None
    throttle: float | None = None
    strayed: tuple[tuple[str, float, float], ...] = ()  # axis, how far, and where it gives back


@dataclass(frozen=True)
class View:
    t: float
    began: float
    status: Status | None = None
    sticks: Sticks | None = None
    armed_at: float | None = None
    auto: Auto | None = None
    video: str | None = None
    alerts: tuple[str, ...] = ()


def clock(seconds: float) -> str:
    return f"{int(seconds) // 60}:{int(seconds) % 60:02d}"


def stick_box(title: str, x: float | None, y: float | None, auto: tuple[float, float] | None = None) -> list[Text]:
    """A stick seen from above, from channel values. The pilot's is a round mark; what the autopilot sends, a diamond."""
    cells = [[("·", "dim") if r == STICK_H // 2 or c == STICK_W // 2 else (" ", "") for c in range(STICK_W)] for r in range(STICK_H)]

    def put(at_x, at_y, mark, style):
        c, r = (round(max(0, min(1, (v - 988) / 1024)) * (n - 1)) for v, n in ((at_x, STICK_W), (at_y, STICK_H)))
        cells[STICK_H - 1 - r][c] = (mark, style)

    if x is not None and y is not None:
        put(x, y, "●", "bold cyan")
    if auto:
        put(*auto, "◆", "bold green")
    return framed(title, [Text.assemble(*row) for row in cells], STICK_W)


def horizon(roll: float, pitch: float, fresh: bool) -> list[Text]:
    """What a level camera in the quad would see. Degrees; right and nose down are positive."""
    slope = math.tan(math.radians(max(-80, min(80, roll))))
    dots = SKY_H * 2

    def ground(c: int, dot: int) -> bool:
        x, y = c - (SKY_W - 1) / 2, dot - (dots - 1) / 2
        return y > -pitch / DEGREES_PER_DOT - x * slope

    sky, earth = ("blue", "yellow") if fresh else ("bright_black", "black")
    rows, middle = [], SKY_W // 2
    for r in range(SKY_H):
        row = Text()
        for c in range(SKY_W):
            top, bottom = (earth if ground(c, 2 * r + i) else sky for i in (0, 1))
            if r == SKY_H // 2 and abs(c - middle) <= 4:
                row.append("┴" if c == middle else "─", f"bold white on {bottom}")
            else:
                row.append("▀", f"{top} on {bottom}")
        rows.append(row)
    return framed("tilt" if fresh else "tilt: OLD", rows, SKY_W)


def framed(title: str, rows: list[Text], width: int) -> list[Text]:
    return [Text(f"╭ {title} ".ljust(width + 1, "─") + "╮", "dim"),
            *(Text.assemble(("│", "dim"), row, ("│", "dim")) for row in rows),
            Text("╰" + "─" * width + "╯", "dim")]


def beside(*blocks: list[Text]) -> list[Text]:
    return [Text(" ").join(row) for row in zip(*blocks)]


def bar(share: float, style: str, width: int = 16) -> Text:
    full = round(max(0, min(1, share)) * width)
    return Text.assemble(("█" * full, style), ("░" * (width - full), "dim"))


def headline(v: View) -> Text:
    armed = bool(v.status and v.status.armed)
    text = Text(f" ARMED {clock(v.t - v.armed_at)} " if armed and v.armed_at else " ARMED " if armed else " DISARMED ",
                "bold white on red" if armed else "bold black on white")
    text.append(" ")
    a = v.auto
    if a and a.active and a.acts:
        has = [n for n, value in (("roll", a.roll), ("pitch", a.pitch), ("throttle", a.throttle)) if value is not None]
        text.append(f" AUTOPILOT HAS {' + '.join(has).upper()} ", "bold black on green")
    else:
        text.append(" YOU HAVE CONTROL ", "bold black on cyan")
        if a:
            text.append("  the autopilot is only watching" if a.active else f"  autopilot off: {a.why}")
    return text


def alerts(v: View, now: float) -> list[str]:
    out, s = [], v.status
    if now - v.t > OLD_S:
        out.append(f"THIS SCREEN IS {now - v.t:.0f} s OLD: the relay has stopped updating it")
    if s and s.fault:
        out.append(f"MOTORS CUT: {s.fault}. Turn the arm switch off, then press r")
    if s and s.refused:
        out.append(f"WON'T ARM: {s.refused}")
    if s and s.quad_seen and now - s.quad_seen > SILENT_S:
        out.append(f"NOTHING HEARD FROM THE QUAD for {now - s.quad_seen:.1f} s")
    if (volts := voltage(v)) and volts <= LAND_VOLTS:
        out.append(f"{'LAND NOW' if s.armed else 'BATTERY LOW'}: {volts:.1f} V")
    if v.video and not v.video.startswith("video"):
        out.append(v.video)
    return out + list(v.alerts)


def voltage(v: View) -> float | None:
    volts = (v.status.telemetry.get(crsf.BATTERY) or {}).get("volts") if v.status else None
    return volts if volts and volts > 1 else None


def readings(v: View, now: float) -> list[Text]:
    tel = v.status.telemetry if v.status else {}
    battery, link, volts = tel.get(crsf.BATTERY) or {}, tel.get(crsf.LINK) or {}, voltage(v)
    colour = "red" if volts and volts <= LAND_VOLTS else "yellow" if volts and volts <= LOW_VOLTS else "green"
    lq = link.get("lq")
    line = Text.assemble(("battery  ", "dim"))
    line.append_text(bar(((volts or 0) - EMPTY_VOLTS) / (FULL_VOLTS - EMPTY_VOLTS), colour))
    line.append(f" {volts:.1f} V" if volts else " no reading", f"bold {colour}" if volts else "dim")
    if volts:
        line.append(f"  {battery['amps']:.1f} A  {battery['mah']} mAh used")
    radio = Text.assemble(("link     ", "dim"))
    radio.append_text(bar((lq or 0) / 100, "green" if (lq or 0) >= 80 else "yellow" if (lq or 0) >= 50 else "red"))
    radio.append(f" {lq}%" if lq is not None else " no reading", "bold" if lq is not None else "dim")
    seen = v.status and v.status.quad_seen
    radio.append(f"  mode {(tel.get(crsf.FLIGHT_MODE) or {}).get('mode', '-')}  heard {now - seen:.1f} s ago" if seen else "  quad not heard yet")
    other = Text.assemble(("video    ", "dim")).append((v.video or "not recording").removeprefix("video "), "bold")
    other.append(f"   running {clock(now - v.began)}")
    out = [line, radio, other]
    if a := v.auto:
        drift = Text.assemble(("drift    ", "dim"))
        if a.active:
            for name, value, limit in a.strayed:
                near = abs(value) / limit
                drift.append(f"{name} {value:+.2f}/{limit}  ", "bold " + ("red" if near > 0.8 else "yellow" if near > 0.5 else "green"))
            drift.append("of distance", "dim")
        else:
            drift.append("-", "dim")
        out.append(drift)
    return out


def draw(v: View, now: float, width: int, height: int) -> list[Text]:
    """The whole screen, a line at a time. A window that is too small for the pictures gets the words only."""
    ch = v.sticks.channels if v.sticks else None
    tel = v.status.telemetry if v.status else {}
    tilt = tel.get(crsf.ATTITUDE)
    roll, pitch, yaw = (math.degrees(tilt[k]) for k in ("roll", "pitch", "yaw")) if tilt else (0.0, 0.0, 0.0)
    fresh = bool(tilt and v.status.quad_seen and now - v.status.quad_seen <= SILENT_S)
    a, warnings = v.auto, [Text(f" {w} ", "bold white on red") for w in alerts(v, now)]
    yours = f"roll {ch[0] - 1500:+.0f}  pitch {ch[1] - 1500:+.0f}" if ch else "no sticks yet"
    left = f"throttle {ch[2]:.0f}  yaw {ch[3] - 1500:+.0f}" if ch else ""
    leaning = (f"{abs(roll):.1f}° {'right' if roll >= 0 else 'left'}  {abs(pitch):.1f}° nose {'down' if pitch >= 0 else 'up'}") if tilt else "no tilt data yet"
    heading = f"  heading {yaw % 360:.0f}°" if tilt else ""
    auto = has_throttle = ""
    if a and a.active:
        who = "auto" if a.acts else "would"
        auto = f"{who} " + "  ".join(f"{n} {value:+.0f}" for n, value in (("roll", a.roll), ("pitch", a.pitch)) if value is not None)
        has_throttle = f"{who} throttle {a.throttle:.0f}" if a.throttle is not None else ""
    if width < WIDTH or height < HEIGHT + bool(a):
        lines = [headline(v), *warnings, *readings(v, now), Text(f"tilt     {leaning}{heading}"), Text(f"sticks   {left}  {yours}"),
                 Text(f"         {has_throttle}  {auto}", "green"), Text("SPACE cuts the motors, q ends", "dim")]
        return lines[:height]
    marks = [None, None]
    if ch and a and a.active:
        if a.throttle is not None:
            marks[0] = ch[3], a.throttle
        if a.roll is not None or a.pitch is not None:
            marks[1] = 1500 + a.roll if a.roll is not None else ch[0], 1500 + a.pitch if a.pitch is not None else ch[1]
    pictures = beside(stick_box("throttle / yaw", ch and ch[3], ch and ch[2], marks[0]),
                      stick_box("pitch / roll", ch and ch[0], ch and ch[1], marks[1]), horizon(roll, pitch, fresh))
    battery, link, video, *drift = readings(v, now)
    lines = [headline(v), *pictures, Text(f"{left:<24}{yours:<24}{leaning}"), Text(f"{has_throttle:<24}{auto}", "green"),
             battery, link, video.append(heading), *drift]
    room = height - len(lines) - 1
    return [*lines, *warnings[:room], *[Text()] * (room - len(warnings)), Text(KEYS, "dim")]


def ansi(lines: list[Text], width: int) -> str:
    out = io.StringIO()
    console = Console(file=out, force_terminal=True, color_system="256", width=width, highlight=False)
    for i, line in enumerate(lines):
        line.truncate(width - 1)
        if i:
            out.write("\r\n")
        console.print(line, end="", no_wrap=True, crop=True, soft_wrap=True)
        out.write("\033[K")
    return out.getvalue()


class Dashboard:
    """Takes over the terminal until close. show only swaps a reference, so it never waits."""

    def __init__(self, fd: int | None = None):
        sys.stdout.flush()
        self.fd = sys.stdout.fileno() if fd is None else fd
        self._view: View | None = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def show(self, view: View) -> None:
        self._view = view

    def _run(self) -> None:
        self._write("\033[?1049h\033[?25l\033[2J")
        while not self._stop.wait(DRAW_S):
            if view := self._view:
                size = shutil.get_terminal_size()
                try:
                    text = ansi(draw(view, time.monotonic(), size.columns, size.lines), size.columns)
                except Exception as e:  # the flight goes on without a picture of it
                    text = f"The display failed ({e!r}). The relay is still running. SPACE cuts the motors, q ends\033[K"
                self._write("\033[H" + text + "\033[J")

    def _write(self, text: str) -> None:
        data = text.encode()
        try:
            while data:
                data = data[os.write(self.fd, data):]
        except OSError:
            self._stop.set()

    def close(self) -> None:
        """Give the terminal back. Call it after the radio is closed, because a frozen terminal can make this wait."""
        self._stop.set()
        self._thread.join(1)
        self._write("\033[?25h\033[?1049l")
