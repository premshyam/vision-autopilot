"""The pilot flies with the Pocket, through the Mac and the safety gate, and everything is recorded.

The Pocket is read here and the radio process does the sending, so if this program freezes or dies the last sticks go
stale and the gate cuts the motors. ANGLE is always on and turtle always off, whatever the Pocket's switches say.
"""
import json
import queue
import threading
import time
from dataclasses import asdict, replace
from pathlib import Path

from . import crsf
from .assist import ON_US, SWITCH
from .pocket import Sticks
from .safety import MID, MIN, Command, Health, Limits

ARM_CHANNEL = 10
# The pilot gets the full range of the sticks, which may be 150 ms old; the autopilot's own commands only 100.
FLY = replace(Limits(), tilt_us=512, yaw_us=512, throttle_us=2012, command_s=0.15)
# Bluetooth leaves gaps of up to about 130 ms, which is harmless at minimum throttle. USB, needed to fly, stays under 35.
BENCH = replace(FLY, throttle_us=MIN, command_s=0.2)
LOOP_S = 0.01
LAST_WORDS_S = 0.6  # the quad's telemetry confirms a disarm about 0.3 s after it is sent
MAX_LOG_BYTES = 20_000_000


def command(sticks: Sticks) -> Command:
    roll, pitch, throttle, yaw = sticks.channels[:4]
    return Command(sticks.t, roll=roll - MID, pitch=pitch - MID, throttle=throttle, yaw=yaw - MID)


class Recorder:
    """JSON lines written by a thread, so that a slow disk can't hold up the sticks. Stops writing at a size limit."""

    def __init__(self, path: Path, max_bytes: int = MAX_LOG_BYTES):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path, self.max_bytes = path, max_bytes
        self.failed: str | None = None
        self._queue: queue.SimpleQueue = queue.SimpleQueue()
        self._thread = threading.Thread(target=self._write, daemon=True)
        self._thread.start()

    def add(self, event: str, **data) -> None:
        self._queue.put({"t": time.monotonic(), "event": event} | data)

    def _write(self) -> None:
        size = 0
        try:
            with self.path.open("w") as f:
                while (item := self._queue.get()) is not None:
                    line = json.dumps(item) + "\n"
                    size += len(line)
                    if size > self.max_bytes:
                        self.failed = "recording reached its size limit"
                        return
                    f.write(line)
        except OSError as e:
            self.failed = f"recording stopped: {e}"

    def close(self) -> None:
        self._queue.put(None)
        self._thread.join(5)


def fly(pocket, radio, recorder: Recorder, read_key=lambda: "", show=lambda status, sticks: None, assist=None, motions=None,
        announce=lambda active: None) -> str:
    """Relay until q is pressed or something ends it; returns why. The caller closes radio, which disarms.
    assist may take over left/right, using the optical flow that arrives in motions."""
    pocket.on_switch = lambda s: recorder.add("switch", read=s.t, on=[i + 9 for i, on in enumerate(s.switches) if on])
    sent = seen = state = None
    status = told = drifted = None

    def helped(now: float, sticks: Sticks) -> Command:
        """The pilot's command, with the hover controller's part in it while it has control."""
        nonlocal told, drifted
        while motions:
            assist.motion(*motions.popleft())
        if status:
            assist.attitude(status.quad_seen, status.telemetry.get(crsf.ATTITUDE))
        before = assist.active
        sent = assist.step(now, command(sticks), sticks.channels[SWITCH] > ON_US, bool(status and status.armed))
        if (assist.active, assist.why) != told:
            told = (assist.active, assist.why)
            recorder.add("assist", active=assist.active, why=assist.why, acts=assist.act)
        if assist.active != before:
            announce(assist.active)
        if assist.drift and assist.drift is not drifted:
            drifted = assist.drift
            recorder.add("drift", drift=asdict(drifted), roll=round(assist.roll, 1), pitch=round(assist.pitch, 1),
                         throttle=assist.throttle and round(assist.throttle, 1), yaw=assist.yaw and round(assist.yaw, 1), pilot=sticks.channels[0] - MID)
        return sent

    def listen():
        nonlocal status, state, seen
        if new := radio.status():
            status = new
            current = (new.armed, new.fault, new.refused)
            if current != state or new.quad_seen != seen:
                state, seen = current, new.quad_seen
                recorder.add("status", status=asdict(new))

    def finish(why: str) -> str:
        """Cut the motors first, then stay just long enough to record the quad's answer."""
        radio.kill()
        end = time.monotonic() + LAST_WORDS_S
        while time.monotonic() < end and radio.process.is_alive():
            listen()
            time.sleep(LOOP_S)
        return why

    while True:
        key = read_key()
        if key:
            recorder.add("key", key=key)
            if key == "q":
                return finish("q pressed")
            if key == "r" and status and status.armed:
                recorder.add("ignored", key=key)  # a reset disarms, which would drop a flying quad
            elif key == "r":
                radio.reset()
            else:
                radio.kill()
        pocket.poll()
        if not pocket.alive:
            recorder.add("pocket lost")
            return finish("the Pocket was disconnected")
        if not radio.process.is_alive():
            return "the radio process stopped"
        # no video here: the pilot is the one watching
        now = time.monotonic()
        sticks = pocket.latest
        if sticks:
            wanted = helped(now, sticks) if assist else command(sticks)
            radio.send(sticks.switch(ARM_CHANNEL), wanted, Health(now, now))
            if sent is None or sticks.t - sent >= 0.02:
                sent = sticks.t
                recorder.add("sticks", read=sticks.t, ch=sticks.channels,
                             on=[i + 9 for i, on in enumerate(sticks.switches) if on])
        listen()
        show(status, sticks)
        time.sleep(LOOP_S)
