"""CRSF link to the Nomad, and the process that owns it.

ELRS 4.1.0 repeats the last channels for 1 s after the handset goes quiet (tx_main.cpp, SendRCdataToRF) and Betaflight
holds them for another 0.3 s. So the safety gate and the serial port live in their own process: when the vision program
crashes or freezes, that process is still there to send disarm. Only losing the Mac, the cable or this process itself
is left to those timeouts.
"""
import errno
import fcntl
import multiprocessing
import os
import pickle
import signal
import socket
import termios
import time
import tty
from dataclasses import dataclass, field, replace

from . import crsf
from .safety import Command, Health, Limits, SafetyGate

RATE_HZ = 50
GOODBYE_FRAMES = 25
BUFFER = 65536


def open_serial(path: str) -> int:
    """Raw 8N1 at 115200, non-blocking, and refused if another program has the port."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        tty.setraw(fd)
        attrs = termios.tcgetattr(fd)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        attrs[2] &= ~termios.HUPCL
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    except BaseException:
        os.close(fd)
        raise
    return fd


class Radio:
    """One open port. alive goes False for good on the first I/O error, such as an unplugged cable."""

    def __init__(self, fd: int):
        self.fd = fd
        self.alive = True
        self.dropped = 0
        self.state: dict[int, dict] = {}
        self.quad_seen: float | None = None
        self._parser = crsf.Parser()

    def poll(self, now: float) -> None:
        """Read what has arrived. Only attitude counts as hearing the quad: the Nomad sends link statistics by itself."""
        try:
            data = os.read(self.fd, 4096)
            if not data:
                self.alive = False
        except BlockingIOError:
            return
        except OSError:
            self.alive = False
            return
        for ftype, payload in self._parser.feed(data):
            if values := crsf.decode(ftype, payload):
                self.state[ftype] = values
                if ftype == crsf.ATTITUDE:
                    self.quad_seen = now

    def send(self, channels: list[float]) -> None:
        self.write(crsf.rc_frame(channels))

    def write(self, data: bytes) -> None:
        try:
            if os.write(self.fd, data) != len(data):
                self.dropped += 1
        except BlockingIOError:
            self.dropped += 1
        except OSError as e:
            if e.errno != errno.EINTR:
                self.alive = False

    def close(self) -> None:
        os.close(self.fd)


@dataclass(frozen=True)
class Request:
    """What the vision program wants. Its health.telemetry is ignored: the radio process fills that in itself.
    arm is None in messages that say nothing about the switch."""
    arm: bool | None = None
    command: Command | None = None
    health: Health = field(default_factory=Health)
    kill: bool = False
    reset: bool = False
    quit: bool = False


@dataclass(frozen=True)
class Status:
    t: float
    armed: bool
    fault: str | None
    refused: str | None
    quad_seen: float | None
    dropped: int
    telemetry: dict[int, dict]


def _send(sock: socket.socket, message) -> None:
    """Drop the message if the other side has stopped reading: neither process may ever wait for the other."""
    try:
        sock.send(pickle.dumps(message))
    except OSError:
        pass


def _receive(sock: socket.socket) -> list:
    messages = []
    while True:
        try:
            data = sock.recv(BUFFER)
        except OSError:
            return messages
        if not data:
            return messages
        messages.append(pickle.loads(data))


def serve(path: str, sock: socket.socket, limits: Limits) -> None:
    """Runs until told to quit or the vision program dies. However it ends, disarm is sent for half a second."""
    quitting = []
    for sig in (signal.SIGINT, signal.SIGHUP):
        signal.signal(sig, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, lambda *_: quitting.append(True))
    parent = multiprocessing.parent_process()
    radio, gate, request = Radio(open_serial(path)), SafetyGate(limits), Request()
    due = time.monotonic()
    try:
        while radio.alive and not quitting and parent.is_alive():
            for request in _receive(sock):
                if request.kill:
                    gate.kill()
                elif request.reset:
                    gate.reset()
                if request.quit:
                    quitting.append(True)
            now = time.monotonic()
            radio.poll(now)
            health = replace(request.health, telemetry=radio.quad_seen)
            radio.send(gate.step(now, request.arm, request.command, health))
            _send(sock, Status(now, gate.armed, gate.fault, gate.refused, radio.quad_seen, radio.dropped, radio.state))
            due = max(due + 1 / RATE_HZ, now)
            time.sleep(max(0, due - time.monotonic()))
    finally:
        gate.kill("radio process stopping")
        for _ in range(GOODBYE_FRAMES):
            radio.send(gate.step(time.monotonic(), False, None, Health()))
            time.sleep(1 / RATE_HZ)
        radio.close()


class RadioProcess:
    """The vision program's handle on the radio process."""

    def __init__(self, path: str, limits: Limits = Limits()):
        ctx = multiprocessing.get_context("spawn")
        self._sock, theirs = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        for sock in (self._sock, theirs):
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, BUFFER)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, BUFFER)
            sock.setblocking(False)
        self._killed = False
        self.process = ctx.Process(target=serve, args=(path, theirs, limits), daemon=True)
        self.process.start()
        theirs.close()

    def send(self, arm: bool, command: Command | None, health: Health) -> None:
        _send(self._sock, Request(arm, command, health, kill=self._killed))

    def kill(self) -> None:
        """Cut the motors now. Repeated with every later message until reset, in case one is lost."""
        self._killed = True
        _send(self._sock, Request(kill=True))

    def reset(self) -> None:
        self._killed = False
        _send(self._sock, Request(reset=True))

    def status(self) -> Status | None:
        """Newest status since the last call, or None."""
        messages = _receive(self._sock)
        return messages[-1] if messages else None

    def close(self) -> None:
        _send(self._sock, Request(kill=True, quit=True))
        self.process.join(2)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(2)
        self._sock.close()
