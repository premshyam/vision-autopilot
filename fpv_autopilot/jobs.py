"""Run one tool at a time in the background and keep its output, for callers that have no terminal."""
import os
import pty
import re
import signal
import subprocess
import threading
import time

from . import catalog

KEEP = 20_000
ESCAPES = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


def readable(raw: str) -> str:
    """Terminal output as plain lines, with only the last state of a line that was drawn over."""
    lines = ESCAPES.sub("", raw).replace("\r\n", "\n").split("\n")
    return "\n".join(line.rstrip("\r").split("\r")[-1] for line in lines)


class Job:
    """A tool on its own pseudo terminal, because the bench tool needs one. Stopped after limit_s at the latest."""

    def __init__(self, name: str, args: list[str], limit_s: float):
        self.name, self.limit_s, self.started = name, limit_s, time.monotonic()
        self._raw, self._master_open = "", True
        self._lock = threading.Lock()
        self.master, slave = pty.openpty()
        try:
            self.process = subprocess.Popen(catalog.command(args), cwd=catalog.ROOT, stdin=slave, stdout=slave,
                                            stderr=slave, start_new_session=True)
        except BaseException:
            os.close(self.master)
            raise
        finally:
            os.close(slave)
        self._reader = threading.Thread(target=self._read, daemon=True)
        self._reader.start()
        self._timer = threading.Timer(limit_s, self.stop)
        self._timer.daemon = True
        self._timer.start()

    def _read(self) -> None:
        while True:
            try:
                data = os.read(self.master, 4096)
            except OSError:
                data = b""
            if not data:
                break
            with self._lock:
                self._raw = (self._raw + data.decode(errors="replace"))[-KEEP:]
        self.process.wait()
        self._timer.cancel()

    @property
    def running(self) -> bool:
        return self.process.poll() is None

    def output(self) -> str:
        with self._lock:
            return readable(self._raw)

    def wait(self, seconds: float) -> None:
        self._reader.join(seconds)

    def stop(self) -> None:
        """Ask nicely with q, which is how the bench tool ends in disarm, then Ctrl-C, then by force."""
        for ask in (lambda: os.write(self.master, b"q"), lambda: self.process.send_signal(signal.SIGINT),
                    lambda: os.killpg(self.process.pid, signal.SIGKILL)):
            if not self.running:
                break
            try:
                ask()
            except OSError:
                pass
            try:
                self.process.wait(3)
            except subprocess.TimeoutExpired:
                pass
        self._reader.join(2)
        with self._lock:
            if self._master_open and not self._reader.is_alive():
                os.close(self.master)
                self._master_open = False


class Jobs:
    """At most one job, so two tools can't fight over a device. The last one's output stays readable."""

    def __init__(self):
        self.job: Job | None = None
        self._lock = threading.Lock()

    def start(self, name: str, args: list[str], limit_s: float) -> Job:
        with self._lock:
            if self.job and self.job.running:
                raise RuntimeError(f"{self.job.name} is still running. Wait for it or stop it first.")
            if self.job:
                self.job.stop()
            self.job = Job(name, args, limit_s)
            return self.job
