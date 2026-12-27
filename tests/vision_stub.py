"""Stands in for the vision program in test_radio.py: arms, holds a hover command, prints the radio process id."""
import signal
import sys
import time

from fpv_autopilot.radio import RadioProcess
from fpv_autopilot.safety import Command, Health

if __name__ == "__main__":
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.SIG_DFL)
    radio = RadioProcess(sys.argv[1])
    print(radio.process.pid, flush=True)
    start = time.monotonic()
    while True:
        now = time.monotonic()
        arm = now - start > 1.5
        radio.send(arm, Command(now, throttle=1250 if now - start > 2 else 1000), Health(now, now))
        radio.status()
        if "kill" in sys.argv and now - start > 3:
            radio.kill()
        if "quit" in sys.argv and now - start > 3:
            radio.close()
            break
        time.sleep(0.02)
