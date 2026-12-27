"""The RadioMaster Pocket's channels, read over USB in EdgeTX joystick mode. Read only; nothing is sent to the Pocket.

Joystick mode does not switch off the Pocket's own radio. Use a model with internal and external RF off, or it will
fight the Nomad for the quad.

The classic report (EdgeTX, usb_joystick.cpp): 3 bytes of buttons for channels 9 to 32, on when above centre, then
channels 1 to 8 as 16-bit numbers from 0 to 2048. EdgeTX 2.11 adds a byte for the battery; 2.10 doesn't have it. Joystick mode "Advanced" sends something else.
"""
import struct
import time
from dataclasses import dataclass

VENDOR, PRODUCT = 0x1209, 0x4F54
REPORT = struct.Struct("<3B8HB")
SIZES = (REPORT.size - 1, REPORT.size)


@dataclass(frozen=True)
class Sticks:
    t: float
    channels: tuple[float, ...]  # 1 to 8 in microseconds, centre 1500
    switches: tuple[bool, ...]   # channels 9 to 32, above centre or not

    def switch(self, channel: int) -> bool:
        """Whether a channel from 9 to 32 is on; ARM is channel 10 on this quad."""
        return self.switches[channel - 9]


def decode(report: bytes, t: float) -> Sticks | None:
    """None if this isn't a classic report."""
    if len(report) not in SIZES:
        return None
    *buttons, a, b, c, d, e, f, g, h, _ = REPORT.unpack(report.ljust(REPORT.size, b"\0"))
    axes = (a, b, c, d, e, f, g, h)
    if max(axes) > 2048:
        return None
    bits = int.from_bytes(bytes(buttons), "little")
    return Sticks(t, tuple(1500 + (v - 1024) / 2 for v in axes), tuple(bool(bits >> i & 1) for i in range(24)))


class Pocket:
    """One USB connection. alive goes False for good when the cable is pulled."""

    def __init__(self):
        import hid
        self._device = hid.device()
        self._device.open(VENDOR, PRODUCT)
        self._device.set_nonblocking(1)
        self.alive = True
        self.unreadable = 0
        self.latest: Sticks | None = None

    def poll(self) -> int:
        """Take in what has arrived; returns how many reports. Check latest.t: old sticks must not be used."""
        count = 0
        while self.alive:
            try:
                data = self._device.read(64)
            except (OSError, ValueError):
                self.alive = False
                break
            if not data:
                break
            count += 1
            if sticks := decode(bytes(data), time.monotonic()):
                self.latest = sticks
            else:
                self.unreadable += 1
        return count

    def close(self) -> None:
        self._device.close()
