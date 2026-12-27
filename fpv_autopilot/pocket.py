"""The RadioMaster Pocket's channels, read over USB or Bluetooth. Read only; nothing is sent to the Pocket.

Joystick mode does not switch off the Pocket's own radio. Use a model with internal and external RF off, or it will
fight the Nomad for the quad.

The classic report (EdgeTX, usb_joystick.cpp): 3 bytes of buttons for channels 9 to 32, on when above centre, then
channels 1 to 8 as 16-bit numbers from 0 to 2048. EdgeTX 2.11 adds a byte for the battery; 2.10 doesn't have it. Joystick mode "Advanced" sends something else.

Bluetooth is ExpressLRS's BLE Joystick mode (devBLE.cpp), which stops the Pocket's own radio link. Measured on 2026-12-27:
about 120 reports a second with gaps up to 133 ms, against 33 ms over USB, and twice a false arm switch "off" of about 25
ms. The safety gate cuts the motors in flight when sticks are 100 ms old, so Bluetooth is for the bench only.
"""
import struct
import time
from dataclasses import dataclass

VENDOR, PRODUCT = 0x1209, 0x4F54
REPORT = struct.Struct("<3B8HB")
SIZES = (REPORT.size - 1, REPORT.size)
BLE_VENDOR, BLE_PRODUCT = 0xE502, 0xBBAB
BLE_REPORT = struct.Struct("<BB8H")
BLE_ORDER = (0, 1, 5, 3, 2, 4, 6, 7)  # where channels 1 to 8 are in the report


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


def decode_ble(report: bytes, t: float) -> Sticks | None:
    """An ExpressLRS BLE Joystick report. It has buttons for channels 9 to 16 only."""
    if len(report) != BLE_REPORT.size:
        return None
    kind, buttons, *axes = BLE_REPORT.unpack(report)
    if kind != 3 or max(axes) > 32767:
        return None
    return Sticks(t, tuple(988 + axes[i] * 1024 / 32767 for i in BLE_ORDER),
                  tuple(bool(buttons >> i & 1) for i in range(24)))


class Pocket:
    """One connection, by USB if possible. alive goes False for good when it is lost; over Bluetooth that takes about a
    second, so rely on the age of latest."""

    def __init__(self, bluetooth: bool = True):
        import hid
        self._device = hid.device()
        self.wireless = False
        try:
            self._device.open(VENDOR, PRODUCT)
        except OSError:
            if not bluetooth:
                raise
            self._device.open(BLE_VENDOR, BLE_PRODUCT)
            self.wireless = True
        self._device.set_nonblocking(1)
        self.alive = True
        self.unreadable = 0
        self.latest: Sticks | None = None
        self.on_switch = lambda sticks: None  # called for every report whose switches differ from the one before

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
            if sticks := (decode_ble if self.wireless else decode)(bytes(data), time.monotonic()):
                if self.latest and sticks.switches != self.latest.switches:
                    self.on_switch(sticks)
                self.latest = sticks
            else:
                self.unreadable += 1
        return count

    def close(self) -> None:
        self._device.close()
