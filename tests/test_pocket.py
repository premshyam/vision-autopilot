import sys
import types

import pytest

from fpv_autopilot.pocket import BLE_PRODUCT, BLE_VENDOR, PRODUCT, REPORT, VENDOR, Pocket, decode, decode_ble


def report(axes=(1024,) * 8, on=()):
    bits = sum(1 << (ch - 9) for ch in on)
    return REPORT.pack(*bits.to_bytes(3, "little"), *axes, 80)


def test_axes_and_switches():
    s = decode(report((0, 2048, 1024, 780, 1024, 1024, 1024, 1024), on=(10, 17, 32)), 5.0)
    assert s.t == 5.0 and s.channels[:4] == (988, 2012, 1500, 1378)
    assert [ch for ch in range(9, 33) if s.switch(ch)] == [10, 17, 32]


def test_real_report_from_an_older_edgetx():
    """Captured from the Pocket on 2026-12-27, at rest: 19 bytes, without the battery."""
    s = decode(bytes.fromhex("000000fb0301040000f10300040000000000 00"), 1.0)
    assert s.channels == (1497.5, 1500.5, 988, 1492.5, 1500, 988, 988, 988) and not any(s.switches)


@pytest.mark.parametrize("bad", [b"", report()[:-2], report() + b"\0", report((2049,) + (1024,) * 7)])
def test_other_reports_are_refused(bad):
    assert decode(bad, 0) is None


def test_real_bluetooth_reports():
    """Captured from the Pocket on 2026-12-27: arm switch on, throttle up, yaw right, ANGLE on."""
    arm, throttle, yaw, angle = (decode_ble(bytes.fromhex(r), 1.0) for r in (
        "0302cd3f094009402d3f1300130013001300", "0300cd3f09400940693f1300ff7f13001300",
        "0300cd3f09400940ff7f1300130013001300", "0300e13f09400940413fff7f130013001300"))
    assert [ch for ch in range(9, 33) if arm.switch(ch)] == [10]
    assert arm.channels == pytest.approx((1500, 1500, 988, 1500, 1500, 988, 988, 988), abs=10)
    assert throttle.channels[2] == yaw.channels[3] == angle.channels[5] == 2012
    assert not any(throttle.switches) and throttle.channels[3] == pytest.approx(1500, abs=30)


@pytest.mark.parametrize("bad", [b"", bytes(18), b"\x03" + bytes(16), b"\x03\0" + b"\xff" * 16])
def test_other_bluetooth_reports_are_refused(bad):
    assert decode_ble(bad, 0) is None


def test_usb_is_preferred_and_bluetooth_can_be_refused(usb, monkeypatch):
    assert not Pocket().wireless

    def only_bluetooth(self, vendor, product):
        if (vendor, product) != (BLE_VENDOR, BLE_PRODUCT):
            raise OSError
    monkeypatch.setattr(usb, "open", only_bluetooth)
    assert Pocket().wireless
    with pytest.raises(OSError):
        Pocket(bluetooth=False)


@pytest.fixture
def usb(monkeypatch):
    class Device:
        queue: list = []

        def open(self, vendor, product):
            assert (vendor, product) == (VENDOR, PRODUCT)

        def set_nonblocking(self, on):
            assert on

        def read(self, size):
            item = self.queue.pop(0) if self.queue else []
            if isinstance(item, Exception):
                raise item
            return list(item)

        def close(self):
            pass

    monkeypatch.setitem(sys.modules, "hid", types.SimpleNamespace(device=Device))
    return Device


def test_poll_keeps_the_newest_and_ignores_unreadable(usb):
    usb.queue = [report(on=(10,)), report((500,) + (1024,) * 7), b"abc"]
    p = Pocket()
    assert p.poll() == 3 and p.unreadable == 1
    assert p.latest.channels[0] == 1238 and not p.latest.switch(10)
    before = p.latest.t
    assert p.poll() == 0 and p.latest.t == before


def test_every_switch_change_is_reported_even_within_one_poll(usb):
    usb.queue = [report(on=(10,)), report(), report(on=(10,)), report(on=(10,))]
    p, seen = Pocket(), []
    p.on_switch = lambda s: seen.append(s.switch(10))
    p.poll()
    assert seen == [False, True]


@pytest.mark.parametrize("error", [OSError("read error"), ValueError("not open")])
def test_unplugging_is_final(usb, error):
    usb.queue = [report(), error, report()]
    p = Pocket()
    p.poll()
    assert not p.alive and p.latest and p.poll() == 0
