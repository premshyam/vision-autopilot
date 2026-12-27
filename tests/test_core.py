import struct

import cv2
import numpy as np
import pytest

from fpv_autopilot import crsf
from fpv_autopilot.flow import SIZE, FlowTracker


def test_crc_reference():
    assert crsf.crc8(b"123456789") == 0xBC  # CRC-8/DVB-S2 check value


def test_rc_channels_centre_and_limits():
    f = crsf.rc_frame([1500, 988, 2012, 5000] + [1500] * 12)
    assert len(f) == 26 and f[:3] == b"\xee\x18\x16"
    packed = int.from_bytes(f[3:25], "little")
    assert [(packed >> 11 * i) & 0x7FF for i in range(4)] == [992, 173, 1811, 1811]


def test_parser_resyncs_after_noise_corruption_and_split():
    good = crsf.frame(crsf.ATTITUDE, struct.pack(">3h", 1000, -2000, 0))
    bad = good[:-1] + bytes([good[-1] ^ 1])
    p, out = crsf.Parser(), []
    for b in b"\x00\x01" + bad + good + good:
        out += p.feed(bytes([b]))
    assert p.crc_errors >= 1
    assert [crsf.decode(*f) for f in out] == [{"roll": -0.2, "pitch": 0.1, "yaw": 0.0}] * 2


def test_accgyro_scaling_and_short_payload():
    d = crsf.decode(crsf.ACCGYRO, struct.pack(">I7h", 7, 32767, 0, 0, 0, 0, 2048, 2500))
    assert d["gyro_dps"][0] == pytest.approx(2000) and d["acc_g"][2] == pytest.approx(1, abs=1e-3)
    assert crsf.decode(crsf.ACCGYRO, b"\x00") is None


def test_battery_current_can_read_slightly_negative():
    assert crsf.decode(crsf.BATTERY, struct.pack(">2h", 44, -3) + (-18).to_bytes(3, "big", signed=True) + b"\0") == {
        "volts": 4.4, "amps": -0.3, "mah": -18}


def test_flow_recovers_known_shift_and_rejects_blank():
    rng = np.random.default_rng(0)
    w, h = SIZE
    img = cv2.GaussianBlur(rng.integers(0, 255, (h, w, 3), np.uint8), (0, 0), 2)
    img = cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX)
    t = FlowTracker()
    assert t.update(img) is None
    m = t.update(cv2.warpAffine(img, np.float32([[1, 0, 4], [0, 1, -3]]), (w, h), borderMode=cv2.BORDER_REFLECT))
    assert (m.dx, m.dy) == (pytest.approx(4, abs=0.2), pytest.approx(-3, abs=0.2))
    blank = np.zeros_like(img)
    t.update(blank)
    assert t.update(blank) is None
