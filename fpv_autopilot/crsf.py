"""CRSF codec: RC channels to the Nomad, telemetry back. No I/O here."""
import struct

RC_CHANNELS, LINK, BATTERY, ATTITUDE, FLIGHT_MODE, ACCGYRO = 0x16, 0x14, 0x08, 0x1E, 0x21, 0x13
SYNC = (0xC8, 0xEA, 0xEE, 0xEC)


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else crc << 1
    return crc


def frame(ftype: int, payload: bytes, addr: int = 0xEE) -> bytes:
    body = bytes([ftype]) + payload
    return bytes([addr, len(body) + 1]) + body + bytes([crc8(body)])


def rc_frame(channels_us: list[float]) -> bytes:
    """16 channels in microseconds (988-2012), AETR order."""
    if len(channels_us) != 16:
        raise ValueError("need exactly 16 channels")
    packed = 0
    for i, us in enumerate(channels_us):
        packed |= max(172, min(1811, round((us - 1500) * 1.6 + 992))) << (11 * i)
    return frame(RC_CHANNELS, packed.to_bytes(22, "little"))


def decode(ftype: int, p: bytes) -> dict | None:
    """Telemetry payload as SI-ish units, or None if the type is not handled or is malformed."""
    try:
        if ftype == ATTITUDE:
            pitch, roll, yaw = struct.unpack(">3h", p[:6])
            return {"roll": roll / 1e4, "pitch": pitch / 1e4, "yaw": yaw / 1e4}
        if ftype == ACCGYRO:
            t, *v = struct.unpack(">I7h", p[:18])
            return {"t_us": t, "gyro_dps": [x * 2000 / 32767 for x in v[:3]],
                    "acc_g": [x * 16 / 32767 for x in v[3:6]], "temp_c": v[6] / 100}
        if ftype == BATTERY:
            volts, amps = struct.unpack(">2h", p[:4])
            return {"volts": volts / 10, "amps": amps / 10, "mah": int.from_bytes(p[4:7], "big", signed=True)}
        if ftype == LINK:
            return {"lq": p[2], "rf_mode": p[5], "down_lq": p[8]}
        if ftype == FLIGHT_MODE:
            return {"mode": p.split(b"\0")[0].decode("ascii", "replace")}
    except (struct.error, IndexError):
        pass
    return None


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes) -> list[tuple[int, bytes]]:
        self.buf += data
        out = []
        while len(self.buf) >= 2:
            n = self.buf[1]
            if self.buf[0] not in SYNC or not 2 <= n <= 62:
                del self.buf[0]
                continue
            if len(self.buf) < n + 2:
                break
            body = bytes(self.buf[2:n + 1])
            if crc8(body) == self.buf[n + 1]:
                out.append((body[0], body[1:]))
                del self.buf[:n + 2]
            else:
                self.crc_errors += 1
                del self.buf[0]
        return out
