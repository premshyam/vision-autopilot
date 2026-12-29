"""Read the Nomad's settings over USB and, only if asked, change its telemetry ratio.

    uv run tools/nomad_telemetry.py PORT             # read only
    uv run tools/nomad_telemetry.py PORT --set 1:8   # change the ratio, then check that nothing else changed

Uses the same messages as the radio's ELRS menu. The write is sent once, and only if the device, firmware version and
setting are exactly the expected ones. Disarmed channels are sent throughout.
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fpv_autopilot import crsf  # noqa: E402
from fpv_autopilot.radio import Radio, open_serial  # noqa: E402
from fpv_autopilot.safety import Health, SafetyGate  # noqa: E402

PING, INFO, ENTRY, READ, WRITE = 0x28, 0x29, 0x2B, 0x2C, 0x2D
NOMAD, HANDSET = 0xEE, 0xEA
DEVICE, VERSION = "RM Nomad X-Band", (4, 1, 0)
SELECTION, COMMAND, HIDDEN = 9, 13, 0x80
NAME = "Telem Ratio"
OPTIONS = ["Std", "Off", "1:128", "1:64", "1:32", "1:16", "1:8", "1:4", "1:2", "Race"]
ALLOWED = ["Std", "1:16", "1:8", "1:2"]  # not 1:4: Betaflight before 2026.12.2 can ignore throttle, then jump to full


class Refused(Exception):
    pass


class Nomad:
    def __init__(self, port: str):
        self.radio = Radio(open_serial(port))
        self.gate = SafetyGate()
        self.inbox: list[tuple[int, bytes]] = []
        self.radio._parser.feed = self._tap(self.radio._parser.feed)

    def _tap(self, feed):
        def tapped(data):
            frames = feed(data)
            self.inbox += [f for f in frames if f[0] in (INFO, ENTRY) and f[1][:2] == bytes([HANDSET, NOMAD])]
            return frames
        return tapped

    def run(self, seconds: float, until=None):
        """Keep the disarmed channels going while waiting."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            now = time.monotonic()
            self.radio.poll(now)
            self.radio.send(self.gate.step(now, False, None, Health()))
            if not self.radio.alive:
                raise Refused("serial port lost")
            if until and (found := until()) is not None:
                return found
            time.sleep(0.02)
        return None

    def ask(self, ftype: int, payload: bytes, answer, tries: int = 5):
        """Send a question, which is safe to repeat, until it is answered."""
        for _ in range(tries):
            self.inbox.clear()
            self.radio.write(crsf.frame(ftype, bytes([NOMAD, HANDSET]) + payload))
            if (found := self.run(0.5, lambda: next((p[2:] for t, p in self.inbox if answer(t, p[2:])), None))):
                return found
        raise Refused(f"no answer to message {ftype:#x} {payload.hex()}")

    def device(self) -> tuple[str, tuple, int]:
        name, _, rest = self.ask(PING, b"", lambda t, p: t == INFO).partition(b"\0")
        if rest[:4] != b"ELRS" or len(rest) < 14:
            raise Refused("not an ELRS device")
        return name.decode(), tuple(rest[9:12]), rest[12]

    def field(self, i: int) -> dict:
        data, chunk = b"", 0
        while True:
            p = self.ask(READ, bytes([i, chunk]), lambda t, p: t == ENTRY and p[0] == i)
            data += p[2:]
            if p[1] == 0:
                break
            chunk += 1
        kind = data[1] & ~HIDDEN
        name, _, rest = data[2:].partition(b"\0")
        out = {"id": i, "type": kind, "name": name.decode("latin1")}
        if kind == SELECTION:
            options, _, tail = rest.partition(b"\0")
            out |= {"options": options.decode("latin1").split(";"), "value": tail[0]}
        elif kind != COMMAND:
            out["raw"] = rest.hex()
        return out

    def fields(self, count: int) -> dict[int, dict]:
        return {i: self.field(i) for i in range(1, count + 1)}


def find_ratio(fields: dict[int, dict]) -> dict:
    found = [f for f in fields.values() if f["name"] == NAME]
    if len(found) != 1 or found[0]["type"] != SELECTION or found[0]["options"] != OPTIONS:
        raise Refused(f"unexpected {NAME} setting: {found}")
    return found[0]


def selections(fields: dict[int, dict]) -> dict[str, str]:
    return {f"{i} {f['name']}": f["options"][f["value"]] if f["value"] < len(f["options"]) else str(f["value"])
            for i, f in fields.items() if f["type"] == SELECTION}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--set", choices=ALLOWED, dest="ratio")
    ap.add_argument("--save", type=Path, help="write the settings read before any change to this file")
    args = ap.parse_args()
    nomad = Nomad(args.port)
    try:
        nomad.run(6, lambda: True if crsf.LINK in nomad.radio.state else None)
        name, version, count = nomad.device()
        print(f"{name}, ELRS {'.'.join(map(str, version))}, {count} settings")
        if (name, version) != (DEVICE, VERSION):
            raise Refused(f"expected {DEVICE} on ELRS {'.'.join(map(str, VERSION))}")
        before = nomad.fields(count)
        ratio = find_ratio(before)
        for k, v in selections(before).items():
            print(f"  {k}: {v}")
        if args.save:
            args.save.write_text(json.dumps(before, indent=1))
        if not args.ratio:
            print("read only, nothing changed")
            return
        wanted = OPTIONS.index(args.ratio)
        if ratio["value"] == wanted:
            print(f"{NAME} is already {args.ratio}, nothing changed")
            return
        nomad.radio.write(crsf.frame(WRITE, bytes([NOMAD, HANDSET, ratio["id"], wanted])))
        nomad.run(8)
        after = nomad.fields(count)
        a, b = selections(before), selections(after)
        changed = {k: (a.get(k), b.get(k)) for k in a | b if a.get(k) != b.get(k)}
        print("changed:", changed)
        if set(changed) != {f"{ratio['id']} {NAME}"} or after[ratio["id"]]["value"] != wanted:
            raise Refused("the settings are not as expected after the write")
        print("confirmed: only the telemetry ratio changed")
    except Refused as e:
        sys.exit(f"stopped: {e}")
    finally:
        nomad.radio.close()


if __name__ == "__main__":
    main()
