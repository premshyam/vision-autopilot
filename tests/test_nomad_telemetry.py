import json
import os
import subprocess
import sys

import pytest
from test_radio import ROOT, FakeNomad

from fpv_autopilot import crsf
from fpv_autopilot.safety import ARM

RATIO = "Std;Off;1:128;1:64;1:32;1:16;1:8;1:4;1:2;Race"


class FakeElrs(FakeNomad):
    """Answers setting requests the way ELRS 4.1.0 does, 12 bytes at a time, losing every seventh answer."""

    def __init__(self):
        self.name, self.version, self.side_effect, self.writes, self.answers = b"RM Nomad X-Band", 0x040100, False, [], 0
        self.settings = {1: ["Packet Rate", "50Hz;250Hz", 1], 2: ["Telem Ratio", RATIO, 0], 3: ["Bind", None, 0],
                         4: ["Max Power", "10;25;50", 1]}
        super().__init__()
        inner = self.parser.feed
        self.parser.feed = lambda data: [self.handle(*f) or f for f in inner(data)]

    def reply(self, ftype, payload):
        self.answers += 1
        if self.answers % 7:
            os.write(self.master, crsf.frame(ftype, b"\xea\xee" + payload, 0xC8))

    def handle(self, ftype, p):
        if ftype == 0x28:
            self.reply(0x29, self.name + b"\0ELRS" + bytes(4) + self.version.to_bytes(4, "big") + bytes([4, 0]))
        elif ftype == 0x2C:
            name, options, value = self.settings[p[2]]
            body = bytes([0, 9]) + name.encode() + b"\0" + options.encode() + bytes([0, value, 0, 9, 0]) + b"\0" \
                if options else bytes([0, 13]) + name.encode() + b"\0" + bytes([0, 20]) + b"\0"
            chunks = [body[i:i + 12] for i in range(0, len(body), 12)]
            self.reply(0x2B, bytes([p[2], len(chunks) - 1 - p[3]]) + chunks[p[3]])
        elif ftype == 0x2D:
            self.writes.append((p[2], p[3]))
            self.settings[p[2]][2] = p[3]
            if self.side_effect:
                self.settings[4][2] = 2


@pytest.fixture
def elrs():
    n = FakeElrs()
    yield n
    n.close()


def run(elrs, *args):
    r = subprocess.run([sys.executable, str(ROOT / "tools/nomad_telemetry.py"), elrs.path, *args], capture_output=True,
                       text=True, timeout=60)
    assert elrs.frames and not any(ch[ARM] > 1200 for _, ch in elrs.frames)
    return r


def test_read_only_by_default(elrs, tmp_path):
    r = run(elrs, "--save", str(tmp_path / "s.json"))
    assert r.returncode == 0 and "2 Telem Ratio: Std" in r.stdout and elrs.writes == []
    assert json.loads((tmp_path / "s.json").read_text())["4"]["value"] == 1


def test_sets_only_the_ratio_and_only_once(elrs):
    r = run(elrs, "--set", "1:4")
    assert r.returncode == 0 and "only the telemetry ratio changed" in r.stdout, r
    assert elrs.writes == [(2, 7)]
    assert run(elrs, "--set", "1:4").returncode == 0 and len(elrs.writes) == 1


@pytest.mark.parametrize("attr,value", [("name", b"Other TX"), ("version", 0x040200)])
def test_refuses_an_unexpected_device(elrs, attr, value):
    setattr(elrs, attr, value)
    assert run(elrs, "--set", "1:4").returncode and elrs.writes == []


def test_refuses_if_the_setting_looks_different(elrs):
    elrs.settings[2][1] = RATIO.replace("1:128;", "")
    assert run(elrs, "--set", "1:4").returncode and elrs.writes == []


def test_reports_an_unexpected_side_effect(elrs):
    elrs.side_effect = True
    r = run(elrs, "--set", "1:4")
    assert r.returncode and "not as expected" in r.stderr


def test_dangerous_ratio_is_not_offered(elrs):
    r = subprocess.run([sys.executable, str(ROOT / "tools/nomad_telemetry.py"), elrs.path, "--set", "Off"],
                       capture_output=True)
    assert r.returncode and elrs.writes == []
