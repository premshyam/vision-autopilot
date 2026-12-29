import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import pytest

from fpv_autopilot import frames
from fpv_autopilot.frames import Frame, PlayRX, playrx_naps, playrx_slot
from fpv_autopilot.video_log import VideoLog, record

NOISE = np.random.default_rng(1).integers(60, 200, (48, 64, 3), np.uint8)
BLACK = np.zeros((48, 64, 3), np.uint8)


class App:
    """Stands in for the Play RX app. mode: live, frozen, black, silent or hangup."""

    def __init__(self, monkeypatch):
        self.mode, app = "live", self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_GET(self):
                self.send_response(200)
                self.end_headers()
                if self.path == "/api/slots":
                    self.wfile.write(json.dumps([{"slot": 1, "used": False}, {"slot": 2, "used": True}]).encode())
                    return
                n = 0
                try:
                    while app.mode != "hangup":
                        n += app.mode == "live"
                        if app.mode != "silent":
                            image = BLACK if app.mode == "black" else np.roll(NOISE, n * 8, axis=1)
                            data = cv2.imencode(".jpg", image)[1].tobytes()
                            self.wfile.write(b"--arxframe\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(data) + data + b"\r\n")
                        time.sleep(1 / 60)
                except OSError:
                    pass
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.url = f"http://127.0.0.1:{self.server.server_port}"
        monkeypatch.setattr(frames, "PLAYRX", self.url)
        monkeypatch.setenv("PLAYRX_URL", self.url)


@pytest.fixture
def app(monkeypatch):
    app = App(monkeypatch)
    yield app
    app.mode = "hangup"
    app.server.shutdown()


@pytest.fixture
def live(app):
    live = PlayRX(2)
    yield live
    live.close()


def test_it_finds_the_feed_only_while_the_app_runs(app, monkeypatch):
    assert playrx_slot() == 2
    monkeypatch.setattr(frames, "PLAYRX", "http://127.0.0.1:9")
    assert playrx_slot() is None


def test_pictures_arrive_with_the_time(live):
    first = live.next(timeout=3)
    second = live.next(first.t)
    assert first.good and first.image.shape == (48, 64, 3) and 0 < second.t - first.t < 0.2
    assert abs(time.monotonic() - second.t) < 0.2 and live.good_at


@pytest.mark.parametrize("mode", ["frozen", "black", "silent", "hangup"])
def test_a_lost_picture_is_not_good_and_it_comes_back(app, live, mode):
    assert live.next(timeout=3).good
    app.mode = mode
    time.sleep(0.4)
    stopped = live.good_at
    time.sleep(0.4)
    assert live.good_at == stopped
    app.mode = "live"
    time.sleep(1.5)
    assert time.monotonic() - live.good_at < 0.3 and live.process.poll() is None


def test_the_recorder_takes_it(app, tmp_path):
    log = VideoLog(tmp_path / "a.mkv", "playrx", "2", flow=True)
    time.sleep(4)
    assert log.state().startswith("video ") and log.motions
    log.close()
    assert cv2.VideoCapture(str(tmp_path / "a.mkv")).read()[0]


def test_a_picture_that_changes_size_is_still_recorded(tmp_path):
    class Pictures:
        skipped = 0

        def __init__(self):
            self.left = [Frame(i / 60, np.full((h, 64, 3), 90 + i, np.uint8)) for i, h in enumerate([48] * 5 + [40] * 5)]
            self.process = self
            self.returncode = 0

        def poll(self):
            return None if self.left else 0

        def next(self, after, timeout):
            return self.left.pop(0) if self.left else None

        def close(self):
            pass
    record(tmp_path / "a.mkv", Pictures, lambda: False, lambda r: None, min_free=0)
    video, count = cv2.VideoCapture(str(tmp_path / "a.mkv")), 0
    while video.read()[0]:
        count += 1
    assert count == len((tmp_path / "a.times").read_text().split()) == 10


@pytest.mark.parametrize("answer,fine", [("1", True), ("0", False), ("", False)])
def test_it_notices_that_macos_may_slow_the_app_down(tmp_path, monkeypatch, answer, fine):
    fake = tmp_path / "defaults"
    fake.write_text(f"#!/bin/sh\necho {answer}\n")
    fake.chmod(0o755)
    monkeypatch.setenv("PATH", f"{tmp_path}:/bin")
    assert (playrx_naps() is None) == fine
