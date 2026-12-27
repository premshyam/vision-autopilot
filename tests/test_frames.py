import cv2
import numpy as np
import pytest

from fpv_autopilot.frames import replay


@pytest.fixture
def video(tmp_path):
    path = str(tmp_path / "v.avi")
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"MJPG"), 60, (64, 48))
    assert out.isOpened()
    for i in range(10):
        out.write(np.full((48, 64, 3), i * 20, np.uint8))
    out.release()
    return path


def test_replay_order_and_timestamps(video):
    frames = list(replay(video))
    assert [round(f.image.mean() / 20) for f in frames] == list(range(10))
    assert np.diff([f.t for f in frames]) == pytest.approx(1 / 60, abs=1e-3)


def test_replay_step_skips_frames(video):
    frames = list(replay(video, step=2))
    assert [round(f.image.mean() / 20) for f in frames] == [1, 3, 5, 7, 9]
    assert np.diff([f.t for f in frames]) == pytest.approx(1 / 30, abs=1e-3)


def test_missing_file_is_an_error(tmp_path):
    with pytest.raises(OSError):
        next(replay(str(tmp_path / "missing.mp4")))
