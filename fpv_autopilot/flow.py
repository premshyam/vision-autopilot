"""Sparse optical flow on analog FPV frames, reduced to one global image motion per frame."""
from collections import deque
from dataclasses import dataclass

import cv2
import numpy as np

SIZE = (360, 240)


def static_mask() -> np.ndarray:
    """Usable image area: excludes the Meteor75's ducts and the Betaflight OSD, which never move."""
    w, h = SIZE
    mask = np.full((h, w), 255, np.uint8)
    boxes = [
        (0.00, 0.06, 0.28, 0.16),
        (0.00, 0.67, 0.29, 1.00),
        (0.71, 0.59, 1.00, 1.00),
        (0.42, 0.44, 0.55, 0.54),
        (0.00, 0.84, 1.00, 1.00),
    ]
    for x0, y0, x1, y1 in boxes:
        mask[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)] = 0
    return mask


@dataclass
class Motion:
    dx: float
    dy: float
    rot: float
    scale: float
    inliers: int
    tracked: int
    alike: float = 1.0  # how much the picture looks like the one LOOK_BACK_S earlier; 1 is the same, 0 nothing in common


LOOK_BACK_S = 0.5
SMALL = (45, 30)


class Likeness:
    """Compares each picture with the one LOOK_BACK_S earlier. Brightness and contrast don't matter."""

    def __init__(self):
        self._seen: deque[tuple[float, np.ndarray]] = deque()
        self._mask = cv2.resize(static_mask(), SMALL, interpolation=cv2.INTER_AREA) > 200

    def update(self, t: float, frame: np.ndarray) -> float:
        small = cv2.cvtColor(cv2.resize(frame, SMALL, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)[self._mask].astype(np.float32)
        small -= small.mean()
        self._seen.append((t, small))
        while len(self._seen) > 2 and t - self._seen[1][0] >= LOOK_BACK_S:
            self._seen.popleft()
        old = self._seen[0][1]
        size = float(np.sqrt((small @ small) * (old @ old)))
        return float(small @ old) / size if size > 0 else 0.0

    def reset(self) -> None:
        self._seen.clear()


class FlowTracker:
    def __init__(self, max_corners: int = 150, min_inliers: int = 12):
        self.mask = static_mask()
        self.max_corners = max_corners
        self.min_inliers = min_inliers
        self.prev = None

    def update(self, frame: np.ndarray) -> Motion | None:
        """Motion since the previous frame (pixels at SIZE, radians), or None if it can't be trusted."""
        gray = cv2.cvtColor(cv2.resize(frame, SIZE, interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        prev, self.prev = self.prev, gray
        if prev is None:
            return None
        pts = cv2.goodFeaturesToTrack(prev, self.max_corners, 0.01, 8, mask=self.mask)
        if pts is None or len(pts) < self.min_inliers:
            return None
        lk = dict(winSize=(21, 21), maxLevel=3)
        nxt, ok, _ = cv2.calcOpticalFlowPyrLK(prev, gray, pts, None, **lk)
        back, ok2, _ = cv2.calcOpticalFlowPyrLK(gray, prev, nxt, None, **lk)
        good = (ok & ok2).ravel().astype(bool) & (np.linalg.norm(back - pts, axis=2).ravel() < 1.0)
        if good.sum() < self.min_inliers:
            return None
        centre = np.array(SIZE, np.float32) / 2
        a, b = pts[good].reshape(-1, 2) - centre, nxt[good].reshape(-1, 2) - centre
        m, inl = cv2.estimateAffinePartial2D(a, b, method=cv2.RANSAC, ransacReprojThreshold=2.0)
        if m is None or inl.sum() < self.min_inliers:
            return None
        return Motion(m[0, 2], m[1, 2], float(np.arctan2(m[1, 0], m[0, 0])),
                      float(np.hypot(m[0, 0], m[1, 0])), int(inl.sum()), int(good.sum()))
