"""NAPA (github.com/zwatx/NAPA, Zachary Wilson): a sparse-sampling CPU AprilTag detector.

NapaBackend has the same detect(gray) as WPILib's AprilTagDetector and returns detections
with the same getId / getHamming / getDecisionMargin / getCenter / getCorner(k), in
WPILib's corner order and pixel convention, so the solver, filters and stream overlay
don't care which detector ran.

NAPA reports OpenCV's corner order (upstream's p1, p0, p3, p2) with (0, 0) at the centre
of the top-left pixel. Upstream AprilTag, and so WPILib, puts (0, 0) at that pixel's
top-left corner. So corner k here is NAPA's corner PERMUTATION[k] plus half a pixel.

NAPA is GPL-3.0 (with a credit term: see its NOTICE). It's an optional install
(`pip install napa-vision`), not in requirements.txt.
"""

from __future__ import annotations

import numpy as np

PERMUTATION = (1, 0, 3, 2)
MAX_HAMMING = 2  # as WPILib's addFamily default; the solver's max_hamming filters further


class _Point:
    __slots__ = ("x", "y")

    def __init__(self, x: float, y: float):
        self.x, self.y = x, y


class NapaDetection:
    __slots__ = ("_id", "_hamming", "_margin", "_center", "_corners")

    def __init__(self, obs):
        self._id = int(obs.tag_id)
        self._hamming = int(obs.hamming or 0)
        self._margin = float(obs.decision_margin or 0.0)
        c = np.asarray(obs.corners, dtype=float)
        self._corners = [_Point(c[i][0] + 0.5, c[i][1] + 0.5) for i in PERMUTATION]
        center = np.asarray(obs.center, dtype=float)
        self._center = _Point(center[0] + 0.5, center[1] + 0.5)

    def getId(self) -> int:
        return self._id

    def getHamming(self) -> int:
        return self._hamming

    def getDecisionMargin(self) -> float:
        return self._margin

    def getCenter(self):
        return self._center

    def getCorner(self, k: int):
        return self._corners[k]


class NapaBackend:
    backend = "napa"
    on_gpu = False

    def __init__(self, family: str = "tag36h11", min_tag_px: int = 16):
        from napa_vision import NapaDetector  # optional dependency

        self.min_tag_px = min_tag_px
        self._det = NapaDetector(family=family, min_tag_px=int(min_tag_px), max_hamming=MAX_HAMMING)

    def detect(self, gray: np.ndarray):
        return [NapaDetection(o) for o in self._det.detect(np.ascontiguousarray(gray))]
