import json
import math
from pathlib import Path

import cv2
import numpy as np
import pytest

from config import load_config
from pose_solver import DetectorSettings, make_detector

CONFIG = str(Path(__file__).resolve().parents[1] / 'config.example.json')


def supersampled_tag(tag_id=7, cell=16, side=120.0, angle=0.3, jitter=6.0, seed=0):
    """A 4x-supersampled tag36h11 render with its exact black-square corners (WPILib's
    convention: (0, 0) at the top-left pixel's corner)."""
    rng = np.random.default_rng(seed)
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    m = cv2.rotate(cv2.aruco.generateImageMarker(d, tag_id, 8 * cell), cv2.ROTATE_180)
    m = cv2.copyMakeBorder(m, cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)
    s, ss, w, h = m.shape[0], 4, 400, 300
    sq = np.array([[-1, 1], [1, 1], [1, -1], [-1, -1]]) * side / 2 * 1.25
    rot = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    dst = (sq @ rot.T + [w / 2, h / 2] + rng.normal(0, jitter, (4, 2))).astype(np.float32)
    hc = cv2.getPerspectiveTransform(np.float32([[0, s], [s, s], [s, 0], [0, 0]]), dst)
    h4 = np.array([[ss, 0, -.5], [0, ss, -.5], [0, 0, 1]]) @ hc @ np.array([[1, 0, .5], [0, 1, .5], [0, 0, 1]])
    big = np.full((h * ss, w * ss), 90, np.uint8)
    warped = cv2.warpPerspective(m, h4, (w * ss, h * ss), flags=cv2.INTER_LINEAR, borderValue=0)
    mask = cv2.warpPerspective(np.full_like(m, 255), h4, (w * ss, h * ss), flags=cv2.INTER_NEAREST)
    big[mask > 0] = warped[mask > 0]
    img = cv2.resize(big, (w, h), interpolation=cv2.INTER_AREA)
    black = np.float32([[cell, s - cell], [s - cell, s - cell], [s - cell, cell], [cell, cell]])
    p = np.c_[black, np.ones(4)] @ hc.T
    return img, p[:, :2] / p[:, 2:]


def worst_corner_error(d, truth):
    return max(math.dist((d.getCorner(k).x, d.getCorner(k).y), truth[k]) for k in range(4))


@pytest.mark.parametrize('min_tag_px', [16, 22])
def test_napa_backend_matches_wpilib_conventions(min_tag_px):
    pytest.importorskip('napa_vision')
    img, truth = supersampled_tag(seed=2)
    det = make_detector(DetectorSettings(backend='napa', napa_min_tag_px=min_tag_px))
    assert det.backend == 'napa'
    d = next(iter(det.detect(img)))
    assert d.getId() == 7 and d.getHamming() == 0 and d.getDecisionMargin() > 25
    assert worst_corner_error(d, truth) < 0.1  # order and half-pixel convention both right
    # The centre is where the diagonals cross (as upstream's), not the corners' mean.
    p0, p1, p2, p3 = truth
    s_, _ = np.linalg.solve(np.array([p2 - p0, p1 - p3]).T, p1 - p0)
    crossing = p0 + s_ * (p2 - p0)
    c = d.getCenter()
    assert math.dist((c.x, c.y), crossing) < 0.1


def test_napa_missing_falls_back_to_wpilib(monkeypatch):
    import builtins
    real = builtins.__import__

    def fake(name, *a, **k):
        if name == 'napa_vision':
            raise ImportError('not installed')
        return real(name, *a, **k)

    monkeypatch.setattr(builtins, '__import__', fake)
    logged = []
    det = make_detector(DetectorSettings(backend='napa'), log=logged.append)
    assert type(det).__name__ == 'AprilTagDetector'
    assert logged and 'napa-vision' in logged[0]


def test_napa_settings_are_validated(tmp_path):
    raw = json.loads(Path(CONFIG).read_text())
    raw['detector'].update(backend='napa', napa_min_tag_px=4)
    p = tmp_path / 'c.json'
    p.write_text(json.dumps(raw))
    with pytest.raises(ValueError):
        load_config(str(p))
    raw['detector']['napa_min_tag_px'] = 16
    p.write_text(json.dumps(raw))
    cfg = load_config(str(p))
    assert cfg.detector.backend == 'napa' and cfg.detector.napa_min_tag_px == 16
