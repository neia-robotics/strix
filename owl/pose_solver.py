"""Turns AprilTag detections from one camera frame into a robot pose + std devs.

- 2+ tags: one multi-tag solvePnP (SQPNP) using every corner of every visible tag.
- 1 tag:   IPPE gives two candidate poses (the planar flip ambiguity). Both are
           returned; the robot picks the one whose heading matches its gyro, like
           6328's Northstar. ambiguity = best_error / other_error (PhotonVision's
           definition); above max_single_tag_ambiguity the frame is rejected.
- Std devs use 6328's heuristic: coeff * avgDistance^2 / tagCount^2 * cameraFactor.

Coordinate frames:
  OpenCV camera: x right, y down, z forward
  WPILib:        x forward, y left, z up (field is blue-origin)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from collections import Counter

import cv2
import numpy as np
from robotpy_apriltag import AprilTagDetection, AprilTagDetector, AprilTagFieldLayout
from wpimath.geometry import Pose3d, Rotation3d, Transform3d, Translation3d

# Columns are the WPILib camera axes expressed in OpenCV camera coordinates.
_CV_TO_WPI = np.array(
    [
        [0.0, -1.0, 0.0],
        [0.0, 0.0, -1.0],
        [1.0, 0.0, 0.0],
    ]
)


@dataclass
class DetectorSettings:
    family: str = "tag36h11"
    quad_decimate: float = 2.0
    num_threads: int = 2
    refine_edges: bool = True
    # WPILib's default is 300, which silently drops small/far tags once decimation
    # is on. 20 kept every tag a 1.0 decimation run found, at ~1/3 the CPU.
    min_cluster_pixels: int = 20
    # "cpu" = WPILib's detector. "cuda" = the GPU detector (Jetson; see cuda_detector.py),
    # which falls back to the CPU one if it can't run. "napa" = NAPA on the CPU
    # (napa_detector.py), which falls back to WPILib's if napa-vision isn't installed.
    backend: str = "cpu"
    cuda_library: str = ""  # path to libapriltag_gpu_capi.so; empty = look next to the code
    # "napa" backend (optional `pip install napa-vision`): the smallest tag side, in pixels,
    # it's guaranteed to sample. NAPA's own default, 32, missed half the 16-24 px tags on
    # real FRC frames; 16 found 98% of the tags full-resolution AprilTag found.
    napa_min_tag_px: int = 16


def make_detector(ds: DetectorSettings, log=print):
    cpu = _make_cpu_detector(ds)
    if ds.backend == "cpu":
        return cpu
    if ds.backend == "napa":
        try:
            from napa_detector import NapaBackend

            return NapaBackend(ds.family, ds.napa_min_tag_px, cpu_factory=lambda: cpu, log=log)
        except ImportError:
            log("napa detector: napa-vision isn't installed (pip install -r requirements-napa.txt) "
                "-- using the CPU detector")
            return cpu
    if ds.backend != "cuda":
        raise ValueError(f'detector backend must be "cpu", "cuda" or "napa", not {ds.backend!r}')
    from cuda_detector import CudaDetector

    return CudaDetector(ds, cpu.getConfig(), cpu.getQuadThresholdParameters(),
                        lambda: cpu, log)


def _make_cpu_detector(ds: DetectorSettings) -> AprilTagDetector:
    det = AprilTagDetector()
    det.addFamily(ds.family)
    cfg = det.getConfig()
    cfg.quadDecimate = ds.quad_decimate
    cfg.numThreads = ds.num_threads
    cfg.refineEdges = ds.refine_edges
    det.setConfig(cfg)
    q = det.getQuadThresholdParameters()
    q.minClusterPixels = ds.min_cluster_pixels
    det.setQuadThresholdParameters(q)
    return det


@dataclass
class SolverSettings:
    tag_size_m: float = 0.1651
    max_reprojection_error_px: float = 3.0  # maximum RMS corner error for ANY tag; tune from recordings
    max_hamming: int = 0
    min_decision_margin: float = 25.0
    max_single_tag_ambiguity: float = 0.4  # the robot's gyro resolves the rest
    max_tag_distance_m: float = 6.0
    field_border_margin_m: float = 0.5
    max_z_error_m: float = 0.75


@dataclass
class PoseResult:
    robot_pose: Pose3d  # best candidate (lowest reprojection error that passed the filters)
    camera_pose: Pose3d
    alt_robot_pose: Pose3d  # single tag: the other IPPE candidate; otherwise == robot_pose
    tag_ids: list[int]
    avg_tag_distance: float
    ambiguity: float
    reprojection_error: float
    std_dev_factor: float  # avg_dist^2 / tag_count^2 * camera factor; the robot applies coefficients

    @property
    def tag_mask(self) -> int:
        mask = 0
        for tid in self.tag_ids:
            if 0 <= tid < 64:
                mask |= 1 << tid
        return mask


class PoseSolver:
    def __init__(self, layout: AprilTagFieldLayout, settings: SolverSettings):
        self.layout = layout
        self.s = settings
        self.last_reject: str | None = None  # why the last solve() returned None (for the stream overlay)
        self.field_length = layout.getFieldLength()
        self.field_width = layout.getFieldWidth()

        # Precompute field-frame corners for every tag, in the same order the
        # detector reports them (bottom-left, bottom-right, top-right, top-left
        # as seen by a viewer looking at the tag). Tag +X points out of the face.
        h = settings.tag_size_m / 2.0
        local = [(0.0, -h, -h), (0.0, h, -h), (0.0, h, h), (0.0, -h, h)]
        self.tag_corners: dict[int, np.ndarray] = {}
        self.tag_positions: dict[int, Translation3d] = {}
        for tag in layout.getTags():
            pts = []
            for x, y, z in local:
                p = tag.pose.transformBy(Transform3d(Translation3d(x, y, z), Rotation3d()))
                pts.append((p.X(), p.Y(), p.Z()))
            self.tag_corners[tag.ID] = np.array(pts, dtype=np.float64)
            self.tag_positions[tag.ID] = tag.pose.translation()

    def filter_detections(self, detections: list[AprilTagDetection]) -> list[AprilTagDetection]:
        out = []
        counts = Counter(d.getId() for d in detections)
        for d in detections:
            if counts[d.getId()] != 1:
                continue  # no safe way to choose between duplicate IDs
            if d.getId() not in self.tag_corners:
                continue
            if d.getHamming() > self.s.max_hamming:
                continue
            if not math.isfinite(d.getDecisionMargin()) or d.getDecisionMargin() < self.s.min_decision_margin:
                continue
            out.append(d)
        return out

    def solve(
        self,
        detections: list[AprilTagDetection],
        camera_matrix: np.ndarray,
        dist_coeffs: np.ndarray,
        robot_to_camera: Transform3d,
        std_dev_factor: float = 1.0,
    ) -> PoseResult | None:
        self.last_reject = None
        self.last_quality = {}
        if not math.isfinite(std_dev_factor) or std_dev_factor <= 0:
            self.last_reject = "invalid confidence factor"
            return None
        dets = self.filter_detections(detections)
        if not dets:
            self.last_reject = "no usable tags (decision margin, hamming or unknown id)" if detections else None
            return None

        ids = [d.getId() for d in dets]
        obj = np.concatenate([self.tag_corners[i] for i in ids])
        img = np.array(
            [[d.getCorner(k).x, d.getCorner(k).y] for d in dets for k in range(4)],
            dtype=np.float64,
        )

        if not np.isfinite(img).all() or not np.isfinite(camera_matrix).all() or not np.isfinite(dist_coeffs).all():
            self.last_reject = "nonfinite image or calibration"
            return None
        ambiguity = 0.0
        if len(dets) == 1:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
                obj, img, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_IPPE
            )
            if n < 1:
                self.last_reject = "pose solve failed"
                return None
            errs = np.asarray(errs).flatten()
            order = [int(i) for i in np.argsort(errs)]
            if n > 1:
                alt = float(errs[order[1]])
                ambiguity = float(errs[order[0]]) / alt if alt > 1e-9 else 1.0
                if ambiguity > self.s.max_single_tag_ambiguity:
                    self.last_reject = f"single-tag ambiguity {ambiguity:.2f} > {self.s.max_single_tag_ambiguity:.2f}"
                    return None
            candidates = [(rvecs[i], tvecs[i], float(errs[i])) for i in order]
        else:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(
                obj, img, camera_matrix, dist_coeffs, flags=cv2.SOLVEPNP_SQPNP
            )
            if n < 1:
                self.last_reject = "pose solve failed"
                return None
            candidates = [(rvecs[0], tvecs[0], float(np.asarray(errs).flatten()[0]))]

        # Keep the candidates that pass the field/height checks, best first. A single-tag
        # flip that lands off the field or in the air is dropped here, which leaves the
        # robot only the plausible one.
        valid = []
        for rvec, tvec, reproj in candidates:
            if not np.isfinite(rvec).all() or not np.isfinite(tvec).all() or not math.isfinite(reproj):
                self.last_reject = "nonfinite pose solution"
                continue
            projected, _ = cv2.projectPoints(obj, rvec, tvec, camera_matrix, dist_coeffs)
            errors = np.linalg.norm(projected.reshape(-1, 2) - img, axis=1).reshape(-1, 4)
            rms = np.sqrt(np.mean(errors ** 2, axis=1))
            if not valid:  # keep residuals for the selected candidate, not a later rejected flip
                self.last_quality = {str(tid): float(err) for tid, err in zip(ids, rms)}
            rotation, _ = cv2.Rodrigues(rvec)
            depths = (obj @ rotation.T + tvec.reshape(1, 3))[:, 2]
            if not np.isfinite(rms).all() or max(rms) > self.s.max_reprojection_error_px or min(depths) <= 0:
                self.last_reject = "inconsistent tag corners / reprojection error"
                continue
            camera_pose = self._camera_pose(rvec, tvec)
            robot_pose = camera_pose.transformBy(robot_to_camera.inverse())
            reject = self._pose_reject(robot_pose)
            if reject is None:
                valid.append((camera_pose, robot_pose, reproj))
            elif not valid and self.last_reject is None:
                self.last_reject = reject  # report the best candidate's reason
        if not valid:
            return None
        self.last_reject = None
        camera_pose, robot_pose, reproj = valid[0]
        alt_robot_pose = valid[1][1] if len(valid) > 1 else robot_pose

        cam_t = camera_pose.translation()
        avg_dist = sum(self.tag_positions[i].distance(cam_t) for i in ids) / len(ids)
        if avg_dist > self.s.max_tag_distance_m:
            self.last_reject = f"tags too far: {avg_dist:.1f} m > {self.s.max_tag_distance_m:.1f} m"
            return None

        # Trust shrinks with distance^2 and grows with tag count^2. The robot turns this
        # into std devs with its own (tunable) coefficients.
        factor = (avg_dist**2) / (len(ids) ** 2) * std_dev_factor

        return PoseResult(
            robot_pose=robot_pose,
            camera_pose=camera_pose,
            alt_robot_pose=alt_robot_pose,
            tag_ids=ids,
            avg_tag_distance=avg_dist,
            ambiguity=ambiguity,
            reprojection_error=reproj,
            std_dev_factor=factor,
        )

    @staticmethod
    def _camera_pose(rvec, tvec) -> Pose3d:
        """solvePnP gives field -> OpenCV-camera. Invert to get the camera pose in the field."""
        R, _ = cv2.Rodrigues(rvec)
        position = (-R.T @ tvec).flatten()
        return Pose3d(
            Translation3d(float(position[0]), float(position[1]), float(position[2])),
            Rotation3d(R.T @ _CV_TO_WPI),
        )

    def _pose_reject(self, robot_pose: Pose3d) -> str | None:
        """Why this robot pose is impossible (off the field / flying / underground), or None."""
        m = self.s.field_border_margin_m
        if not (-m <= robot_pose.X() <= self.field_length + m and -m <= robot_pose.Y() <= self.field_width + m):
            return f"pose off field ({robot_pose.X():.1f}, {robot_pose.Y():.1f})"
        if abs(robot_pose.Z()) > self.s.max_z_error_m:
            return f"robot height {robot_pose.Z():.2f} m (check robot_to_camera?)"
        return None
