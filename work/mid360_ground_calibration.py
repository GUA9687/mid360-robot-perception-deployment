"""Deterministic floor-plane fitting and Mid-360 ground-frame construction."""

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class GroundCalibration:
    normal_up: np.ndarray
    plane_d: float
    ground_origin_in_lidar: np.ndarray
    rotation_ground_from_lidar: np.ndarray
    radar_height_m: float
    metrics: dict

    def to_transform_dict(self):
        return {
            "schema": "mid360-ground-transform-v1",
            "source_frame": "livox_frame",
            "target_frame": "mid360_ground",
            "floor_plane_lidar": {
                "equation": "normal dot point + d = 0",
                "normal_up": self.normal_up.astype(float).tolist(),
                "d": float(self.plane_d),
            },
            "ground_origin_in_lidar": self.ground_origin_in_lidar.astype(float).tolist(),
            "rotation_world_from_lidar_rows": self.rotation_ground_from_lidar.astype(float).tolist(),
            "radar_height_m": float(self.radar_height_m),
            "fit_quality": dict(self.metrics),
        }


def _points(value, name, minimum):
    try:
        points = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be finite XYZ") from error
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < minimum:
        raise ValueError(f"{name} must contain at least {minimum} XYZ points")
    if not np.isfinite(points).all():
        raise ValueError(f"{name} must be finite XYZ")
    return points


def _orient_plane(normal, d):
    normal = np.asarray(normal, dtype=np.float64)
    normal /= np.linalg.norm(normal)
    d = float(d)
    if d < 0.0:
        normal = -normal
        d = -d
    return normal, d


def _fit_plane_covariance(points):
    center = np.mean(points, axis=0)
    centered = points - center
    covariance = centered.T @ centered / len(points)
    values, vectors = np.linalg.eigh(covariance)
    normal = vectors[:, int(np.argmin(values))]
    return _orient_plane(normal, -float(normal @ center))


def _ransac_plane(points, *, iterations, threshold_m, seed):
    rng = np.random.default_rng(int(seed))
    best = None
    for _ in range(int(iterations)):
        sample = points[rng.choice(len(points), 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        magnitude = float(np.linalg.norm(normal))
        if magnitude <= 1e-9:
            continue
        normal, d = _orient_plane(normal / magnitude, -float(normal @ sample[0]) / magnitude)
        if not 0.20 <= d <= 10.0:
            continue
        signed = points @ normal + d
        inliers = np.abs(signed) <= threshold_m
        count = int(inliers.sum())
        if count < max(30, int(math.ceil(len(points) * 0.10))):
            continue
        one_sided = float((signed >= -0.05).mean())
        score = count * one_sided
        rank = (score, count, one_sided, abs(float(normal[2])))
        if best is None or rank > best[0]:
            best = (rank, normal, d, inliers)
    if best is None:
        raise ValueError("ground plane was not found")
    normal, d = _fit_plane_covariance(points[best[3]])
    return normal, d


def _rotation_from_normal(normal):
    z_axis = np.asarray(normal, dtype=np.float64)
    native_x = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    x_axis = native_x - float(native_x @ z_axis) * z_axis
    if np.linalg.norm(x_axis) <= 1e-6:
        native_x = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        x_axis = native_x - float(native_x @ z_axis) * z_axis
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    y_axis /= np.linalg.norm(y_axis)
    rotation = np.vstack((x_axis, y_axis, z_axis))
    return rotation


def calibrate_ground(
    background_xyz,
    raw_xyz,
    *,
    iterations=4000,
    seed=20260830,
    background_threshold_m=0.08,
    refinement_thresholds=(0.08, 0.06, 0.05, 0.05),
):
    """Fit the one-sided dominant floor and construct a right-handed ground frame."""
    background = _points(background_xyz, "background_xyz", 30)
    raw = _points(raw_xyz, "raw_xyz", 100)
    if isinstance(iterations, bool) or int(iterations) < 20:
        raise ValueError("iterations must be at least 20")
    normal, d = _ransac_plane(
        background,
        iterations=int(iterations),
        threshold_m=float(background_threshold_m),
        seed=int(seed),
    )
    for threshold in refinement_thresholds:
        distances = np.abs(raw @ normal + d)
        inliers = raw[distances <= float(threshold)]
        if len(inliers) < 100:
            raise ValueError("too few raw ground inliers")
        normal, d = _fit_plane_covariance(inliers)
    if not 0.20 <= d <= 10.0:
        raise ValueError("ground height is invalid")
    distances = np.abs(raw @ normal + d)
    final_inliers = raw[distances <= 0.05]
    residuals = np.abs(final_inliers @ normal + d)
    if len(final_inliers) < 100:
        raise ValueError("too few final ground inliers")
    origin = -d * normal
    rotation = _rotation_from_normal(normal)
    projected = (final_inliers - origin) @ rotation.T
    span = np.percentile(projected[:, :2], 95.0, axis=0) - np.percentile(
        projected[:, :2], 5.0, axis=0
    )
    determinant = float(np.linalg.det(rotation))
    orthogonality = float(np.max(np.abs(rotation @ rotation.T - np.eye(3))))
    metrics = {
        "raw_inliers_within_5cm": int(len(final_inliers)),
        "median_abs_error_m": float(np.median(residuals)),
        "p95_abs_error_m": float(np.percentile(residuals, 95.0)),
        "p99_abs_error_m": float(np.percentile(residuals, 99.0)),
        "projected_p05_p95_span_m": span.astype(float).tolist(),
        "rotation_determinant": determinant,
        "orthogonality_max_abs_error": orthogonality,
    }
    if metrics["median_abs_error_m"] > 0.01 or metrics["p95_abs_error_m"] > 0.03:
        raise ValueError("ground fit residuals exceed acceptance limits")
    if abs(determinant - 1.0) > 1e-6 or orthogonality > 1e-6:
        raise ValueError("ground rotation is invalid")
    return GroundCalibration(
        normal_up=normal.copy(),
        plane_d=float(d),
        ground_origin_in_lidar=origin.copy(),
        rotation_ground_from_lidar=rotation.copy(),
        radar_height_m=float(d),
        metrics=metrics,
    )


def transform_points(points_xyz, calibration):
    """Transform finite lidar XYZ points into the fitted ground frame."""
    if not isinstance(calibration, GroundCalibration):
        raise ValueError("calibration must be GroundCalibration")
    points = _points(points_xyz, "points_xyz", 1)
    return (points - calibration.ground_origin_in_lidar) @ calibration.rotation_ground_from_lidar.T
