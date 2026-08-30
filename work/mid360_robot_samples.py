"""Multi-view robot sample features and deterministic offline template building."""

from dataclasses import dataclass
import math

import numpy as np

try:
    from mid360_candidate_providers import GridComponentCandidateProvider
    from mid360_robot_tracking import RobotTrackingConfig
except ModuleNotFoundError:
    from work.mid360_candidate_providers import GridComponentCandidateProvider
    from work.mid360_robot_tracking import RobotTrackingConfig


MODEL_FEATURES = (
    "extent_x_m",
    "extent_y_m",
    "extent_z_m",
    "center_z_m",
    "log_point_count",
    "xy_eigen_major",
    "xy_eigen_minor",
    "xy_axis_ratio",
    "voxel_count_10cm",
    "point_density",
)
HOLDOUT_VIEW_BINS = (2, 6)


def _finite_xy(value, name):
    result = np.asarray(value, dtype=np.float64)
    if result.shape != (2,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must be finite XY")
    return result


def wrap_angle(angle_rad):
    value = float(angle_rad)
    if not math.isfinite(value):
        raise ValueError("angle must be finite")
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def relative_view_angle(robot_xy, robot_yaw_rad, lidar_xy):
    robot = _finite_xy(robot_xy, "robot_xy")
    lidar = _finite_xy(lidar_xy, "lidar_xy")
    delta = robot - lidar
    if float(np.linalg.norm(delta)) <= 1e-9:
        raise ValueError("robot and lidar positions must differ")
    bearing = math.atan2(float(delta[1]), float(delta[0]))
    return wrap_angle(float(robot_yaw_rad) - bearing)


def view_bin(view_angle_rad):
    degrees = math.degrees(wrap_angle(view_angle_rad)) % 360.0
    return int(math.floor((degrees + 22.5) / 45.0)) % 8


def distance_bin(distance_m):
    value = float(distance_m)
    if not math.isfinite(value) or value < 0:
        raise ValueError("distance must be finite and non-negative")
    if value < 2.0:
        return "NEAR"
    if value < 3.0:
        return "MID"
    return "FAR"


def candidate_feature_vector(points_xyz):
    points = np.asarray(points_xyz, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3 or len(points) < 3:
        raise ValueError("candidate points must be finite (N,3) with N>=3")
    if not np.isfinite(points).all():
        raise ValueError("candidate points must be finite")
    lower = np.percentile(points, 5.0, axis=0)
    upper = np.percentile(points, 95.0, axis=0)
    extent = upper - lower
    center = np.median(points, axis=0)
    covariance = np.cov(points[:, :2], rowvar=False, ddof=0)
    eigenvalues = np.sort(np.linalg.eigvalsh(covariance))[::-1]
    major = max(float(eigenvalues[0]), 0.0)
    minor = max(float(eigenvalues[1]), 0.0)
    keys = np.unique(np.floor(points / .10).astype(np.int64), axis=0)
    volume = max(float(np.prod(np.maximum(extent, .05))), 1e-6)
    return {
        "extent_x_m": float(extent[0]),
        "extent_y_m": float(extent[1]),
        "extent_z_m": float(extent[2]),
        "center_z_m": float(center[2]),
        "point_count": float(len(points)),
        "log_point_count": float(math.log(len(points) + 1.0)),
        "xy_eigen_major": major,
        "xy_eigen_minor": minor,
        "xy_axis_ratio": float(major / max(minor, 1e-6)),
        "voxel_count_10cm": float(len(keys)),
        "point_density": float(len(points) / volume),
        "center_x_m": float(center[0]),
        "center_y_m": float(center[1]),
    }


def _map_transform(payload):
    rotation = np.asarray(payload["rotation_training_from_ground_rows"], dtype=np.float64)
    translation = np.asarray(payload["translation_training_from_ground_m"], dtype=np.float64)
    if rotation.shape != (2, 2) or translation.shape != (2,):
        raise ValueError("invalid map transform")
    return rotation, translation


def select_candidate_features(
    foreground_ground_frames,
    expected_training_xy,
    map_transform,
    *,
    max_center_error_m=.60,
    config=None,
):
    """Select the GRID candidate nearest one known map position in every frame."""
    expected = _finite_xy(expected_training_xy, "expected_training_xy")
    rotation, translation = _map_transform(map_transform)
    provider = GridComponentCandidateProvider(config or RobotTrackingConfig())
    selected = []
    for foreground in foreground_ground_frames:
        candidates = provider.generate(foreground)
        ranked = []
        for candidate in candidates:
            center_training = rotation @ candidate.center_xyz[:2] + translation
            error = float(np.linalg.norm(center_training - expected))
            if error <= float(max_center_error_m):
                ranked.append((error, -candidate.point_count, candidate))
        if ranked:
            candidate = min(ranked, key=lambda value: (value[0], value[1]))[2]
            selected.append(candidate_feature_vector(candidate.points_xyz))
    return tuple(selected)


@dataclass(frozen=True)
class RobotSampleWindow:
    window_id: str
    point_id: str
    robot_training_xy: tuple[float, float]
    lidar_training_xy: tuple[float, float]
    robot_yaw_rad: float
    frame_features: tuple[dict, ...]

    def __post_init__(self):
        window_id = str(self.window_id).strip()
        point_id = str(self.point_id).strip()
        if not window_id or not point_id:
            raise ValueError("window and point IDs must be non-empty")
        robot = _finite_xy(self.robot_training_xy, "robot_training_xy")
        lidar = _finite_xy(self.lidar_training_xy, "lidar_training_xy")
        yaw = float(self.robot_yaw_rad)
        if not math.isfinite(yaw):
            raise ValueError("robot_yaw_rad must be finite")
        features = tuple(dict(item) for item in self.frame_features)
        for feature in features:
            missing = set(MODEL_FEATURES) - set(feature)
            if missing or any(not math.isfinite(float(feature[name])) for name in MODEL_FEATURES):
                raise ValueError("frame feature vector is incomplete or non-finite")
        object.__setattr__(self, "window_id", window_id)
        object.__setattr__(self, "point_id", point_id)
        object.__setattr__(self, "robot_training_xy", tuple(map(float, robot)))
        object.__setattr__(self, "lidar_training_xy", tuple(map(float, lidar)))
        object.__setattr__(self, "robot_yaw_rad", yaw)
        object.__setattr__(self, "frame_features", features)


def _robust_summary(feature_rows):
    matrix = np.asarray(
        [[float(row[name]) for name in MODEL_FEATURES] for row in feature_rows],
        dtype=np.float64,
    )
    median = np.median(matrix, axis=0)
    mad = np.median(np.abs(matrix - median), axis=0)
    return {
        "support_count": len(matrix),
        "median": {name: float(value) for name, value in zip(MODEL_FEATURES, median)},
        "mad": {
            name: float(max(value, 1e-3)) for name, value in zip(MODEL_FEATURES, mad)
        },
    }


def build_robot_identity_model(windows):
    """Build immutable distance/view templates and report matrix completeness."""
    values = tuple(windows)
    if not values or any(not isinstance(value, RobotSampleWindow) for value in values):
        raise ValueError("RobotSampleWindow values are required")
    ids = [value.window_id for value in values]
    if len(set(ids)) != len(ids):
        raise ValueError("window IDs must be unique")
    point_ids = sorted({value.point_id for value in values})
    per_point_bins = {point_id: [] for point_id in point_ids}
    sparse_windows = []
    training_rows = {}
    window_reports = []
    training_count = 0
    holdout_count = 0
    for window in values:
        robot = np.asarray(window.robot_training_xy)
        lidar = np.asarray(window.lidar_training_xy)
        distance = float(np.linalg.norm(robot - lidar))
        angle = relative_view_angle(robot, window.robot_yaw_rad, lidar)
        bin_index = view_bin(angle)
        bucket = distance_bin(distance)
        per_point_bins[window.point_id].append(bin_index)
        sparse = len(window.frame_features) < 57
        if sparse:
            sparse_windows.append(window.window_id)
        holdout = bin_index in HOLDOUT_VIEW_BINS
        if holdout:
            holdout_count += 1
        else:
            training_count += 1
            if not sparse:
                training_rows.setdefault((bucket, bin_index), []).extend(window.frame_features)
        window_reports.append(
            {
                "window_id": window.window_id,
                "point_id": window.point_id,
                "valid_candidate_frames": len(window.frame_features),
                "view_angle_deg": math.degrees(angle),
                "view_bin": bin_index,
                "distance_m": distance,
                "distance_bin": bucket,
                "holdout": holdout,
                "verdict": "PASS" if not sparse else "FAIL",
            }
        )
    missing = []
    duplicates = []
    for point_id, bins in per_point_bins.items():
        for bin_index in range(8):
            count = bins.count(bin_index)
            if count == 0:
                missing.append(f"{point_id}:view{bin_index}")
            elif count > 1:
                duplicates.append(f"{point_id}:view{bin_index}")
    templates = {}
    for (bucket, bin_index), rows in sorted(training_rows.items()):
        templates.setdefault(bucket, {})[str(bin_index)] = _robust_summary(rows)
    production_ready = bool(
        len(point_ids) == 4
        and not missing
        and not duplicates
        and not sparse_windows
        and len(values) == 32
    )
    model = {
        "schema": "mid360-robot-identity-model-v1",
        "view_bin_width_deg": 45,
        "distance_bins_m": {"NEAR_max": 2.0, "MID_max": 3.0},
        "holdout_view_bins": list(HOLDOUT_VIEW_BINS),
        "feature_names": list(MODEL_FEATURES),
        "templates": templates,
        "online_update": False,
    }
    report = {
        "schema": "mid360-robot-samples-report-v1",
        "production_ready": production_ready,
        "point_count": len(point_ids),
        "window_count": len(values),
        "training_window_count": training_count,
        "holdout_window_count": holdout_count,
        "missing_windows": missing,
        "duplicate_windows": duplicates,
        "sparse_windows": sparse_windows,
        "windows": window_reports,
    }
    return {"model": model, "report": report}
