"""Persistent target extraction and 2D ground-to-training map calibration."""

from dataclasses import dataclass
import math

import numpy as np

try:
    from mid360_foreground import foreground_mask
    from mid360_coverage import extract_position_specific_components
    from mid360_rerun_pipeline import transform_xyz
except ModuleNotFoundError:
    from work.mid360_foreground import foreground_mask
    from work.mid360_coverage import extract_position_specific_components
    from work.mid360_rerun_pipeline import transform_xyz


@dataclass(frozen=True)
class MapReference:
    reference_id: str
    target_training_xy: tuple[float, float]
    measured_ground_xy: tuple[float, float]

    def __post_init__(self):
        reference_id = str(self.reference_id).strip()
        if not reference_id:
            raise ValueError("reference_id must be non-empty")
        for name in ("target_training_xy", "measured_ground_xy"):
            value = np.asarray(getattr(self, name), dtype=np.float64)
            if value.shape != (2,) or not np.isfinite(value).all():
                raise ValueError(f"{name} must be finite XY")
            object.__setattr__(self, name, (float(value[0]), float(value[1])))
        object.__setattr__(self, "reference_id", reference_id)


@dataclass(frozen=True)
class MapCalibration:
    references: tuple[MapReference, ...]
    rotation_training_from_ground: np.ndarray
    translation_training_from_ground: np.ndarray
    predicted_training_xy: np.ndarray
    per_reference_error_m: dict
    rmse_m: float
    max_error_m: float

    def to_transform_dict(self):
        yaw = math.atan2(
            float(self.rotation_training_from_ground[1, 0]),
            float(self.rotation_training_from_ground[0, 0]),
        )
        return {
            "schema": "mid360-map-transform-v1",
            "source_frame": "mid360_ground",
            "target_frame": "training_map",
            "rotation_training_from_ground_rows": self.rotation_training_from_ground.astype(float).tolist(),
            "translation_training_from_ground_m": self.translation_training_from_ground.astype(float).tolist(),
            "yaw_training_from_ground_rad": yaw,
            "yaw_training_from_ground_deg": math.degrees(yaw),
            "fit": {
                "reference_ids": [value.reference_id for value in self.references],
                "per_reference_xy_error_m": dict(self.per_reference_error_m),
                "xy_rmse_m": self.rmse_m,
                "xy_max_error_m": self.max_error_m,
                "rotation_determinant": float(np.linalg.det(self.rotation_training_from_ground)),
                "orthogonality_max_abs_error": float(
                    np.max(
                        np.abs(
                            self.rotation_training_from_ground
                            @ self.rotation_training_from_ground.T
                            - np.eye(2)
                        )
                    )
                ),
            },
        }


@dataclass(frozen=True)
class TargetObservation:
    center_ground_xy: tuple[float, float]
    frame_count: int
    point_count: int
    stable_voxels: int
    extent_ground_xyz: tuple[float, float, float]


def extract_position_specific_target_centers(captures, ground_transform):
    """Extract one moving calibration target from each multi-position capture."""
    components = extract_position_specific_components(captures)
    observations = {}
    for point_id, component in components.items():
        ground = transform_xyz(component.lidar_points, ground_transform)
        ground = ground[(ground[:, 2] >= 0.05) & (ground[:, 2] <= 3.0)]
        if not len(ground):
            raise ValueError(f"position-specific target is empty for {point_id}")
        center = np.median(ground, axis=0)
        lower = np.percentile(ground, 5.0, axis=0)
        upper = np.percentile(ground, 95.0, axis=0)
        observations[point_id] = TargetObservation(
            center_ground_xy=(float(center[0]), float(center[1])),
            frame_count=len(component.points_per_frame),
            point_count=len(ground),
            stable_voxels=len(component.voxel_keys),
            extent_ground_xyz=tuple(float(value) for value in upper - lower),
        )
    return observations


def _non_collinear(points, name):
    centered = points - np.mean(points, axis=0)
    singular = np.linalg.svd(centered, compute_uv=False)
    if len(singular) < 2 or singular[1] <= 1e-6:
        raise ValueError(f"{name} are collinear")


def fit_map_calibration(references, *, max_rmse_m=0.05, max_error_m=0.08):
    """Fit a proper 2D rigid transform from ground measurements to targets."""
    values = tuple(references)
    if len(values) < 3 or any(not isinstance(value, MapReference) for value in values):
        raise ValueError("at least three MapReference values are required")
    ids = [value.reference_id for value in values]
    if len(set(ids)) != len(ids):
        raise ValueError("reference IDs must be unique")
    source = np.asarray([value.measured_ground_xy for value in values], dtype=np.float64)
    target = np.asarray([value.target_training_xy for value in values], dtype=np.float64)
    _non_collinear(source, "measured points")
    _non_collinear(target, "target points")
    source_center = np.mean(source, axis=0)
    target_center = np.mean(target, axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    u, _singular, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1, :] *= -1
        rotation = vt.T @ u.T
    translation = target_center - rotation @ source_center
    predicted = source @ rotation.T + translation
    errors = np.linalg.norm(predicted - target, axis=1)
    rmse = float(np.sqrt(np.mean(errors**2)))
    maximum = float(np.max(errors))
    if rmse > float(max_rmse_m) or maximum > float(max_error_m):
        raise ValueError(
            f"map calibration residuals are too large: rmse={rmse}, max={maximum}"
        )
    return MapCalibration(
        references=values,
        rotation_training_from_ground=rotation.copy(),
        translation_training_from_ground=translation.copy(),
        predicted_training_xy=predicted.copy(),
        per_reference_error_m={
            value.reference_id: float(error) for value, error in zip(values, errors)
        },
        rmse_m=rmse,
        max_error_m=maximum,
    )


def apply_map_transform(ground_xy, calibration):
    if not isinstance(calibration, MapCalibration):
        raise ValueError("calibration must be MapCalibration")
    points = np.asarray(ground_xy, dtype=np.float64)
    if points.shape == (2,):
        return calibration.rotation_training_from_ground @ points + calibration.translation_training_from_ground
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError("ground_xy must be finite XY rows")
    return points @ calibration.rotation_training_from_ground.T + calibration.translation_training_from_ground


def _xy_components(keys):
    cells = {(int(key[0]), int(key[1])) for key in keys}
    remaining = set(cells)
    components = []
    while remaining:
        start = min(remaining); remaining.remove(start)
        stack = [start]; component = []
        while stack:
            cell = stack.pop(); component.append(cell)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    neighbour = (cell[0] + dx, cell[1] + dy)
                    if neighbour in remaining:
                        remaining.remove(neighbour); stack.append(neighbour)
        components.append(set(component))
    return components


def extract_persistent_target_center(
    frames,
    background_model,
    ground_transform,
    *,
    voxel_size_m=0.10,
    min_presence_ratio=0.60,
):
    """Extract one unique persistent foreground object and return its ground XY center."""
    frame_list = list(frames)
    if len(frame_list) < 10:
        raise ValueError("at least ten target frames are required")
    presence = {}
    ground_frames = []
    for frame in frame_list:
        mask = foreground_mask(frame, background_model, margin_voxels=1, min_range=0.05)
        lidar_xyz = np.column_stack((frame["x"][mask], frame["y"][mask], frame["z"][mask]))
        if len(lidar_xyz):
            ground_xyz = transform_xyz(lidar_xyz, ground_transform)
            ground_xyz = ground_xyz[
                (ground_xyz[:, 2] >= 0.05) & (ground_xyz[:, 2] <= 3.0)
            ]
        else:
            ground_xyz = np.empty((0, 3), dtype=np.float64)
        ground_frames.append(ground_xyz)
        if len(ground_xyz):
            keys = np.unique(np.floor(ground_xyz / voxel_size_m).astype(np.int64), axis=0)
            for key in map(tuple, keys):
                presence[key] = presence.get(key, 0) + 1
    threshold = int(math.ceil(len(frame_list) * float(min_presence_ratio)))
    stable = {key: count for key, count in presence.items() if count >= threshold}
    if not stable:
        raise ValueError("no persistent calibration target")
    components = _xy_components(stable)
    ranked = []
    for xy_cells in components:
        keys = {key for key in stable if (key[0], key[1]) in xy_cells}
        score = sum(stable[key] for key in keys)
        ranked.append((score, len(keys), sorted(keys), keys))
    ranked.sort(key=lambda value: (value[0], value[1], value[2]), reverse=True)
    if len(ranked) > 1 and ranked[1][0] >= ranked[0][0] * 0.80:
        raise ValueError("persistent foreground is ambiguous")
    selected = ranked[0][3]
    selected_points = []
    for points in ground_frames:
        if not len(points):
            continue
        keys = np.floor(points / voxel_size_m).astype(np.int64)
        mask = np.array([tuple(key) in selected for key in keys], dtype=bool)
        if mask.any():
            selected_points.append(points[mask])
    if not selected_points:
        raise ValueError("calibration target points are empty")
    points = np.concatenate(selected_points, axis=0)
    center = np.median(points, axis=0)
    lower = np.percentile(points, 5.0, axis=0)
    upper = np.percentile(points, 95.0, axis=0)
    return TargetObservation(
        center_ground_xy=(float(center[0]), float(center[1])),
        frame_count=len(frame_list),
        point_count=len(points),
        stable_voxels=len(selected),
        extent_ground_xyz=tuple(float(value) for value in upper - lower),
    )
