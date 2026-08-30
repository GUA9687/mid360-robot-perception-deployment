"""Deterministic multi-position robot coverage analysis for Mid-360 sites."""

from dataclasses import dataclass
import math

import numpy as np

try:
    from mid360_rerun_pipeline import transform_xyz
except ModuleNotFoundError:
    from work.mid360_rerun_pipeline import transform_xyz


@dataclass(frozen=True)
class CoverageCapture:
    point_id: str
    expected_training_xy: tuple[float, float]
    frames: tuple[np.ndarray, ...]

    def __init__(self, point_id, expected_training_xy, frames):
        point_id = str(point_id).strip()
        expected = np.asarray(expected_training_xy, dtype=np.float64)
        frame_values = tuple(frames)
        if not point_id:
            raise ValueError("point_id must be non-empty")
        if expected.shape != (2,) or not np.isfinite(expected).all():
            raise ValueError("expected_training_xy must be finite XY")
        if len(frame_values) < 100:
            raise ValueError("coverage capture requires at least 100 frames")
        for frame in frame_values[:100]:
            if not isinstance(frame, np.ndarray) or frame.dtype.names is None:
                raise ValueError("coverage frames must be structured arrays")
            if not {"x", "y", "z"}.issubset(frame.dtype.names):
                raise ValueError("coverage frames must include x, y, z")
        object.__setattr__(self, "point_id", point_id)
        object.__setattr__(
            self, "expected_training_xy", (float(expected[0]), float(expected[1]))
        )
        object.__setattr__(self, "frames", frame_values[:100])


@dataclass(frozen=True)
class PositionSpecificComponent:
    point_id: str
    lidar_points: np.ndarray
    points_per_frame: tuple[int, ...]
    voxel_keys: frozenset[tuple[int, int, int]]


def _valid_xyz(frame, min_range_m):
    xyz = np.column_stack((frame["x"], frame["y"], frame["z"])).astype(
        np.float64, copy=False
    )
    finite = np.isfinite(xyz).all(axis=1)
    distance = np.linalg.norm(xyz, axis=1)
    return xyz[finite & (distance >= min_range_m)]


def _presence_counts(frames, voxel_size_m, min_range_m):
    counts = {}
    xyz_frames = []
    for frame in frames:
        xyz = _valid_xyz(frame, min_range_m)
        xyz_frames.append(xyz)
        if not len(xyz):
            continue
        keys = np.unique(np.floor(xyz / voxel_size_m).astype(np.int64), axis=0)
        for key in map(tuple, keys):
            counts[key] = counts.get(key, 0) + 1
    return counts, xyz_frames


def _components_3d(keys):
    remaining = set(keys)
    components = []
    while remaining:
        start = min(remaining)
        remaining.remove(start)
        stack = [start]
        component = set()
        while stack:
            cell = stack.pop()
            component.add(cell)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        if dx == dy == dz == 0:
                            continue
                        neighbour = (cell[0] + dx, cell[1] + dy, cell[2] + dz)
                        if neighbour in remaining:
                            remaining.remove(neighbour)
                            stack.append(neighbour)
        components.append(component)
    return components


def _map_transform(payload):
    try:
        rotation = np.asarray(
            payload["rotation_training_from_ground_rows"], dtype=np.float64
        )
        translation = np.asarray(
            payload["translation_training_from_ground_m"], dtype=np.float64
        )
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("invalid training-map transform") from error
    if rotation.shape != (2, 2) or translation.shape != (2,):
        raise ValueError("invalid training-map transform")
    if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
        raise ValueError("invalid training-map transform")
    if not np.allclose(rotation @ rotation.T, np.eye(2), atol=1e-8, rtol=0.0):
        raise ValueError("invalid training-map transform")
    if not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-8, rtol=0.0):
        raise ValueError("invalid training-map transform")
    return rotation, translation


def extract_position_specific_components(
    named_frames,
    *,
    voxel_size_m=0.10,
    min_presence_frames=20,
    min_advantage_frames=20,
    min_range_m=0.05,
):
    """Return the largest component unique to each of three or more captures."""
    values = tuple((str(point_id).strip(), tuple(frames)[:100]) for point_id, frames in named_frames)
    ids = [point_id for point_id, _frames in values]
    if len(values) < 3:
        raise ValueError("at least three position captures are required")
    if any(not point_id for point_id in ids) or len(set(ids)) != len(ids):
        raise ValueError("position capture IDs must be unique and non-empty")
    if any(len(frames) < 100 for _point_id, frames in values):
        raise ValueError("each position capture requires at least 100 frames")
    prepared = [
        _presence_counts(frames, float(voxel_size_m), float(min_range_m))
        for _point_id, frames in values
    ]
    results = {}
    for index, (point_id, _frames) in enumerate(values):
        own_presence, xyz_frames = prepared[index]
        other_presence = [
            item[0] for other_index, item in enumerate(prepared) if other_index != index
        ]
        retained = {
            key
            for key, count in own_presence.items()
            if count >= int(min_presence_frames)
            and count - max((other.get(key, 0) for other in other_presence), default=0)
            >= int(min_advantage_frames)
        }
        if not retained:
            raise ValueError(f"no position-specific component for {point_id}")
        components = _components_3d(retained)
        ranked = sorted(
            components,
            key=lambda component: (
                sum(own_presence[key] for key in component),
                len(component),
                sorted(component),
            ),
            reverse=True,
        )
        selected = frozenset(ranked[0])
        per_frame = []
        selected_parts = []
        for xyz in xyz_frames:
            if not len(xyz):
                per_frame.append(0)
                continue
            keys = np.floor(xyz / float(voxel_size_m)).astype(np.int64)
            mask = np.fromiter(
                (tuple(key) in selected for key in keys), dtype=bool, count=len(keys)
            )
            per_frame.append(int(mask.sum()))
            if mask.any():
                selected_parts.append(xyz[mask])
        if not selected_parts:
            raise ValueError(f"selected component is empty for {point_id}")
        results[point_id] = PositionSpecificComponent(
            point_id=point_id,
            lidar_points=np.concatenate(selected_parts, axis=0),
            points_per_frame=tuple(per_frame),
            voxel_keys=selected,
        )
    return results


def _analyze_one(
    capture,
    component,
    ground_transform,
    map_rotation,
    map_translation,
    *,
    min_frames_with_robot,
    min_median_points,
    max_position_error_m,
):
    per_frame = component.points_per_frame
    lidar_points = component.lidar_points
    center_lidar = np.median(lidar_points, axis=0)
    center_ground = transform_xyz(center_lidar.reshape(1, 3), ground_transform)[0]
    center_training = map_rotation @ center_ground[:2] + map_translation
    expected = np.asarray(capture.expected_training_xy, dtype=np.float64)
    position_error = float(np.linalg.norm(center_training - expected))
    frames_with_robot = sum(value > 0 for value in per_frame)
    median_points = float(np.median(per_frame))
    failure_reasons = []
    if frames_with_robot < min_frames_with_robot:
        failure_reasons.append("DETECTION_RATE_LOW")
    if median_points < min_median_points:
        failure_reasons.append("POINT_COUNT_LOW")
    if position_error > max_position_error_m:
        failure_reasons.append("POSITION_ERROR_HIGH")
    return {
        "expected_training_xy_m": expected.astype(float).tolist(),
        "measured_training_xy_m": center_training.astype(float).tolist(),
        "center_lidar_xyz_m": center_lidar.astype(float).tolist(),
        "position_error_m": position_error,
        "frames_total": len(per_frame),
        "frames_with_robot": int(frames_with_robot),
        "detection_rate": float(frames_with_robot / len(per_frame)),
        "points_per_frame_min": int(min(per_frame)),
        "points_per_frame_p10": float(np.percentile(per_frame, 10)),
        "points_per_frame_median": median_points,
        "points_per_frame_p90": float(np.percentile(per_frame, 90)),
        "component_voxels": int(len(component.voxel_keys)),
        "failure_reasons": failure_reasons,
        "verdict": "PASS" if not failure_reasons else "FAIL",
    }


def analyze_robot_coverage(
    captures,
    ground_transform,
    map_transform,
    *,
    voxel_size_m=0.10,
    min_presence_frames=20,
    min_advantage_frames=20,
    min_frames_with_robot=95,
    min_median_points=50,
    max_position_error_m=0.20,
):
    """Analyze 100-frame stationary captures using cross-position voxel evidence."""
    values = tuple(captures)
    if len(values) < 3 or any(not isinstance(value, CoverageCapture) for value in values):
        raise ValueError("at least three CoverageCapture values are required")
    ids = [value.point_id for value in values]
    if len(set(ids)) != len(ids):
        raise ValueError("coverage point IDs must be unique")
    for name, number in (
        ("voxel_size_m", voxel_size_m),
        ("max_position_error_m", max_position_error_m),
    ):
        if not math.isfinite(float(number)) or float(number) <= 0:
            raise ValueError(f"{name} must be positive")
    for name, number in (
        ("min_presence_frames", min_presence_frames),
        ("min_advantage_frames", min_advantage_frames),
        ("min_frames_with_robot", min_frames_with_robot),
        ("min_median_points", min_median_points),
    ):
        if isinstance(number, bool) or int(number) != number or int(number) <= 0:
            raise ValueError(f"{name} must be a positive integer")
    map_rotation, map_translation = _map_transform(map_transform)
    components = extract_position_specific_components(
        ((value.point_id, value.frames) for value in values),
        voxel_size_m=float(voxel_size_m),
        min_presence_frames=int(min_presence_frames),
        min_advantage_frames=int(min_advantage_frames),
    )
    points = {}
    for capture in values:
        points[capture.point_id] = _analyze_one(
            capture,
            components[capture.point_id],
            ground_transform,
            map_rotation,
            map_translation,
            min_frames_with_robot=int(min_frames_with_robot),
            min_median_points=int(min_median_points),
            max_position_error_m=float(max_position_error_m),
        )
    passed = all(point["verdict"] == "PASS" for point in points.values())
    return {
        "schema": "mid360-coverage-analysis-v1",
        "result": "PASS" if passed else "FAIL",
        "point_count": len(values),
        "thresholds": {
            "voxel_size_m": float(voxel_size_m),
            "min_presence_frames": int(min_presence_frames),
            "min_advantage_frames": int(min_advantage_frames),
            "min_frames_with_robot": int(min_frames_with_robot),
            "min_median_points": int(min_median_points),
            "max_position_error_m": float(max_position_error_m),
        },
        "points": points,
    }
