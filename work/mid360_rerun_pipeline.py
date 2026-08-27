"""Pure data preparation for the read-only Mid-360 Rerun viewer."""

import json
from pathlib import Path
import sys

import numpy as np


MODULE_DIRECTORY = Path(__file__).resolve().parent
if str(MODULE_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(MODULE_DIRECTORY))

from mid360_foreground import foreground_mask
from ros1_background_capture import load_raw_sequence_npz


def _finite_xyz(xyz, name="xyz"):
    """Return finite float XYZ data or raise a clear input error."""
    try:
        array = np.asarray(xyz, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be numeric") from error
    if array.ndim != 2 or array.shape[1] != 3:
        raise ValueError(f"{name} must have shape (N, 3)")
    if not np.isfinite(array).all():
        raise ValueError(f"{name} must be finite")
    return array


def _normalized_transform(transform):
    """Return the validated rotation and lidar-space world origin."""
    if not isinstance(transform, dict):
        raise ValueError("transform must be a mapping")
    try:
        rotation = np.asarray(transform["R"], dtype=np.float64)
        origin = np.asarray(transform["origin"], dtype=np.float64)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("transform must contain numeric R and origin") from error
    if rotation.shape != (3, 3) or origin.shape != (3,):
        raise ValueError("transform R must be (3, 3) and origin must be (3,)")
    if not np.isfinite(rotation).all() or not np.isfinite(origin).all():
        raise ValueError("transform must be finite")
    if not np.allclose(rotation @ rotation.T, np.eye(3), rtol=0.0, atol=1e-8):
        raise ValueError("transform R must be orthogonal within 1e-8")
    if not np.isclose(np.linalg.det(rotation), 1.0, rtol=0.0, atol=1e-8):
        raise ValueError("transform R determinant must be +1 within 1e-8")
    return rotation, origin


def load_ground_transform(path):
    """Load and validate the recorded lidar-to-ground calibration JSON."""
    try:
        contents = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, TypeError, json.JSONDecodeError) as error:
        raise ValueError("invalid ground transform JSON") from error
    if not isinstance(contents, dict):
        raise ValueError("ground transform JSON must be an object")
    try:
        transform = {
            "R": contents["rotation_world_from_lidar_rows"],
            "origin": contents["ground_origin_in_lidar"],
            "source_frame": contents.get("source_frame", "lidar"),
            "target_frame": contents.get("target_frame", "world"),
        }
        rotation, origin = _normalized_transform(transform)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("invalid ground transform") from error
    transform["R"] = rotation
    transform["origin"] = origin
    return transform


def transform_xyz(xyz, transform):
    """Convert finite lidar XYZ rows to the calibrated world frame."""
    points = _finite_xyz(xyz)
    rotation, origin = _normalized_transform(transform)
    return (points - origin) @ rotation.T


def transform_structured_points(points, transform, min_range=0.05):
    """Filter in lidar coordinates and return a dtype-preserving world-frame copy."""
    if not isinstance(points, np.ndarray) or points.dtype.names is None:
        raise ValueError("points must be a structured array")
    if not {"x", "y", "z"}.issubset(points.dtype.names):
        raise ValueError("points must include x, y, z fields")
    try:
        min_range = float(min_range)
    except (TypeError, ValueError) as error:
        raise ValueError("min_range must be finite and non-negative") from error
    if not np.isfinite(min_range) or min_range < 0:
        raise ValueError("min_range must be finite and non-negative")
    lidar_xyz = np.column_stack((points["x"], points["y"], points["z"])).astype(np.float64)
    valid = np.isfinite(lidar_xyz).all(axis=1)
    valid &= np.linalg.norm(lidar_xyz, axis=1) >= min_range
    kept = points[valid].copy()
    if len(kept):
        world_xyz = transform_xyz(lidar_xyz[valid], transform)
        kept["x"] = world_xyz[:, 0]
        kept["y"] = world_xyz[:, 1]
        kept["z"] = world_xyz[:, 2]
    return kept


class SlidingPointWindow:
    """A time-based, copy-owning window of finite world-coordinate clouds."""

    def __init__(self, window_seconds):
        try:
            duration = float(window_seconds)
        except (TypeError, ValueError) as error:
            raise ValueError("window_seconds must be finite and positive") from error
        if not np.isfinite(duration) or duration <= 0:
            raise ValueError("window_seconds must be finite and positive")
        self.window_seconds = duration
        self._frames = []
        self._last_time = None

    def add(self, receive_time, xyz):
        try:
            receive_time = float(receive_time)
        except (TypeError, ValueError) as error:
            raise ValueError("receive_time must be finite") from error
        if not np.isfinite(receive_time):
            raise ValueError("receive_time must be finite")
        if self._last_time is not None and receive_time < self._last_time:
            raise ValueError("receive_time must be monotonic")
        copied_xyz = _finite_xyz(xyz).copy()
        self._last_time = receive_time
        self._frames.append((receive_time, copied_xyz))
        self._frames = [
            frame for frame in self._frames
            if receive_time - frame[0] <= self.window_seconds
        ]
        return self.current()

    def current(self):
        if not self._frames:
            return np.empty((0, 3), dtype=np.float64)
        return np.concatenate([frame[1] for frame in self._frames], axis=0)


def background_centers_world(model, transform):
    """Convert static background voxel centers from lidar to world coordinates."""
    try:
        keys = np.asarray(model["voxel_keys"])
        voxel_size = float(model["voxel_size"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("background model is malformed") from error
    if keys.ndim != 2 or keys.shape[1] != 3 or not np.issubdtype(keys.dtype, np.integer):
        raise ValueError("background voxel_keys must be an (N, 3) integer array")
    if not np.isfinite(voxel_size) or voxel_size <= 0:
        raise ValueError("background voxel_size must be finite and positive")
    lidar_centers = (keys.astype(np.float64) + 0.5) * voxel_size
    return transform_xyz(lidar_centers, transform)


def _xyz_from_structured(points):
    return np.column_stack((points["x"], points["y"], points["z"])).astype(np.float64)


def prepare_frame_layers(points, background_model, transform, dense_window, receive_time, margin_voxels=1):
    """Prepare raw, dense-window and lidar-space foreground layers in world meters."""
    if not isinstance(dense_window, SlidingPointWindow):
        raise ValueError("dense_window must be a SlidingPointWindow")
    raw_structured = transform_structured_points(points, transform)
    raw_world = _xyz_from_structured(raw_structured)
    foreground_lidar = points[foreground_mask(points, background_model, margin_voxels)].copy()
    foreground_world = _xyz_from_structured(transform_structured_points(foreground_lidar, transform))
    dense_world = dense_window.add(receive_time, raw_world)
    return raw_world, dense_world, foreground_world


def iter_offline_sequence(path, nominal_hz=10.0):
    """Yield saved frames with deterministic nominal receive times and intact metadata."""
    try:
        nominal_hz = float(nominal_hz)
    except (TypeError, ValueError) as error:
        raise ValueError("nominal_hz must be finite and positive") from error
    if not np.isfinite(nominal_hz) or nominal_hz <= 0:
        raise ValueError("nominal_hz must be finite and positive")
    sequence = load_raw_sequence_npz(path)
    for frame_index, (points, metadata) in enumerate(zip(sequence["frames"], sequence["metadata"])):
        yield frame_index, frame_index / nominal_hz, points, metadata
