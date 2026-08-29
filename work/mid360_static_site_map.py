"""Deterministic fixed-background site-map projection for the web dashboard."""

from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path

import numpy as np

try:
    from mid360_background import load_background_npz
    from mid360_rerun_pipeline import (
        background_centers_world,
        load_ground_transform,
    )
except ModuleNotFoundError:
    from work.mid360_background import load_background_npz
    from work.mid360_rerun_pipeline import (
        background_centers_world,
        load_ground_transform,
    )


CLASS_NAMES = ("LOW", "MEDIUM", "HIGH")


@dataclass(frozen=True)
class StaticSiteMapConfig:
    resolution_m: float = 0.10
    z_min_m: float = 0.15
    low_max_m: float = 0.50
    medium_max_m: float = 1.20
    z_max_m: float = 2.20

    def __post_init__(self):
        for name in (
            "resolution_m",
            "z_min_m",
            "low_max_m",
            "medium_max_m",
            "z_max_m",
        ):
            raw = getattr(self, name)
            if isinstance(raw, (bool, np.bool_)):
                raise ValueError(f"{name} must be a finite number")
            try:
                value = float(raw)
            except (TypeError, ValueError) as error:
                raise ValueError(f"{name} must be a finite number") from error
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite")
            object.__setattr__(self, name, value)
        if self.resolution_m <= 0:
            raise ValueError("resolution_m must be positive")
        if not (
            self.z_min_m
            < self.low_max_m
            < self.medium_max_m
            < self.z_max_m
        ):
            raise ValueError("height thresholds must strictly increase")


def _validated_transform(rotation, translation):
    try:
        rotation = np.asarray(rotation, dtype=np.float64)
        translation = np.asarray(translation, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError("rotation and translation must be numeric") from error
    if (
        rotation.shape != (2, 2)
        or translation.shape != (2,)
        or not np.isfinite(rotation).all()
        or not np.isfinite(translation).all()
    ):
        raise ValueError("rotation and translation must be finite 2D values")
    if (
        not np.allclose(rotation.T @ rotation, np.eye(2), atol=1e-6)
        or not math.isclose(float(np.linalg.det(rotation)), 1.0, abs_tol=1e-6)
    ):
        raise ValueError("rotation must be a proper orthonormal 2D rotation")
    return rotation, translation


def classify_and_quantize(points_ground, rotation, translation, config=None):
    """Filter by height and return sorted 10 cm cells with the highest class."""
    config = StaticSiteMapConfig() if config is None else config
    if not isinstance(config, StaticSiteMapConfig):
        raise ValueError("config must be StaticSiteMapConfig")
    rotation, translation = _validated_transform(rotation, translation)
    try:
        points = np.asarray(points_ground, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError("points_ground must be numeric") from error
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("points_ground must be a finite (N, 3) array")
    mask = (points[:, 2] >= config.z_min_m) & (points[:, 2] < config.z_max_m)
    selected = points[mask]
    if not len(selected):
        return []
    training_xy = selected[:, :2] @ rotation.T + translation
    cell_float = np.floor(training_xy / config.resolution_m)
    int64 = np.iinfo(np.int64)
    if np.any(cell_float < int64.min) or np.any(cell_float > int64.max):
        raise ValueError("site-map cell is outside int64 range")
    indices = cell_float.astype(np.int64)
    classes = np.where(
        selected[:, 2] < config.low_max_m,
        0,
        np.where(selected[:, 2] < config.medium_max_m, 1, 2),
    )
    occupied = {}
    for index, priority in zip(indices, classes):
        key = (int(index[0]), int(index[1]))
        occupied[key] = max(occupied.get(key, -1), int(priority))
    cells = []
    for (x_index, y_index), priority in sorted(occupied.items()):
        x = round((x_index + 0.5) * config.resolution_m, 12)
        y = round((y_index + 0.5) * config.resolution_m, 12)
        cells.append({"xy": [x, y], "class": CLASS_NAMES[priority]})
    return cells


def _version(source_bytes, config):
    digest = hashlib.sha256()
    for value in source_bytes:
        if not isinstance(value, (bytes, bytearray, memoryview)):
            raise ValueError("source_bytes must contain bytes-like values")
        digest.update(hashlib.sha256(bytes(value)).digest())
    digest.update(
        json.dumps(
            asdict(config), sort_keys=True, separators=(",", ":")
        ).encode("utf-8")
    )
    return digest.hexdigest().upper()


def build_static_site_map(
    points_ground,
    rotation,
    translation,
    *,
    source_bytes,
    config=None,
):
    """Build the immutable web site-map contract from ground-frame points."""
    config = StaticSiteMapConfig() if config is None else config
    if not isinstance(config, StaticSiteMapConfig):
        raise ValueError("config must be StaticSiteMapConfig")
    rotation, translation = _validated_transform(rotation, translation)
    cells = classify_and_quantize(points_ground, rotation, translation, config)
    if not cells:
        raise ValueError("no occupied cells remain after site-map filtering")
    xy = np.asarray([cell["xy"] for cell in cells], dtype=np.float64)
    counts = {name: 0 for name in CLASS_NAMES}
    for cell in cells:
        counts[cell["class"]] += 1
    return {
        "schema": "mid360-static-site-map-v1",
        "version": _version(source_bytes, config),
        "frame": "training_map",
        "resolution_m": config.resolution_m,
        "z_range_m": [config.z_min_m, config.z_max_m],
        "height_thresholds_m": {
            "low_max": config.low_max_m,
            "medium_max": config.medium_max_m,
        },
        "cells": cells,
        "class_counts": counts,
        "bounds": {
            "min_xy": xy.min(axis=0).astype(float).tolist(),
            "max_xy": xy.max(axis=0).astype(float).tolist(),
        },
        "sensor": {
            "display_name": "雷达",
            "training_xy": translation.astype(float).tolist(),
        },
    }


def build_static_site_map_from_paths(
    background_path,
    ground_transform_path,
    map_transform_path,
    *,
    config=None,
):
    """Load validated mount artifacts and build one fixed site-map snapshot."""
    background_path = Path(background_path)
    ground_transform_path = Path(ground_transform_path)
    map_transform_path = Path(map_transform_path)
    background = load_background_npz(background_path)
    ground_transform = load_ground_transform(ground_transform_path)
    points_ground = background_centers_world(background, ground_transform)
    try:
        map_data = json.loads(map_transform_path.read_text(encoding="utf-8"))
        rotation = np.asarray(
            map_data["rotation_training_from_ground_rows"], dtype=np.float64
        )
        translation = np.asarray(
            map_data["translation_training_from_ground_m"], dtype=np.float64
        )
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        raise ValueError("invalid ground-to-training map transform") from error
    return build_static_site_map(
        points_ground,
        rotation,
        translation,
        source_bytes=[
            background_path.read_bytes(),
            ground_transform_path.read_bytes(),
            map_transform_path.read_bytes(),
        ],
        config=config,
    )
