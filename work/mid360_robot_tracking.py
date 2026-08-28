"""Pure NumPy single-robot candidates, tracking, and point compensation."""

from dataclasses import dataclass
import math

import numpy as np


def _finite_float(value, name):
    if isinstance(value, (bool, np.bool_)):
        raise ValueError(f"{name} must be a finite number")
    try:
        result = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite number") from error
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result


def _integer(value, name, minimum):
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, np.integer)):
        raise ValueError(f"{name} must be an integer")
    result = int(value)
    if result < minimum:
        raise ValueError(f"{name} must be at least {minimum}")
    return result


def _finite_xyz(xyz, name="xyz"):
    try:
        points = np.asarray(xyz, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be numeric") from error
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError(f"{name} must have shape (N, 3)")
    if not np.isfinite(points).all():
        raise ValueError(f"{name} must be finite")
    return points


@dataclass(frozen=True)
class RobotTrackingConfig:
    """Validated parameters shared by candidate, tracker, and point-window logic."""

    grid_size_m: float = 0.15
    z_min_m: float = 0.10
    z_max_m: float = 1.70
    min_points: int = 12
    max_points: int = 5000
    min_horizontal_extent_m: float = 0.05
    max_horizontal_extent_m: float = 1.20
    min_height_m: float = 0.20
    max_height_m: float = 1.80
    initial_gate_m: float = 0.80
    association_gate_m: float = 0.50
    confirm_hits: int = 2
    max_missed_frames: int = 5
    alpha: float = 0.60
    beta: float = 0.15
    extent_alpha: float = 0.40
    window_seconds: float = 0.50

    def __post_init__(self):
        float_names = (
            "grid_size_m",
            "z_min_m",
            "z_max_m",
            "min_horizontal_extent_m",
            "max_horizontal_extent_m",
            "min_height_m",
            "max_height_m",
            "initial_gate_m",
            "association_gate_m",
            "alpha",
            "beta",
            "extent_alpha",
            "window_seconds",
        )
        for name in float_names:
            object.__setattr__(self, name, _finite_float(getattr(self, name), name))
        for name, minimum in (
            ("min_points", 1),
            ("max_points", 1),
            ("confirm_hits", 1),
            ("max_missed_frames", 0),
        ):
            object.__setattr__(self, name, _integer(getattr(self, name), name, minimum))
        if self.grid_size_m <= 0 or self.initial_gate_m <= 0 or self.association_gate_m <= 0:
            raise ValueError("grid size and gates must be positive")
        if self.window_seconds <= 0:
            raise ValueError("window_seconds must be positive")
        if self.z_min_m >= self.z_max_m:
            raise ValueError("z_min_m must be less than z_max_m")
        if self.min_points > self.max_points:
            raise ValueError("min_points must not exceed max_points")
        if self.min_horizontal_extent_m < 0 or self.min_height_m < 0:
            raise ValueError("minimum extents must be non-negative")
        if self.min_horizontal_extent_m > self.max_horizontal_extent_m:
            raise ValueError("horizontal extent limits are inverted")
        if self.min_height_m > self.max_height_m:
            raise ValueError("height limits are inverted")
        if not (0 < self.alpha <= 1):
            raise ValueError("alpha must be in (0, 1]")
        if not (0 <= self.beta <= 1):
            raise ValueError("beta must be in [0, 1]")
        if not (0 < self.extent_alpha <= 1):
            raise ValueError("extent_alpha must be in (0, 1]")


@dataclass(frozen=True)
class RobotCandidate:
    """One geometry-filtered world-coordinate foreground component."""

    points_xyz: np.ndarray
    center_xyz: np.ndarray
    min_xyz: np.ndarray
    max_xyz: np.ndarray
    extent_xyz: np.ndarray
    point_count: int
    score: float = math.inf


def _xy_components(points_xyz, grid_size_m):
    xy_cells_float = np.floor(points_xyz[:, :2] / grid_size_m)
    int64 = np.iinfo(np.int64)
    if np.any(xy_cells_float < int64.min) or np.any(xy_cells_float > int64.max):
        raise ValueError("XY grid cell is outside int64 range")
    xy_cells = xy_cells_float.astype(np.int64)
    cell_indices = {}
    for index, raw_cell in enumerate(xy_cells):
        cell = (int(raw_cell[0]), int(raw_cell[1]))
        cell_indices.setdefault(cell, []).append(index)

    remaining = set(cell_indices)
    components = []
    neighbours = tuple(
        (dx, dy)
        for dx in (-1, 0, 1)
        for dy in (-1, 0, 1)
        if dx or dy
    )
    while remaining:
        start = min(remaining)
        remaining.remove(start)
        stack = [start]
        cells = []
        while stack:
            cell = stack.pop()
            cells.append(cell)
            adjacent = sorted(
                (cell[0] + dx, cell[1] + dy)
                for dx, dy in neighbours
                if (cell[0] + dx, cell[1] + dy) in remaining
            )
            for neighbour in reversed(adjacent):
                remaining.remove(neighbour)
                stack.append(neighbour)
        indices = []
        for cell in sorted(cells):
            indices.extend(cell_indices[cell])
        components.append(indices)
    return components


def generate_robot_candidates(foreground_xyz, config):
    """Return deterministic geometry-filtered candidates from world-frame foreground."""
    if not isinstance(config, RobotTrackingConfig):
        raise ValueError("config must be RobotTrackingConfig")
    points = _finite_xyz(foreground_xyz, "foreground_xyz")
    cropped = points[(points[:, 2] >= config.z_min_m) & (points[:, 2] <= config.z_max_m)]
    if not len(cropped):
        return []

    candidates = []
    for indices in _xy_components(cropped, config.grid_size_m):
        component = cropped[indices]
        point_count = len(component)
        if point_count < config.min_points or point_count > config.max_points:
            continue
        minimum = np.percentile(component, 5.0, axis=0)
        maximum = np.percentile(component, 95.0, axis=0)
        extent = maximum - minimum
        horizontal_extent = float(max(extent[0], extent[1]))
        if not (
            config.min_horizontal_extent_m
            <= horizontal_extent
            <= config.max_horizontal_extent_m
        ):
            continue
        if not config.min_height_m <= extent[2] <= config.max_height_m:
            continue
        candidates.append(
            RobotCandidate(
                points_xyz=component.copy(),
                center_xyz=np.median(component, axis=0).astype(np.float64),
                min_xyz=minimum.astype(np.float64),
                max_xyz=maximum.astype(np.float64),
                extent_xyz=extent.astype(np.float64),
                point_count=point_count,
            )
        )
    candidates.sort(
        key=lambda candidate: (
            -candidate.point_count,
            float(candidate.center_xyz[0]),
            float(candidate.center_xyz[1]),
        )
    )
    return candidates
