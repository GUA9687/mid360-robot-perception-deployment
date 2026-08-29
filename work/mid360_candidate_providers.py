"""Interchangeable robot-candidate providers with explicit dependency status."""

from dataclasses import dataclass
import importlib

import numpy as np

try:
    from mid360_robot_tracking import (
        RobotCandidate,
        RobotTrackingConfig,
        generate_robot_candidates,
    )
except ModuleNotFoundError:
    from work.mid360_robot_tracking import (
        RobotCandidate,
        RobotTrackingConfig,
        generate_robot_candidates,
    )


@dataclass(frozen=True)
class CandidateProviderStatus:
    code: str
    provider: str


class GridComponentCandidateProvider:
    """Expose the existing deterministic grid clustering behind a stable boundary."""

    def __init__(self, config):
        if not isinstance(config, RobotTrackingConfig):
            raise ValueError("config must be RobotTrackingConfig")
        self.config = config
        self.status = CandidateProviderStatus("READY", "grid")

    def generate(self, foreground_xyz):
        return tuple(generate_robot_candidates(foreground_xyz, self.config))


def _default_open3d_loader():
    try:
        return importlib.import_module("open3d")
    except ModuleNotFoundError:
        return None


def _candidate_from_component(component, config):
    point_count = len(component)
    if point_count < config.min_points or point_count > config.max_points:
        return None
    minimum = np.percentile(component, 5.0, axis=0)
    maximum = np.percentile(component, 95.0, axis=0)
    extent = maximum - minimum
    horizontal_extent = float(max(extent[0], extent[1]))
    if not (
        config.min_horizontal_extent_m
        <= horizontal_extent
        <= config.max_horizontal_extent_m
    ):
        return None
    if not config.min_height_m <= extent[2] <= config.max_height_m:
        return None
    return RobotCandidate(
        points_xyz=component.copy(),
        center_xyz=np.median(component, axis=0).astype(np.float64),
        min_xyz=minimum.astype(np.float64),
        max_xyz=maximum.astype(np.float64),
        extent_xyz=extent.astype(np.float64),
        point_count=point_count,
    )


class Open3DDBSCANCandidateProvider:
    """Optional Open3D DBSCAN provider; never falls back to another algorithm."""

    def __init__(self, config, eps_m=None, min_points=None, module_loader=None):
        if not isinstance(config, RobotTrackingConfig):
            raise ValueError("config must be RobotTrackingConfig")
        self.config = config
        self.eps_m = float(config.grid_size_m if eps_m is None else eps_m)
        self.min_points = int(config.min_points if min_points is None else min_points)
        if not np.isfinite(self.eps_m) or self.eps_m <= 0:
            raise ValueError("eps_m must be finite and positive")
        if self.min_points <= 0:
            raise ValueError("min_points must be positive")
        self._open3d = (module_loader or _default_open3d_loader)()
        code = "READY" if self._open3d is not None else "DEPENDENCY_UNAVAILABLE"
        self.status = CandidateProviderStatus(code, "open3d-dbscan")

    def generate(self, foreground_xyz):
        if self._open3d is None:
            raise RuntimeError(
                "Open3D is unavailable; use the isolated Open3D A/B environment"
            )
        try:
            points = np.asarray(foreground_xyz, dtype=np.float64)
        except (TypeError, ValueError) as error:
            raise ValueError("foreground_xyz must be numeric") from error
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError("foreground_xyz must be a finite (N, 3) array")
        cropped = points[
            (points[:, 2] >= self.config.z_min_m)
            & (points[:, 2] <= self.config.z_max_m)
        ]
        if not len(cropped):
            return ()
        cloud = self._open3d.geometry.PointCloud()
        cloud.points = self._open3d.utility.Vector3dVector(cropped)
        labels = np.asarray(
            cloud.cluster_dbscan(
                eps=self.eps_m,
                min_points=self.min_points,
                print_progress=False,
            ),
            dtype=np.int64,
        )
        candidates = []
        for label in sorted(set(labels.tolist()) - {-1}):
            candidate = _candidate_from_component(cropped[labels == label], self.config)
            if candidate is not None:
                candidates.append(candidate)
        candidates.sort(
            key=lambda candidate: (
                -candidate.point_count,
                float(candidate.center_xyz[0]),
                float(candidate.center_xyz[1]),
            )
        )
        return tuple(candidates)
