"""Pure NumPy single-robot candidates, tracking, and point compensation."""

from dataclasses import dataclass
from collections import deque
from enum import IntEnum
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


def _contains_boolean(value):
    if isinstance(value, (bool, np.bool_)):
        return True
    if isinstance(value, np.ndarray):
        if value.dtype.kind == "b":
            return True
        if value.dtype.kind != "O":
            return False
        return any(isinstance(item, (bool, np.bool_)) for item in value.flat)
    if isinstance(value, (list, tuple)):
        try:
            object_array = np.asarray(value, dtype=object)
        except (TypeError, ValueError):
            return False
        return any(
            isinstance(item, (bool, np.bool_)) for item in object_array.flat
        )
    return False


def _finite_xyz(xyz, name="xyz"):
    if _contains_boolean(xyz):
        raise ValueError(f"{name} must not contain boolean coordinates")
    try:
        raw = np.asarray(xyz)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be numeric") from error
    try:
        points = np.asarray(raw, dtype=np.float64)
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


class TrackState(IntEnum):
    """Stable numeric states logged by the Viewer diagnostics."""

    UNINITIALIZED = 0
    TRACKING = 1
    COASTING = 2
    LOST = 3
    IDENTITY_UNCERTAIN = 4


@dataclass(frozen=True)
class RobotTrackResult:
    """Copy-owned, per-frame single-target tracking result."""

    state: TrackState
    position_xyz: np.ndarray | None
    velocity_xy: np.ndarray
    extent_xyz: np.ndarray | None
    current_points_xyz: np.ndarray
    candidate_count: int
    association_distance_m: float | None
    hit_count: int
    missed_frames: int
    identity_conflict_reason: str = ""


def _validated_candidate(candidate):
    if not isinstance(candidate, RobotCandidate):
        raise ValueError("candidates must contain RobotCandidate values")
    points = _finite_xyz(candidate.points_xyz, "candidate points")
    if _contains_boolean(candidate.center_xyz) or _contains_boolean(candidate.extent_xyz):
        raise ValueError("candidate center and extent must not contain booleans")
    center = np.asarray(candidate.center_xyz, dtype=np.float64)
    extent = np.asarray(candidate.extent_xyz, dtype=np.float64)
    if center.shape != (3,) or extent.shape != (3,):
        raise ValueError("candidate center and extent must have shape (3,)")
    if not np.isfinite(center).all() or not np.isfinite(extent).all():
        raise ValueError("candidate center and extent must be finite")
    if isinstance(candidate.point_count, (bool, np.bool_)):
        raise ValueError("candidate point count is invalid")
    if np.any(extent < 0) or int(candidate.point_count) != len(points):
        raise ValueError("candidate extent or point count is invalid")
    return candidate


class RobotTracker:
    """Explicit-hint, single-target α-β tracker with bounded coasting."""

    def __init__(self, initial_xy, config):
        if not isinstance(config, RobotTrackingConfig):
            raise ValueError("config must be RobotTrackingConfig")
        try:
            if _contains_boolean(initial_xy):
                raise ValueError("initial_xy must not contain booleans")
            raw_hint = np.asarray(initial_xy)
            hint = np.asarray(raw_hint, dtype=np.float64)
        except (TypeError, ValueError) as error:
            raise ValueError("initial_xy must be numeric") from error
        if hint.shape != (2,) or not np.isfinite(hint).all():
            raise ValueError("initial_xy must be finite with shape (2,)")
        self.config = config
        self.initial_xy = hint.copy()
        self.state = TrackState.UNINITIALIZED
        self.position_xyz = None
        self.velocity_xy = np.zeros(2, dtype=np.float64)
        self.extent_xyz = None
        self.hit_count = 0
        self.missed_frames = 0
        self._reference_point_count = None
        self._last_time = None
        self._pending_candidate = None
        self._pending_time = None
        self._pending_hits = 0

    def _result(self, *, candidate_count, points=None, association_distance=None):
        return RobotTrackResult(
            state=self.state,
            position_xyz=None if self.position_xyz is None else self.position_xyz.copy(),
            velocity_xy=self.velocity_xy.copy(),
            extent_xyz=None if self.extent_xyz is None else self.extent_xyz.copy(),
            current_points_xyz=(
                np.empty((0, 3), dtype=np.float64)
                if points is None
                else np.asarray(points, dtype=np.float64).copy()
            ),
            candidate_count=int(candidate_count),
            association_distance_m=(
                None if association_distance is None else float(association_distance)
            ),
            hit_count=int(self.hit_count),
            missed_frames=int(self.missed_frames),
        )

    def _select_near(self, candidates, target_xy, gate, reference_extent=None, reference_count=None):
        best = None
        best_score = math.inf
        best_distance = None
        for candidate in candidates:
            distance = float(np.linalg.norm(candidate.center_xyz[:2] - target_xy))
            if distance > gate:
                continue
            score = distance / gate
            if reference_extent is not None:
                scale = np.maximum(reference_extent, 0.1)
                score += 0.20 * float(
                    np.linalg.norm((candidate.extent_xyz - reference_extent) / scale)
                )
            if reference_count is not None:
                score += 0.05 * abs(
                    math.log((candidate.point_count + 1) / (reference_count + 1))
                )
            key = (score, -candidate.point_count, candidate.center_xyz[0], candidate.center_xyz[1])
            if best is None or key < best_score:
                best = candidate
                best_score = key
                best_distance = distance
        return best, best_distance

    def _reset_pending(self):
        self._pending_candidate = None
        self._pending_time = None
        self._pending_hits = 0

    def _initialize_from(self, candidate, receive_time):
        previous = self._pending_candidate
        previous_time = self._pending_time
        self.position_xyz = candidate.center_xyz.astype(np.float64).copy()
        if previous is not None and previous_time is not None and receive_time > previous_time:
            self.velocity_xy = (
                candidate.center_xyz[:2] - previous.center_xyz[:2]
            ) / (receive_time - previous_time)
        else:
            self.velocity_xy = np.zeros(2, dtype=np.float64)
        self.extent_xyz = candidate.extent_xyz.astype(np.float64).copy()
        self._reference_point_count = float(candidate.point_count)
        self.state = TrackState.TRACKING
        self.hit_count = max(self.config.confirm_hits, self._pending_hits)
        self.missed_frames = 0
        self._reset_pending()

    def _attempt_initialization(self, receive_time, candidates, result_state):
        candidate, distance = self._select_near(
            candidates, self.initial_xy, self.config.initial_gate_m
        )
        if candidate is None:
            self._reset_pending()
            self.state = result_state
            return self._result(candidate_count=len(candidates))
        if self._pending_candidate is not None:
            pending_distance = float(
                np.linalg.norm(
                    candidate.center_xyz[:2] - self._pending_candidate.center_xyz[:2]
                )
            )
            if pending_distance <= self.config.association_gate_m:
                self._pending_hits += 1
            else:
                self._pending_hits = 1
        else:
            self._pending_hits = 1
        previous_candidate = self._pending_candidate
        previous_time = self._pending_time
        self._pending_candidate = candidate
        self._pending_time = receive_time
        if self._pending_hits >= self.config.confirm_hits:
            if previous_candidate is not None:
                self._pending_candidate = previous_candidate
                self._pending_time = previous_time
            self._initialize_from(candidate, receive_time)
            return self._result(
                candidate_count=len(candidates),
                points=candidate.points_xyz,
                association_distance=distance,
            )
        self.state = result_state
        return self._result(candidate_count=len(candidates))

    def step(self, receive_time, candidates):
        """Advance one strictly-monotonic frame and return a copy-owned result."""
        receive_time = _finite_float(receive_time, "receive_time")
        if self._last_time is not None and receive_time <= self._last_time:
            raise ValueError("receive_time must be strictly increasing")
        try:
            candidate_list = list(candidates)
        except TypeError as error:
            raise ValueError("candidates must be iterable") from error
        for candidate in candidate_list:
            _validated_candidate(candidate)

        previous_time = self._last_time
        self._last_time = receive_time
        if self.state in (TrackState.UNINITIALIZED, TrackState.LOST):
            return self._attempt_initialization(receive_time, candidate_list, self.state)

        dt = receive_time - previous_time
        prediction_xy = self.position_xyz[:2] + self.velocity_xy * dt
        candidate, distance = self._select_near(
            candidate_list,
            prediction_xy,
            self.config.association_gate_m,
            self.extent_xyz,
            self._reference_point_count,
        )
        if candidate is None:
            self.missed_frames += 1
            self.hit_count = 0
            self.position_xyz[:2] = prediction_xy
            if self.missed_frames <= self.config.max_missed_frames:
                self.state = TrackState.COASTING
                return self._result(candidate_count=len(candidate_list))
            self.state = TrackState.LOST
            self.position_xyz = None
            self.extent_xyz = None
            self.velocity_xy = np.zeros(2, dtype=np.float64)
            self._reference_point_count = None
            self._reset_pending()
            return self._result(candidate_count=len(candidate_list))

        residual = candidate.center_xyz[:2] - prediction_xy
        self.position_xyz[:2] = prediction_xy + self.config.alpha * residual
        self.velocity_xy = self.velocity_xy + self.config.beta * residual / dt
        self.position_xyz[2] = (
            self.position_xyz[2]
            + self.config.alpha * (candidate.center_xyz[2] - self.position_xyz[2])
        )
        self.extent_xyz = (
            (1.0 - self.config.extent_alpha) * self.extent_xyz
            + self.config.extent_alpha * candidate.extent_xyz
        )
        self._reference_point_count = (
            (1.0 - self.config.extent_alpha) * self._reference_point_count
            + self.config.extent_alpha * candidate.point_count
        )
        self.state = TrackState.TRACKING
        self.hit_count += 1
        self.missed_frames = 0
        return self._result(
            candidate_count=len(candidate_list),
            points=candidate.points_xyz,
            association_distance=distance,
        )


class RobotPointWindow:
    """Copy-owning, time-bounded robot measurements for translation compensation."""

    def __init__(self, window_seconds):
        self.window_seconds = _finite_float(window_seconds, "window_seconds")
        if self.window_seconds <= 0:
            raise ValueError("window_seconds must be positive")
        self._frames = []
        self._last_time = None

    @staticmethod
    def _center(center_xyz):
        try:
            if _contains_boolean(center_xyz):
                raise ValueError("center_xyz must not contain booleans")
            raw_center = np.asarray(center_xyz)
            center = np.asarray(raw_center, dtype=np.float64)
        except (TypeError, ValueError) as error:
            raise ValueError("center_xyz must be numeric") from error
        if center.shape != (3,) or not np.isfinite(center).all():
            raise ValueError("center_xyz must be finite with shape (3,)")
        return center

    def add(self, receive_time, points_xyz, center_xyz):
        receive_time = _finite_float(receive_time, "receive_time")
        if self._last_time is not None and receive_time <= self._last_time:
            raise ValueError("receive_time must be strictly increasing")
        points = _finite_xyz(points_xyz, "points_xyz")
        center = self._center(center_xyz)
        self._last_time = receive_time
        self._frames.append((receive_time, points.copy(), center.copy()))
        self._frames = [
            frame
            for frame in self._frames
            if receive_time - frame[0] <= self.window_seconds
        ]

    def compensated(self, current_center_xyz):
        current_center = self._center(current_center_xyz)
        if not self._frames:
            return np.empty((0, 3), dtype=np.float64)
        return np.concatenate(
            [
                points + (current_center - historical_center)
                for _, points, historical_center in self._frames
            ],
            axis=0,
        )


@dataclass(frozen=True)
class RobotFrameOutput:
    """Tracking result, candidate set, and robot-only compensated cloud."""

    track: RobotTrackResult
    candidates: tuple[RobotCandidate, ...]
    compensated_points_xyz: np.ndarray


def process_robot_frame(
    foreground_xyz, receive_time, tracker, point_window, config, prior=None,anchor=None
):
    """Generate candidates, advance tracking, and compensate valid robot points."""
    if not callable(getattr(tracker, "step", None)):
        raise ValueError("tracker must provide a callable step method")
    if not isinstance(point_window, RobotPointWindow):
        raise ValueError("point_window must be RobotPointWindow")
    if not isinstance(config, RobotTrackingConfig):
        raise ValueError("config must be RobotTrackingConfig")
    candidates = tuple(generate_robot_candidates(foreground_xyz, config))
    if anchor is not None:track=tracker.step(receive_time,candidates,prior=prior,anchor=anchor)
    elif prior is not None:track=tracker.step(receive_time,candidates,prior)
    else:track=tracker.step(receive_time,candidates)
    if not isinstance(track, RobotTrackResult):
        raise ValueError("tracker step must return RobotTrackResult")
    if (
        track.state is TrackState.TRACKING
        and track.position_xyz is not None
        and len(track.current_points_xyz)
    ):
        point_window.add(receive_time, track.current_points_xyz, track.position_xyz)
        compensated = point_window.compensated(track.position_xyz)
    else:
        compensated = np.empty((0, 3), dtype=np.float64)
    return RobotFrameOutput(
        track=track,
        candidates=candidates,
        compensated_points_xyz=compensated.copy(),
    )


class RobotTrackingMetrics:
    """Bounded scalar tracking metrics; never retains point clouds."""

    def __init__(self, max_samples=10000):
        max_samples = _integer(max_samples, "max_samples", 1)
        self.max_samples = max_samples
        self.total_frames = 0
        self.state_counts = {state: 0 for state in TrackState}
        self._centers = deque(maxlen=max_samples)
        self._speeds = deque(maxlen=max_samples)
        self._compensated_center_errors = deque(maxlen=max_samples)
        self._max_planar_jump = 0.0
        self._last_center = None
        self._compensated_points_final = 0

    def update(self, output):
        if not isinstance(output, RobotFrameOutput):
            raise ValueError("output must be RobotFrameOutput")
        track = output.track
        if not isinstance(track, RobotTrackResult):
            raise ValueError("output.track must be RobotTrackResult")
        self.total_frames += 1
        self.state_counts[track.state] += 1
        self._compensated_points_final = int(len(output.compensated_points_xyz))
        if track.state is TrackState.TRACKING and track.position_xyz is not None:
            center = np.asarray(track.position_xyz, dtype=np.float64).copy()
            speed = float(np.linalg.norm(track.velocity_xy))
            self._centers.append(center)
            self._speeds.append(speed)
            if len(output.compensated_points_xyz):
                compensated = _finite_xyz(
                    output.compensated_points_xyz, "compensated_points_xyz"
                )
                compensated_center = np.median(compensated, axis=0)
                self._compensated_center_errors.append(
                    float(np.linalg.norm(compensated_center - center))
                )
            if self._last_center is not None:
                jump = float(np.linalg.norm(center[:2] - self._last_center[:2]))
                self._max_planar_jump = max(self._max_planar_jump, jump)
            self._last_center = center

    def summary(self):
        tracking_frames = self.state_counts[TrackState.TRACKING]
        if self._centers:
            centers = np.asarray(self._centers, dtype=np.float64)
            spread = np.percentile(centers, 95.0, axis=0) - np.percentile(
                centers, 5.0, axis=0
            )
            spread_value = spread.tolist()
            planar_span = float(np.linalg.norm(spread[:2]))
            speed_median = float(np.median(self._speeds))
            filtered_center_median = np.median(centers, axis=0).tolist()
        else:
            spread_value = None
            planar_span = None
            speed_median = None
            filtered_center_median = None
        if self._compensated_center_errors:
            compensated_errors = np.asarray(
                self._compensated_center_errors, dtype=np.float64
            )
            compensated_error_median = float(np.median(compensated_errors))
            compensated_error_p95 = float(np.percentile(compensated_errors, 95.0))
        else:
            compensated_error_median = None
            compensated_error_p95 = None
        return {
            "total_frames": int(self.total_frames),
            "tracking_frames": int(tracking_frames),
            "tracking_coverage": (
                float(tracking_frames / self.total_frames) if self.total_frames else 0.0
            ),
            "state_counts": {
                state.name: int(self.state_counts[state]) for state in TrackState
            },
            "retained_tracking_samples": int(len(self._centers)),
            "center_p95_minus_p05_xyz_m": spread_value,
            "planar_center_span_m": planar_span,
            "filtered_center_median_xyz_m": filtered_center_median,
            "speed_median_mps": speed_median,
            "compensated_center_error_median_m": compensated_error_median,
            "compensated_center_error_p95_m": compensated_error_p95,
            "max_planar_jump_m": float(self._max_planar_jump),
            "compensated_points_final": int(self._compensated_points_final),
        }
