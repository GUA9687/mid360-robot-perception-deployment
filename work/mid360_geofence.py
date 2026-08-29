"""Shapely virtual-fence geometry and timestamp-based alarm hysteresis."""

from dataclasses import dataclass
from enum import Enum
import json
from pathlib import Path

import numpy as np
from shapely.geometry import Point, Polygon
from shapely.ops import nearest_points

try:
    from mid360_robot_tracking import TrackState, _contains_boolean, _finite_float
except ModuleNotFoundError:
    from work.mid360_robot_tracking import TrackState, _contains_boolean, _finite_float


class SafetyState(str, Enum):
    INSIDE = "INSIDE"
    NEAR_BOUNDARY = "NEAR_BOUNDARY"
    OUTSIDE_PENDING = "OUTSIDE_PENDING"
    ALARM = "ALARM"
    TRACK_UNCERTAIN = "TRACK_UNCERTAIN"


def _nonnegative(value, name):
    value = _finite_float(value, name)
    if value < 0:
        raise ValueError(f"{name} must be non-negative")
    return value


@dataclass(frozen=True)
class GeofenceConfig:
    version: str
    polygon_vertices: tuple[tuple[float, float], ...]
    robot_radius_m: float
    calibration_margin_m: float
    warning_distance_m: float
    alarm_delay_s: float
    recovery_delay_s: float

    def __post_init__(self):
        if not isinstance(self.version, str) or not self.version.strip():
            raise ValueError("version must be a non-empty string")
        if _contains_boolean(self.polygon_vertices):
            raise ValueError("polygon vertices must not contain booleans")
        try:
            vertices = np.asarray(self.polygon_vertices, dtype=np.float64)
        except (TypeError, ValueError) as error:
            raise ValueError("polygon vertices must be numeric") from error
        if (
            vertices.ndim != 2
            or vertices.shape[1] != 2
            or len(vertices) < 3
            or not np.isfinite(vertices).all()
        ):
            raise ValueError("polygon vertices must be finite XY pairs")
        normalized = tuple((float(x), float(y)) for x, y in vertices)
        object.__setattr__(self, "polygon_vertices", normalized)
        for name in (
            "robot_radius_m",
            "calibration_margin_m",
            "warning_distance_m",
            "alarm_delay_s",
            "recovery_delay_s",
        ):
            object.__setattr__(self, name, _nonnegative(getattr(self, name), name))
        if self.alarm_delay_s <= 0 or self.recovery_delay_s <= 0:
            raise ValueError("alarm and recovery delays must be positive")

        polygon = Polygon(normalized)
        if not polygon.is_valid or polygon.is_empty or polygon.area <= 0:
            raise ValueError("invalid polygon")
        effective = polygon.buffer(
            -(self.robot_radius_m + self.calibration_margin_m), join_style=2
        )
        if effective.is_empty or effective.geom_type != "Polygon" or effective.area <= 0:
            raise ValueError("effective polygon is empty or disconnected")


@dataclass(frozen=True)
class SafetySnapshot:
    timestamp: float
    state: SafetyState
    training_xy: tuple[float, float] | None
    signed_clearance_m: float | None
    nearest_boundary_xy: tuple[float, float] | None
    alarm_active: bool
    config_version: str

    def as_dict(self):
        return {
            "timestamp": self.timestamp,
            "state": self.state.value,
            "training_xy": None if self.training_xy is None else list(self.training_xy),
            "signed_clearance_m": self.signed_clearance_m,
            "nearest_boundary_xy": (
                None
                if self.nearest_boundary_xy is None
                else list(self.nearest_boundary_xy)
            ),
            "alarm_active": self.alarm_active,
            "config_version": self.config_version,
        }


def load_geofence_config(path):
    try:
        payload = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ValueError("invalid geofence JSON") from error
    if payload.get("schema") != "mid360-geofence-v1":
        raise ValueError("unsupported geofence schema")
    try:
        return GeofenceConfig(
            version=payload["version"],
            polygon_vertices=tuple(tuple(point) for point in payload["polygon_vertices"]),
            robot_radius_m=payload["robot_radius_m"],
            calibration_margin_m=payload["calibration_margin_m"],
            warning_distance_m=payload["warning_distance_m"],
            alarm_delay_s=payload["alarm_delay_s"],
            recovery_delay_s=payload["recovery_delay_s"],
        )
    except (KeyError, TypeError, ValueError) as error:
        if isinstance(error, ValueError):
            raise
        raise ValueError("invalid geofence fields") from error


class GeofenceMonitor:
    """Classify trusted map positions and preserve alarm hysteresis across dropouts."""

    def __init__(self, config):
        if not isinstance(config, GeofenceConfig):
            raise ValueError("config must be GeofenceConfig")
        self.config = config
        self.raw_polygon = Polygon(config.polygon_vertices)
        self.effective_polygon = self.raw_polygon.buffer(
            -(config.robot_radius_m + config.calibration_margin_m), join_style=2
        )
        self._last_time = None
        self._outside_since = None
        self._inside_since = None
        self._alarm_active = False

    @staticmethod
    def _valid_xy(training_xy):
        if _contains_boolean(training_xy):
            raise ValueError("training_xy must not contain booleans")
        try:
            xy = np.asarray(training_xy, dtype=np.float64)
        except (TypeError, ValueError) as error:
            raise ValueError("training_xy must be numeric") from error
        if xy.shape != (2,) or not np.isfinite(xy).all():
            raise ValueError("training_xy must be finite with shape (2,)")
        return xy

    def _snapshot(self, timestamp, state, xy=None, clearance=None, nearest=None):
        return SafetySnapshot(
            timestamp=float(timestamp),
            state=state,
            training_xy=None if xy is None else (float(xy[0]), float(xy[1])),
            signed_clearance_m=None if clearance is None else float(clearance),
            nearest_boundary_xy=(
                None if nearest is None else (float(nearest.x), float(nearest.y))
            ),
            alarm_active=bool(self._alarm_active),
            config_version=self.config.version,
        )

    def update(self, timestamp, training_xy, track_state):
        timestamp = _finite_float(timestamp, "timestamp")
        if self._last_time is not None and timestamp <= self._last_time:
            raise ValueError("timestamp must be strictly increasing")
        self._last_time = timestamp
        if track_state is not TrackState.TRACKING or training_xy is None:
            self._outside_since = None
            self._inside_since = None
            return self._snapshot(timestamp, SafetyState.TRACK_UNCERTAIN)

        xy = self._valid_xy(training_xy)
        point = Point(float(xy[0]), float(xy[1]))
        nearest = nearest_points(point, self.effective_polygon.boundary)[1]
        inside = self.effective_polygon.covers(point)
        clearance = float(point.distance(self.effective_polygon.boundary))
        if not inside:
            clearance = -clearance
            self._inside_since = None
            if self._outside_since is None:
                self._outside_since = timestamp
            if timestamp - self._outside_since + 1e-12 >= self.config.alarm_delay_s:
                self._alarm_active = True
                state = SafetyState.ALARM
            else:
                state = SafetyState.OUTSIDE_PENDING
            return self._snapshot(timestamp, state, xy, clearance, nearest)

        self._outside_since = None
        if self._alarm_active:
            if self._inside_since is None:
                self._inside_since = timestamp
            if timestamp - self._inside_since + 1e-12 >= self.config.recovery_delay_s:
                self._alarm_active = False
            else:
                return self._snapshot(
                    timestamp, SafetyState.ALARM, xy, clearance, nearest
                )
        self._inside_since = None
        state = (
            SafetyState.NEAR_BOUNDARY
            if clearance <= self.config.warning_distance_m
            else SafetyState.INSIDE
        )
        return self._snapshot(timestamp, state, xy, clearance, nearest)
