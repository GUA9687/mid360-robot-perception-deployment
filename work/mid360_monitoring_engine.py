"""Shared bounded monitoring snapshots for demo and live web dashboards."""

from collections import deque
import copy
import math
from pathlib import Path
import threading
import time

import numpy as np

try:
    from mid360_alarm import AlarmManager, JsonlEventWriter
    from mid360_geofence import GeofenceMonitor, load_geofence_config
    from mid360_robot_tracking import TrackState
except ModuleNotFoundError:
    from work.mid360_alarm import AlarmManager, JsonlEventWriter
    from work.mid360_geofence import GeofenceMonitor, load_geofence_config
    from work.mid360_robot_tracking import TrackState


MAX_SCENE_POINTS = 2000
MAX_FOREGROUND_POINTS = 1000
MAX_TRAJECTORY_POINTS = 500


def bounded_xy(points, limit):
    """Return deterministic, JSON-safe XY samples including both endpoints."""
    if isinstance(limit, bool) or not isinstance(limit, (int, np.integer)) or limit <= 0:
        raise ValueError("limit must be a positive integer")
    try:
        array = np.asarray(points, dtype=np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError("points must be numeric") from error
    if array.ndim != 2 or array.shape[1] not in (2, 3):
        raise ValueError("points must have shape (N, 2) or (N, 3)")
    if not np.isfinite(array).all():
        raise ValueError("points must be finite")
    if not len(array):
        return []
    if len(array) <= limit:
        selected = array
    elif limit == 1:
        selected = array[[0]]
    else:
        indices = np.linspace(0, len(array) - 1, limit, dtype=np.int64)
        selected = array[indices]
    return selected[:, :2].astype(float).tolist()


class SnapshotStore:
    """Copy-owning latest-only store shared by engine threads and web clients."""

    def __init__(self):
        self._condition = threading.Condition()
        self._snapshot = None

    def publish(self, snapshot):
        if not isinstance(snapshot, dict) or not isinstance(snapshot.get("sequence"), int):
            raise ValueError("snapshot must be a dict with integer sequence")
        owned = copy.deepcopy(snapshot)
        with self._condition:
            if (
                self._snapshot is not None
                and owned["sequence"] <= self._snapshot["sequence"]
            ):
                raise ValueError("snapshot sequence must strictly increase")
            self._snapshot = owned
            self._condition.notify_all()

    def latest(self):
        with self._condition:
            return None if self._snapshot is None else copy.deepcopy(self._snapshot)

    def wait_for_sequence(self, after, timeout):
        if isinstance(after, bool) or not isinstance(after, int):
            raise ValueError("after must be an integer")
        timeout = float(timeout)
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("timeout must be finite and non-negative")
        deadline = time.monotonic() + timeout
        with self._condition:
            while self._snapshot is None or self._snapshot["sequence"] <= after:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._condition.wait(remaining)
            return copy.deepcopy(self._snapshot)


def _polygon_xy(polygon):
    return [[float(x), float(y)] for x, y in list(polygon.exterior.coords)[:-1]]


class DemoMonitoringEngine:
    """Deterministic dashboard source that exercises the real safety and alarm code."""

    source = "demo"

    def __init__(self, config_path, events_path, update_hz=10.0):
        self.config_path = Path(config_path)
        self.events_path = Path(events_path)
        self.update_hz = float(update_hz)
        if not math.isfinite(self.update_hz) or self.update_hz <= 0:
            raise ValueError("update_hz must be finite and positive")
        self.store = SnapshotStore()
        self.events = []
        self._config_lock = threading.Lock()
        self._monitor = GeofenceMonitor(load_geofence_config(self.config_path))
        writer = JsonlEventWriter(self.events_path)

        def record_event(event):
            writer(event)
            self.events.append(copy.deepcopy(event))

        self._alarm = AlarmManager(record_event, sound_player=lambda _alarm_id: None)
        self._trajectory = deque(maxlen=MAX_TRAJECTORY_POINTS)
        self._sequence = 0
        self._stop_event = threading.Event()
        self._thread = None
        grid = np.linspace(-3.0, 2.0, 51)
        gx, gy = np.meshgrid(grid, grid)
        self._scene_points = np.column_stack((gx.ravel(), gy.ravel()))

    @property
    def active_config(self):
        with self._config_lock:
            return self._monitor.config

    def replace_geofence(self, config):
        with self._config_lock:
            self._monitor = GeofenceMonitor(config)

    @staticmethod
    def _position(timestamp):
        phase = float(timestamp) % 20.0
        if phase < 5.0:
            return np.array([-1.0 + phase * 0.1, 0.0], dtype=np.float64)
        if phase < 8.0:
            return np.array([0.05, 0.0], dtype=np.float64)
        if phase < 12.0:
            return np.array([0.35, 0.0], dtype=np.float64)
        return np.array([-1.0, 0.0], dtype=np.float64)

    def step(self, timestamp):
        timestamp = float(timestamp)
        position = self._position(timestamp)
        self._trajectory.append(position.copy())
        with self._config_lock:
            safety = self._monitor.update(timestamp, position, TrackState.TRACKING)
            raw_polygon = _polygon_xy(self._monitor.raw_polygon)
            effective_polygon = _polygon_xy(self._monitor.effective_polygon)
            version = self._monitor.config.version
        alarm = self._alarm.consume(safety)
        angle = np.linspace(0.0, math.tau, 1200, endpoint=False)
        foreground = np.column_stack(
            (position[0] + 0.18 * np.cos(angle), position[1] + 0.28 * np.sin(angle))
        )
        self._sequence += 1
        snapshot = {
            "schema": "mid360-monitor-snapshot-v1",
            "sequence": self._sequence,
            "timestamp": timestamp,
            "source": self.source,
            "health": {
                "lidar": "DEMO",
                "robot_prior": "DEMO",
                "event_log": "HEALTHY" if alarm.event_log_healthy else "ERROR",
                "websocket": "READY",
            },
            "tracking": {
                "state": "TRACKING",
                "training_xy": position.astype(float).tolist(),
                "velocity_xy": [0.0, 0.0],
                "speed_mps": 0.0,
                "prior_score": 1.0,
                "prior_age_s": 0.0,
            },
            "safety": {
                "state": safety.state.value,
                "signed_clearance_m": safety.signed_clearance_m,
                "nearest_boundary_xy": (
                    None
                    if safety.nearest_boundary_xy is None
                    else list(safety.nearest_boundary_xy)
                ),
                "alarm_active": alarm.alarm_active,
                "alarm_id": alarm.alarm_id,
            },
            "geofence": {
                "version": version,
                "raw_polygon": raw_polygon,
                "effective_polygon": effective_polygon,
            },
            "visual": {
                "points_xy": bounded_xy(self._scene_points, MAX_SCENE_POINTS),
                "foreground_xy": bounded_xy(foreground, MAX_FOREGROUND_POINTS),
                "trajectory_xy": bounded_xy(
                    np.asarray(self._trajectory, dtype=np.float64),
                    MAX_TRAJECTORY_POINTS,
                ),
            },
        }
        self.store.publish(snapshot)
        return copy.deepcopy(snapshot)

    def _run(self):
        start = time.monotonic()
        interval = 1.0 / self.update_hz
        while not self._stop_event.is_set():
            self.step(time.monotonic() - start)
            self._stop_event.wait(interval)

    def start(self):
        if self._thread is not None and self._thread.is_alive():
            return self
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._thread = None
