"""Shared bounded monitoring snapshots for demo and live web dashboards."""

from collections import deque
import copy
import json
import math
from pathlib import Path
import threading
import time
import re

import numpy as np

try:
    from mid360_alarm import AlarmManager, JsonlEventWriter
    from mid360_geofence import GeofenceMonitor, load_geofence_config
    from mid360_robot_tracking import TrackState
    from mid360_background import load_background_npz
    from mid360_identity_association import IdentityAwareRobotTracker
    from mid360_identity_policy import IdentityAnchorLevel,classify_identity_anchor
    from mid360_rerun_pipeline import SlidingPointWindow, load_ground_transform, prepare_frame_layers
    from mid360_rerun_viewer import iter_live_sequence
    from mid360_robot_prior import SshRobotPriorSource
    from mid360_robot_tracking import RobotPointWindow, RobotTrackingConfig, process_robot_frame
    from mid360_stonesoup_tracking import StoneSoupTrackingConfig
    from mid360_static_site_map import (
        build_static_site_map,
        build_static_site_map_from_paths,
    )
    from mid360_robot_control import MonitoringObservation, StopReason
    from mid360_robot_reference_calibration import RobotReferenceCalibration,load_robot_reference_calibration
except ModuleNotFoundError:
    from work.mid360_alarm import AlarmManager, JsonlEventWriter
    from work.mid360_geofence import GeofenceMonitor, load_geofence_config
    from work.mid360_robot_tracking import TrackState
    from work.mid360_background import load_background_npz
    from work.mid360_identity_association import IdentityAwareRobotTracker
    from work.mid360_identity_policy import IdentityAnchorLevel,classify_identity_anchor
    from work.mid360_rerun_pipeline import SlidingPointWindow, load_ground_transform, prepare_frame_layers
    from work.mid360_rerun_viewer import iter_live_sequence
    from work.mid360_robot_prior import SshRobotPriorSource
    from work.mid360_robot_tracking import RobotPointWindow, RobotTrackingConfig, process_robot_frame
    from work.mid360_stonesoup_tracking import StoneSoupTrackingConfig
    from work.mid360_static_site_map import (
        build_static_site_map,
        build_static_site_map_from_paths,
    )
    from work.mid360_robot_control import MonitoringObservation, StopReason
    from work.mid360_robot_reference_calibration import RobotReferenceCalibration,load_robot_reference_calibration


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


def _alarm_counter(events_path):
    path = Path(events_path)
    if not path.is_file():
        return 0
    maximum = 0
    try:
        for line in path.read_text(encoding="utf-8").splitlines():
            match = re.search(r'"alarm_id"\s*:\s*"alarm-(\d+)"', line)
            if match:
                maximum = max(maximum, int(match.group(1)))
    except OSError:
        return 0
    return maximum


def _demo_site_map():
    points = np.array(
        [
            [-2.4, -2.4, 0.30],
            [-2.4, 1.4, 0.80],
            [0.4, -2.4, 1.50],
            [0.4, 1.4, 1.50],
            [-1.0, -0.5, 0.80],
        ],
        dtype=np.float64,
    )
    return build_static_site_map(
        points,
        np.eye(2),
        np.array([1.5, -1.0]),
        source_bytes=[b"mid360-dashboard-demo-site-map-v1"],
    )


class DemoMonitoringEngine:
    """Deterministic dashboard source that exercises the real safety and alarm code."""

    source = "demo"

    def __init__(self, config_path, events_path, update_hz=10.0, robot_control=None):
        self.config_path = Path(config_path)
        self.events_path = Path(events_path)
        self.update_hz = float(update_hz)
        if not math.isfinite(self.update_hz) or self.update_hz <= 0:
            raise ValueError("update_hz must be finite and positive")
        self.store = SnapshotStore()
        self.site_map = _demo_site_map()
        self.site_map_version = self.site_map["version"]
        self.events = []
        self._config_lock = threading.Lock()
        self._monitor = GeofenceMonitor(load_geofence_config(self.config_path))
        writer = JsonlEventWriter(self.events_path)

        def record_event(event):
            writer(event)
            self.events.append(copy.deepcopy(event))

        self._alarm = AlarmManager(
            record_event,
            sound_player=lambda _alarm_id: None,
            initial_counter=_alarm_counter(self.events_path),
        )
        self._trajectory = deque(maxlen=MAX_TRAJECTORY_POINTS)
        self._sequence = 0
        self._stop_event = threading.Event()
        self._thread = None
        self.robot_control = robot_control
        self._control_alarm_id = None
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
            "site_map_version": self.site_map_version,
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
        if self.robot_control is not None:
            self.robot_control.observe(MonitoringObservation(
                timestamp=timestamp, tracking_state="TRACKING",
                training_xy=tuple(position), speed_mps=0.0,
                safety_state=safety.state.value,lidar_online=True,alarm_active=alarm.alarm_active,
            ))
            if alarm.alarm_active and alarm.alarm_id != self._control_alarm_id:
                self.robot_control.request_stop(StopReason.GEOFENCE_ALARM, now=timestamp)
                self._control_alarm_id = alarm.alarm_id
            if not alarm.alarm_active: self._control_alarm_id = None
            snapshot["robot_control"] = self.robot_control.snapshot().to_dict()
        else:
            snapshot["robot_control"] = {"connection":"DEMO","state":"READY","can_goto":True,"can_stop":True,"can_enable":False}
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


class LiveMonitoringEngine:
    """Live ROS/prior engine publishing the same bounded schema as demo mode."""

    source = "live"

    def __init__(
        self,
        config_path,
        events_path,
        rotation_training_from_ground,
        translation_training_from_ground,
        *,
        background_model=None,
        ground_transform=None,
        frame_source_factory=None,
        prior_source=None,
        site_map=None,
        robot_control=None,
        robot_reference_calibration=None,
    ):
        self.config_path = Path(config_path)
        self.events_path = Path(events_path)
        self.rotation = np.asarray(rotation_training_from_ground, dtype=np.float64)
        self.translation = np.asarray(translation_training_from_ground, dtype=np.float64)
        if (
            self.rotation.shape != (2, 2)
            or self.translation.shape != (2,)
            or not np.isfinite(self.rotation).all()
            or not np.isfinite(self.translation).all()
        ):
            raise ValueError("training-map transform must be finite 2D rotation and translation")
        self.background_model = background_model
        self.ground_transform = ground_transform
        self.frame_source_factory = frame_source_factory
        self.prior_source = prior_source
        self.robot_control = robot_control
        if robot_reference_calibration is not None and not isinstance(
            robot_reference_calibration, RobotReferenceCalibration
        ):
            raise ValueError("robot_reference_calibration must be RobotReferenceCalibration")
        self.robot_reference_calibration = robot_reference_calibration
        self._control_alarm_id = None
        self.site_map = _demo_site_map() if site_map is None else copy.deepcopy(site_map)
        self.site_map_version = self.site_map["version"]
        self.store = SnapshotStore()
        self._config_lock = threading.Lock()
        self._monitor = GeofenceMonitor(load_geofence_config(self.config_path))
        self._alarm = AlarmManager(
            JsonlEventWriter(self.events_path),
            sound_player=lambda _alarm_id: None,
            initial_counter=_alarm_counter(self.events_path),
        )
        self._robot_config = RobotTrackingConfig()
        self._tracker = None
        self._robot_window = RobotPointWindow(self._robot_config.window_seconds)
        self._trajectory = deque(maxlen=MAX_TRAJECTORY_POINTS)
        self._sequence = 0
        self._stop_event = threading.Event()
        self._thread = None
        self._source = None
        self.last_error = ""

    @classmethod
    def for_observation_tests(
        cls,
        config_path,
        events_path,
        rotation_training_from_ground,
        translation_training_from_ground,
        *,
        robot_reference_calibration=None,
        robot_control=None,
    ):
        return cls(
            config_path,
            events_path,
            rotation_training_from_ground,
            translation_training_from_ground,
            site_map=_demo_site_map(),
            robot_reference_calibration=robot_reference_calibration,
            robot_control=robot_control,
        )

    @classmethod
    def from_paths(
        cls,
        *,
        config_path,
        events_path,
        background_path,
        ground_transform_path,
        map_transform_path,
        master_uri,
        publisher_node,
        topic,
        robot_host,
        robot_key,
        robot_known_hosts,
        robot_host_key_alias,
        robot_reference_calibration_path=None,
    ):
        data = json.loads(Path(map_transform_path).read_text(encoding="utf-8"))
        rotation = np.asarray(data["rotation_training_from_ground_rows"], dtype=np.float64)
        translation = np.asarray(data["translation_training_from_ground_m"], dtype=np.float64)
        prior_source = SshRobotPriorSource(
            robot_host, robot_key, robot_known_hosts, rotation, translation,
            host_key_alias=robot_host_key_alias,
        )
        site_map = build_static_site_map_from_paths(
            background_path,
            ground_transform_path,
            map_transform_path,
        )
        return cls(
            config_path,
            events_path,
            rotation,
            translation,
            background_model=load_background_npz(background_path),
            ground_transform=load_ground_transform(ground_transform_path),
            frame_source_factory=lambda: iter_live_sequence(master_uri, publisher_node, topic),
            prior_source=prior_source,
            site_map=site_map,
            robot_reference_calibration=None if robot_reference_calibration_path is None else load_robot_reference_calibration(robot_reference_calibration_path),
        )

    @property
    def active_config(self):
        with self._config_lock:
            return self._monitor.config

    def replace_geofence(self, config):
        with self._config_lock:
            self._monitor = GeofenceMonitor(config)

    def _to_training(self, points):
        array = np.asarray(points, dtype=np.float64)
        if not len(array):
            return np.empty((0, 2), dtype=np.float64)
        return array[:, :2] @ self.rotation.T + self.translation

    def process_observation(self, receive_time, raw_world, foreground_world, prior):
        receive_time = float(receive_time)
        raw_world = np.asarray(raw_world, dtype=np.float64)
        foreground_world = np.asarray(foreground_world, dtype=np.float64)
        bridge=None if self.robot_control is None else getattr(self.robot_control,"bridge",None);telemetry=None if bridge is None else bridge.latest_telemetry();qr_delta=None if telemetry is None or telemetry.qr_detected_at is None else receive_time-telemetry.qr_detected_at;qr_fresh=bool(telemetry and telemetry.detected_qr_id and qr_delta is not None and -.05<=qr_delta<=.30);anchor=classify_identity_anchor(prior,receive_time,qr_fresh);valid_prior=prior if anchor.level in (IdentityAnchorLevel.QR_STRONG,IdentityAnchorLevel.PRIOR_STRONG) else None
        if self._tracker is None and valid_prior is not None:
            self._tracker = IdentityAwareRobotTracker(
                valid_prior.tracking_xy, StoneSoupTrackingConfig()
            )

        track = None
        output = None
        if self._tracker is not None:
            output = process_robot_frame(
                foreground_world,
                receive_time,
                self._tracker,
                self._robot_window,
                self._robot_config,
                prior=valid_prior,
                anchor=anchor,
            )
            track = output.track

        training_xy = None
        raw_centroid_training_xy = None
        reference_mode = "RAW_CENTROID"
        velocity = [0.0, 0.0]
        track_state = TrackState.UNINITIALIZED if track is None else track.state
        if track is not None:
            velocity = track.velocity_xy.astype(float).tolist()
            if track.position_xyz is not None:
                raw_centroid_training_xy = (
                    self.rotation @ track.position_xyz[:2] + self.translation
                ).astype(float)
                training_xy = raw_centroid_training_xy.copy()
                if self.robot_reference_calibration is not None:
                    reference_yaw = None
                    if bool(
                        prior is not None
                        and prior.theta is not None
                        and -0.05 <= receive_time - prior.timestamp <= 0.5
                    ):
                        reference_yaw=prior.theta
                    elif bool(
                        telemetry is not None
                        and telemetry.theta is not None
                        and telemetry.location_received_at is not None
                        and -0.05<=receive_time-telemetry.location_received_at<=0.5
                    ):
                        reference_yaw=telemetry.theta
                    if reference_yaw is not None:
                        training_xy = self.robot_reference_calibration.apply(
                            raw_centroid_training_xy, reference_yaw
                        )
                        reference_mode = "CALIBRATED_BASE"
                    else:
                        training_xy = None
                        reference_mode = "YAW_UNAVAILABLE"
                if track.state is TrackState.TRACKING:
                    if training_xy is not None:
                        self._trajectory.append(training_xy.copy())

        with self._config_lock:
            safety = self._monitor.update(receive_time, training_xy, track_state)
            raw_polygon = _polygon_xy(self._monitor.raw_polygon)
            effective_polygon = _polygon_xy(self._monitor.effective_polygon)
            version = self._monitor.config.version
        alarm = self._alarm.consume(safety)
        self._sequence += 1
        snapshot = {
            "schema": "mid360-monitor-snapshot-v1",
            "sequence": self._sequence,
            "timestamp": receive_time,
            "source": self.source,
            "site_map_version": self.site_map_version,
            "health": {
                "lidar": "ONLINE",
                "robot_prior": "FRESH" if valid_prior is not None else ("MISSING" if prior is None else "STALE"),
                "event_log": "HEALTHY" if alarm.event_log_healthy else "ERROR",
                "websocket": "READY",
            },
            "tracking": {
                "state": track_state.name,
                "training_xy": None if training_xy is None else training_xy.tolist(),
                "raw_centroid_training_xy": None if raw_centroid_training_xy is None else raw_centroid_training_xy.tolist(),
                "reference_mode": reference_mode,
                "reference_calibration_version": None if self.robot_reference_calibration is None else self.robot_reference_calibration.version,
                "velocity_xy": velocity,
                "speed_mps": float(np.linalg.norm(velocity)),
                "prior_score": None if prior is None else prior.score,
                "prior_age_s": None if prior is None else receive_time - prior.timestamp,
                "identity_anchor_level":anchor.level.value,
                "identity_reason":anchor.reason if output is None else (output.track.identity_conflict_reason or anchor.reason),
                "candidate_count":0 if output is None else output.track.candidate_count,
            },
            "safety": {
                "state": safety.state.value,
                "signed_clearance_m": safety.signed_clearance_m,
                "nearest_boundary_xy": None if safety.nearest_boundary_xy is None else list(safety.nearest_boundary_xy),
                "alarm_active": alarm.alarm_active,
                "alarm_id": alarm.alarm_id,
            },
            "geofence": {"version": version, "raw_polygon": raw_polygon, "effective_polygon": effective_polygon},
            "visual": {
                "points_xy": bounded_xy(self._to_training(raw_world), MAX_SCENE_POINTS),
                "foreground_xy": bounded_xy(self._to_training(foreground_world), MAX_FOREGROUND_POINTS),
                "trajectory_xy": bounded_xy(np.asarray(self._trajectory, dtype=np.float64).reshape(-1, 2), MAX_TRAJECTORY_POINTS),
            },
        }
        if self.robot_control is not None:
            self.robot_control.observe(MonitoringObservation(
                timestamp=receive_time, tracking_state=track_state.name,
                training_xy=None if training_xy is None else tuple(training_xy),
                speed_mps=float(np.linalg.norm(velocity)),
                safety_state=safety.state.value,lidar_online=True,alarm_active=alarm.alarm_active,identity_anchor_level=anchor.level.value,identity_reason=anchor.reason if output is None else (output.track.identity_conflict_reason or anchor.reason),candidate_count=0 if output is None else output.track.candidate_count,
            ))
            if alarm.alarm_active and alarm.alarm_id != self._control_alarm_id:
                self.robot_control.request_stop(StopReason.GEOFENCE_ALARM, now=receive_time)
                self._control_alarm_id = alarm.alarm_id
            if not alarm.alarm_active: self._control_alarm_id = None
            snapshot["robot_control"] = self.robot_control.snapshot().to_dict()
        else:
            snapshot["robot_control"] = {"connection":"UNAVAILABLE","state":"DISCONNECTED","can_goto":False,"can_stop":False,"can_enable":False}
        self.store.publish(snapshot)
        return copy.deepcopy(snapshot)

    def _run(self):
        dense_window = SlidingPointWindow(self._robot_config.window_seconds)
        try:
            if self.prior_source is not None:
                self.prior_source.start()
            self._source = self.frame_source_factory()
            for _, receive_time, points, _metadata in self._source:
                if self._stop_event.is_set():
                    break
                raw_world, _dense, foreground_world = prepare_frame_layers(
                    points,
                    self.background_model,
                    self.ground_transform,
                    dense_window,
                    receive_time,
                )
                prior = None if self.prior_source is None else self.prior_source.latest_at(receive_time)
                self.process_observation(receive_time, raw_world, foreground_world, prior)
        except Exception as error:
            self.last_error = str(error)
        finally:
            if self._source is not None and hasattr(self._source, "close"):
                self._source.close()
            self._source = None
            if self.prior_source is not None:
                self.prior_source.close()

    def start(self):
        if self.frame_source_factory is None:
            raise RuntimeError("live frame source is not configured")
        if self._thread is not None and self._thread.is_alive():
            return self
        bridge = None if self.robot_control is None else getattr(self.robot_control, "bridge", None)
        if bridge is not None and hasattr(bridge, "start"):
            bridge.start()
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        self._thread = None
        bridge = None if self.robot_control is None else getattr(self.robot_control, "bridge", None)
        if bridge is not None and hasattr(bridge, "stop"):
            bridge.stop()
