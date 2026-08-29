"""Preview, backup, atomically replace, reload, and audit geofence JSON."""

from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import tempfile
import threading

from shapely.geometry import Polygon

try:
    from mid360_geofence import GeofenceConfig, GeofenceMonitor, load_geofence_config
    from mid360_robot_tracking import TrackState
except ModuleNotFoundError:
    from work.mid360_geofence import GeofenceConfig, GeofenceMonitor, load_geofence_config
    from work.mid360_robot_tracking import TrackState


def _polygon_list(polygon):
    return [[float(x), float(y)] for x, y in list(polygon.exterior.coords)[:-1]]


def _polygon_hash(vertices):
    encoded = json.dumps(vertices, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest().upper()


def _atomic_write(path, data):
    path = Path(path)
    descriptor, temporary = tempfile.mkstemp(
        prefix=f".{path.name}.", suffix=".tmp", dir=path.parent
    )
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    except BaseException:
        try:
            os.unlink(temporary)
        except FileNotFoundError:
            pass
        raise


class GeofenceConfigManager:
    """Own the active fence and keep disk, memory, backup, and audit consistent."""

    def __init__(self, config_path, loader=load_geofence_config, on_activate=None):
        self.config_path = Path(config_path)
        self.loader = loader
        self.on_activate = (lambda _config: None) if on_activate is None else on_activate
        if not callable(loader) or not callable(self.on_activate):
            raise ValueError("loader and on_activate must be callable")
        self.audit_path = self.config_path.with_name(
            f"{self.config_path.stem}.audit.jsonl"
        )
        self._lock = threading.Lock()
        self.active_config = self.loader(self.config_path)

    @staticmethod
    def _draft(vertices, base, version):
        return GeofenceConfig(
            version=version,
            polygon_vertices=tuple(tuple(point) for point in vertices),
            robot_radius_m=base.robot_radius_m,
            calibration_margin_m=base.calibration_margin_m,
            warning_distance_m=base.warning_distance_m,
            alarm_delay_s=base.alarm_delay_s,
            recovery_delay_s=base.recovery_delay_s,
        )

    @staticmethod
    def _payload(config):
        return {
            "schema": "mid360-geofence-v1",
            "version": config.version,
            "coordinate_frame": "training_map",
            "polygon_vertices": [list(point) for point in config.polygon_vertices],
            "robot_radius_m": config.robot_radius_m,
            "calibration_margin_m": config.calibration_margin_m,
            "warning_distance_m": config.warning_distance_m,
            "alarm_delay_s": config.alarm_delay_s,
            "recovery_delay_s": config.recovery_delay_s,
        }

    def current_payload(self):
        with self._lock:
            return self._payload(self.active_config)

    def preview(self, vertices, current_xy=None):
        with self._lock:
            draft = self._draft(vertices, self.active_config, "preview")
        monitor = GeofenceMonitor(draft)
        if current_xy is None:
            state = "TRACK_UNCERTAIN"
            signed_clearance = None
        else:
            result = monitor.update(0.0, current_xy, TrackState.TRACKING)
            state = result.state.value
            signed_clearance = result.signed_clearance_m
        return {
            "state": state,
            "signed_clearance_m": signed_clearance,
            "raw_polygon": _polygon_list(monitor.raw_polygon),
            "effective_polygon": _polygon_list(monitor.effective_polygon),
        }

    def _next_version(self):
        match = re.fullmatch(r"mount-v2-web-(\d+)", self.active_config.version)
        number = int(match.group(1)) + 1 if match else 1
        return f"mount-v2-web-{number:04d}"

    def _append_audit(self, record):
        self.audit_path.parent.mkdir(parents=True, exist_ok=True)
        with self.audit_path.open("a", encoding="utf-8", newline="\n") as stream:
            stream.write(json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n")

    def save(self, vertices, source_ip):
        if not isinstance(source_ip, str) or not source_ip:
            raise ValueError("source_ip must be a non-empty string")
        with self._lock:
            version = self._next_version()
            draft = self._draft(vertices, self.active_config, version)
            new_payload = self._payload(draft)
            encoded = (
                json.dumps(new_payload, ensure_ascii=False, indent=2) + "\n"
            ).encode("utf-8")
            original = self.config_path.read_bytes()
            old_payload = json.loads(original.decode("utf-8"))
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            backup = self.config_path.with_name(
                f"{self.config_path.stem}.backup-{stamp}-{self.active_config.version}.json"
            )
            shutil.copy2(self.config_path, backup)
            record = {
                "timestamp_local": datetime.now().astimezone().isoformat(),
                "source_ip": source_ip,
                "old_version": self.active_config.version,
                "new_version": version,
                "old_polygon_sha256": _polygon_hash(old_payload["polygon_vertices"]),
                "new_polygon_sha256": _polygon_hash(new_payload["polygon_vertices"]),
                "backup_path": str(backup),
            }
            try:
                _atomic_write(self.config_path, encoded)
                try:
                    reloaded = self.loader(self.config_path)
                except Exception as error:
                    _atomic_write(self.config_path, original)
                    record["outcome"] = "rolled_back"
                    record["error"] = str(error)
                    self._append_audit(record)
                    raise ValueError(f"geofence reload failed; original restored: {error}") from error
                self.on_activate(reloaded)
                self.active_config = reloaded
                record["outcome"] = "activated"
                self._append_audit(record)
                return {
                    "version": reloaded.version,
                    "backup_path": str(backup),
                    "audit_path": str(self.audit_path),
                    "config": self._payload(reloaded),
                }
            except Exception:
                raise
