"""Strict SSH `/location --csv` stream converted into local weak priors."""

import csv
from collections import deque
from pathlib import Path
import subprocess
import threading
import time

import numpy as np

try:
    from mid360_identity_association import RobotLocationPrior
except ModuleNotFoundError:
    from work.mid360_identity_association import RobotLocationPrior


def parse_location_csv_line(line):
    """Parse one ROS 2 CSV row; ignore warnings, separators, and partial lines."""
    if not isinstance(line, str):
        return None
    try:
        fields = next(csv.reader([line.strip()]))
    except (csv.Error, StopIteration):
        return None
    if len(fields) != 7:
        return None
    try:
        score = float(fields[3])
        x = float(fields[4])
        y = float(fields[5])
        theta = float(fields[6])
    except (TypeError, ValueError):
        return None
    values = np.asarray([score, x, y, theta], dtype=np.float64)
    if not np.isfinite(values).all() or not 0.0 <= score <= 1.0:
        return None
    return {"score": score, "training_xy": (x, y), "theta": theta}


class RobotPriorBuffer:
    """Hold only the latest complete sample using local receipt monotonic time."""

    def __init__(self, rotation_training_from_ground, translation_training_from_ground):
        rotation = np.asarray(rotation_training_from_ground, dtype=np.float64)
        translation = np.asarray(translation_training_from_ground, dtype=np.float64)
        if (
            rotation.shape != (2, 2)
            or translation.shape != (2,)
            or not np.isfinite(rotation).all()
            or not np.isfinite(translation).all()
        ):
            raise ValueError("map transform must be finite 2D rotation and translation")
        if not np.allclose(rotation.T @ rotation, np.eye(2), atol=1e-6):
            raise ValueError("map rotation must be orthonormal")
        self.rotation = rotation.copy()
        self.translation = translation.copy()
        self._latest = None
        self._history = deque(maxlen=2048)
        self._lock = threading.Lock()
        self.accepted_samples = 0

    def update_csv_line(self, line, received_time=None):
        parsed = parse_location_csv_line(line)
        if parsed is None:
            return False
        received_time = time.monotonic() if received_time is None else float(received_time)
        if not np.isfinite(received_time):
            raise ValueError("received_time must be finite")
        training = np.asarray(parsed["training_xy"], dtype=np.float64)
        tracking = self.rotation.T @ (training - self.translation)
        prior = RobotLocationPrior(
            (float(tracking[0]), float(tracking[1])),
            received_time,
            parsed["score"],
            theta=parsed["theta"],
        )
        with self._lock:
            self._latest = prior
            self._history.append(prior)
            self.accepted_samples += 1
        return True

    def latest(self):
        with self._lock:
            return self._latest

    def latest_at(self, timestamp):
        timestamp = float(timestamp)
        if not np.isfinite(timestamp):
            raise ValueError("timestamp must be finite")
        with self._lock:
            for prior in reversed(self._history):
                if prior.timestamp <= timestamp:
                    return prior
        return None


class BridgeRobotPriorSource:
    """Reuse the owned control bridge `/location` telemetry without another ROS process."""

    def __init__(self, bridge, rotation_training_from_ground, translation_training_from_ground):
        rotation = np.asarray(rotation_training_from_ground, dtype=np.float64)
        translation = np.asarray(translation_training_from_ground, dtype=np.float64)
        if (
            rotation.shape != (2, 2)
            or translation.shape != (2,)
            or not np.isfinite(rotation).all()
            or not np.isfinite(translation).all()
            or not np.allclose(rotation.T @ rotation, np.eye(2), atol=1e-6)
        ):
            raise ValueError("map transform must be finite 2D rotation and translation")
        if not hasattr(bridge, "latest_telemetry"):
            raise ValueError("bridge must provide latest_telemetry")
        self.bridge=bridge;self.rotation=rotation.copy();self.translation=translation.copy()
        self._history=deque(maxlen=2048);self._lock=threading.Lock();self._last_timestamp=None;self.accepted_samples=0

    def _capture_latest(self):
        telemetry=self.bridge.latest_telemetry()
        if telemetry is None or telemetry.location_xy is None or telemetry.location_received_at is None or telemetry.location_score is None:return
        timestamp=float(telemetry.location_received_at)
        values=np.asarray([*telemetry.location_xy,timestamp,telemetry.location_score],dtype=np.float64)
        if not np.isfinite(values).all() or not 0.0<=float(telemetry.location_score)<=1.0:return
        with self._lock:
            if self._last_timestamp is not None and timestamp<=self._last_timestamp:return
            training=np.asarray(telemetry.location_xy,dtype=np.float64);tracking=self.rotation.T@(training-self.translation)
            prior=RobotLocationPrior((float(tracking[0]),float(tracking[1])),timestamp,float(telemetry.location_score),theta=telemetry.theta)
            self._history.append(prior);self._last_timestamp=timestamp;self.accepted_samples+=1

    def start(self):return self
    def close(self):return None
    def latest(self):
        self._capture_latest()
        with self._lock:return None if not self._history else self._history[-1]
    def latest_at(self,timestamp):
        timestamp=float(timestamp)
        if not np.isfinite(timestamp):raise ValueError("timestamp must be finite")
        self._capture_latest()
        with self._lock:
            for prior in reversed(self._history):
                if prior.timestamp<=timestamp:return prior
        return None


class SshRobotPriorSource:
    """Own a strict-key SSH process that streams robot `/location` CSV rows."""

    def __init__(self, host, key_path, known_hosts_path, rotation, translation, *, host_key_alias):
        if not isinstance(host, str) or not host or any(char.isspace() for char in host):
            raise ValueError("host must be a non-empty address without whitespace")
        if not isinstance(host_key_alias, str) or not host_key_alias or any(char.isspace() for char in host_key_alias):
            raise ValueError("host_key_alias must be a non-empty address without whitespace")
        self.host = host
        self.host_key_alias = host_key_alias
        self.key_path = Path(key_path)
        self.known_hosts_path = Path(known_hosts_path)
        if not self.key_path.is_file() or not self.known_hosts_path.is_file():
            raise ValueError("SSH key and known_hosts files must exist")
        self.buffer = RobotPriorBuffer(rotation, translation)
        self.process = None
        self.thread = None
        self.last_error = ""

    def start(self):
        if self.process is not None:
            raise RuntimeError("robot prior source is already started")
        remote = (
            "source /opt/ros/humble/setup.bash && "
            "source /opt/tetraelc/applet/TRobot_BASE/core_ros2/install/setup.bash && "
            "python3 -u /opt/ros/humble/bin/ros2 topic echo /location --csv"
        )
        command = [
            "ssh",
            "-i",
            str(self.key_path),
            "-o",
            "IdentitiesOnly=yes",
            "-o",
            "BatchMode=yes",
            "-o",
            "PasswordAuthentication=no",
            "-o",
            "KbdInteractiveAuthentication=no",
            "-o",
            "StrictHostKeyChecking=yes",
            "-o",
            f"HostKeyAlias={self.host_key_alias}",
            "-o",
            f"UserKnownHostsFile={self.known_hosts_path}",
            f"root@{self.host}",
            f"bash -lc '{remote}'",
        ]
        self.process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()
        return self

    def _read_loop(self):
        try:
            for line in self.process.stdout:
                self.buffer.update_csv_line(line, received_time=time.monotonic())
        except Exception as error:
            self.last_error = str(error)

    def latest(self):
        return self.buffer.latest()

    def latest_at(self, timestamp):
        return self.buffer.latest_at(timestamp)

    @property
    def accepted_samples(self):
        return self.buffer.accepted_samples

    def close(self):
        process = self.process
        self.process = None
        if process is None:
            return
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3.0)
        if self.thread is not None:
            self.thread.join(timeout=1.0)
        if process.stdout is not None:
            process.stdout.close()
