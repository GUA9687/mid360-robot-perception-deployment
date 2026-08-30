"""Owned strict-SSH transport for the robot-side JSONL ROS bridge."""

import copy
from dataclasses import dataclass
import math
from pathlib import Path
import shutil
import subprocess
import threading
import time

try:
    from mid360_robot_bridge_protocol import decode_message, encode_message
    from mid360_robot_control import RobotTelemetry
except ModuleNotFoundError:
    from work.mid360_robot_bridge_protocol import decode_message, encode_message
    from work.mid360_robot_control import RobotTelemetry


@dataclass(frozen=True, slots=True)
class SshRobotBridgeConfig:
    host: str
    user: str
    key_path: Path
    known_hosts_path: Path
    host_key_alias: str
    remote_script_path: Path
    heartbeat_s: float = 0.25
    telemetry_timeout_s: float = 0.75

    def __post_init__(self):
        for name in ("key_path", "known_hosts_path"):
            path=Path(getattr(self,name))
            if not path.is_file(): raise ValueError(f"{name} must name an existing file")
            object.__setattr__(self,name,path)
        if not self.host or not self.user or not self.host_key_alias: raise ValueError("SSH identity fields are required")
        if not isinstance(self.remote_script_path,str) or not self.remote_script_path.startswith("/") or any(c in self.remote_script_path for c in "\r\n\0"):
            raise ValueError("remote_script_path must be an absolute robot path")


class SshRobotBridgeClient:
    def __init__(self, config, *, popen_factory=subprocess.Popen, clock=time.monotonic, ssh_executable=None):
        self.config=config; self.popen_factory=popen_factory; self.clock=clock
        self.ssh_executable=ssh_executable or shutil.which("ssh") or "ssh"
        self._process=None; self._reader=None; self._heartbeat=None; self._stop=threading.Event()
        self._write_lock=threading.Lock(); self._data_lock=threading.Lock(); self._telemetry=None; self._received_at=None
        self._desired_velocity=None;self._velocity_sequence=0

    def _command(self):
        c=self.config
        remote=("source /opt/ros/humble/setup.bash; "
                "source /opt/tetraelc/applet/TRobot_BASE/core_ros2/install/setup.bash; "
                "source /opt/tetraelc/applet/TRobot_BASE/slam_ros2/install/setup.bash; "
                f"python3 {c.remote_script_path}")
        return [self.ssh_executable,"-i",str(c.key_path),"-o","BatchMode=yes","-o","PasswordAuthentication=no",
                "-o","KbdInteractiveAuthentication=no","-o","StrictHostKeyChecking=yes","-o",f"HostKeyAlias={c.host_key_alias}",
                "-o",f"UserKnownHostsFile={c.known_hosts_path}","-o","ConnectTimeout=5","-o","ServerAliveInterval=1",
                "-o","ServerAliveCountMax=2",f"{c.user}@{c.host}",remote]

    def start(self):
        if self._process is not None and self._process.poll() is None: return self
        self._stop.clear()
        self._process=self.popen_factory(self._command(),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=0)
        self._reader=threading.Thread(target=self._read_loop,daemon=True); self._reader.start()
        self._heartbeat=threading.Thread(target=self._heartbeat_loop,daemon=True); self._heartbeat.start()
        return self

    def _read_loop(self):
        while not self._stop.is_set() and self._process is not None:
            line=self._process.stdout.readline()
            if not line: return
            try: message=decode_message(line)
            except ValueError: continue
            if message.get("kind") == "telemetry":
                try: telemetry=self._convert_telemetry(message)
                except (KeyError,TypeError,ValueError): continue
                with self._data_lock: self._telemetry, self._received_at = telemetry, self.clock()

    def _heartbeat_loop(self):
        ticks=0
        while not self._stop.wait(0.1):
            try:
                ticks+=1
                if ticks%2==0:self.send("heartbeat")
                with self._data_lock:desired=self._desired_velocity
                if desired is not None:
                    self._velocity_sequence+=1;self.send("manual_velocity",sequence=self._velocity_sequence,linear_x_mps=desired[0],angular_z_radps=desired[1],valid_for_s=.25)
            except (BrokenPipeError,OSError,RuntimeError): return

    @staticmethod
    def _finite(value, default=None):
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(float(value)): return default
        return float(value)

    def _convert_telemetry(self, value):
        loc=value.get("location") or {}; chassis=value.get("chassis") or {}; cmd=chassis.get("cmd") or {}; odom=chassis.get("odom") or {}; vcu=value.get("vcu_safety") or {}; qr=value.get("detected_qr")
        xy=None if not loc else (self._finite(loc.get("x")),self._finite(loc.get("y")))
        if xy and None in xy: xy=None
        qr_xy=None if not qr else (self._finite(qr.get("x")),self._finite(qr.get("y")))
        if qr_xy and None in qr_xy: qr_xy=None
        timestamp=self.clock()
        location_age=self._finite(loc.get("age_s"));location_received_at=None if location_age is None or location_age<0 else timestamp-location_age
        qr_age=None if not qr else self._finite(qr.get("age_s"));qr_detected_at=None if qr_age is None or qr_age<0 else timestamp-qr_age
        return RobotTelemetry(
            timestamp=timestamp,connected=bool(value.get("connected")),location_xy=xy,theta=self._finite(loc.get("theta")),
            location_score=self._finite(loc.get("score")),location_received_at=location_received_at,qr_initialized=bool(value.get("qr_initialized")),
            chassis_enabled=bool(chassis.get("enabled")),chassis_speed_mps=abs(self._finite(odom.get("vx"),0.0)),
            cmd_speed_mps=abs(self._finite(value.get("cmd_speed_mps"),0.0)),
            chassis_angular_speed_radps=abs(self._finite(odom.get("w"),0.0)),cmd_angular_speed_radps=abs(self._finite(cmd.get("w"),0.0)),
            vcu_safe=not any(bool(vcu.get(k)) for k in ("estop","front_bumper","rear_bumper")),move_state=str(value.get("move_state") or ""),
            detected_qr_id=None if not qr else str(qr.get("code_id")),detected_qr_xy=qr_xy,
            detected_qr_yaw=None if not qr else self._finite(qr.get("yaw")),qr_detected_at=qr_detected_at,
        )

    def send(self, kind, **payload):
        if self._process is None or self._process.poll() is not None: raise RuntimeError("robot bridge is not running")
        data=encode_message(kind,payload)
        with self._write_lock: self._process.stdin.write(data); self._process.stdin.flush()

    def set_manual_velocity(self,linear_x_mps,angular_z_radps):
        linear=float(linear_x_mps);angular=float(angular_z_radps)
        if not math.isfinite(linear) or not math.isfinite(angular) or abs(linear)>.08 or abs(angular)>.12:raise ValueError("manual velocity exceeds limits")
        with self._data_lock:self._desired_velocity=(linear,angular)

    def clear_manual_velocity(self):
        with self._data_lock:self._desired_velocity=None
        self.send("manual_velocity_stop")

    def latest_telemetry(self):
        with self._data_lock: return copy.deepcopy(self._telemetry)

    @property
    def healthy(self):
        with self._data_lock: received=self._received_at
        return self._process is not None and self._process.poll() is None and received is not None and self.clock()-received <= self.config.telemetry_timeout_s

    def stop(self):
        process=self._process
        if process is None: return
        self._stop.set()
        with self._data_lock:self._desired_velocity=None
        try:
            if process.poll() is None:
                try: self.send("shutdown")
                except Exception: pass
                try: process.stdin.close()
                except Exception: pass
                try: process.wait(timeout=2.0)
                except subprocess.TimeoutExpired: process.terminate(); process.wait(timeout=2.0)
        finally:
            for thread in (self._reader,self._heartbeat):
                if thread is not None: thread.join(timeout=1.0)
            self._process=None
