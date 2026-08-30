"""Owned strict-SSH transport with a generation-safe reconnect supervisor."""

import copy
from dataclasses import dataclass
import math
from pathlib import Path
import shutil
import subprocess
import threading
import time

try:
    from mid360_bridge_supervisor import (
        BridgeDisconnectReason,BridgeSupervisorSnapshot,BridgeSupervisorState,
        ReconnectBackoff,ReconnectSafetyGate,
    )
    from mid360_robot_bridge_protocol import decode_message,encode_message
    from mid360_robot_control import RobotTelemetry
except ModuleNotFoundError:
    from work.mid360_bridge_supervisor import (
        BridgeDisconnectReason,BridgeSupervisorSnapshot,BridgeSupervisorState,
        ReconnectBackoff,ReconnectSafetyGate,
    )
    from work.mid360_robot_bridge_protocol import decode_message,encode_message
    from work.mid360_robot_control import RobotTelemetry


@dataclass(frozen=True,slots=True)
class SshRobotBridgeConfig:
    host:str
    user:str
    key_path:Path
    known_hosts_path:Path
    host_key_alias:str
    remote_script_path:Path
    heartbeat_s:float=.10
    telemetry_timeout_s:float=5.0
    connect_grace_s:float=6.0
    supervisor_poll_s:float=.10
    backoff_s:tuple[float,...]=(.5,1.0,2.0,5.0)
    safe_samples:int=3
    safe_speed_limit:float=.01

    def __post_init__(self):
        for name in ("key_path","known_hosts_path"):
            path=Path(getattr(self,name))
            if not path.is_file():raise ValueError(f"{name} must name an existing file")
            object.__setattr__(self,name,path)
        if not self.host or not self.user or not self.host_key_alias:raise ValueError("SSH identity fields are required")
        if not isinstance(self.remote_script_path,str) or not self.remote_script_path.startswith("/") or any(c in self.remote_script_path for c in "\r\n\0"):
            raise ValueError("remote_script_path must be an absolute robot path")
        for name in ("heartbeat_s","telemetry_timeout_s","connect_grace_s","supervisor_poll_s","safe_speed_limit"):
            value=getattr(self,name)
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(float(value)) or float(value)<=0:raise ValueError(f"{name} must be positive")
        if tuple(self.backoff_s)!=(.5,1.0,2.0,5.0):raise ValueError("unsupported reconnect backoff")
        if isinstance(self.safe_samples,bool) or not isinstance(self.safe_samples,int) or self.safe_samples<1:raise ValueError("safe_samples must be positive")


class SshRobotBridgeClient:
    def __init__(self,config,*,popen_factory=subprocess.Popen,clock=time.monotonic,ssh_executable=None,backoff_waiter=None):
        self.config=config;self.popen_factory=popen_factory;self.clock=clock
        self.ssh_executable=ssh_executable or shutil.which("ssh") or "ssh"
        self.backoff_waiter=backoff_waiter or (lambda event,delay:event.wait(delay))
        self._stop=threading.Event();self._wake=threading.Event();self._write_lock=threading.Lock();self._data_lock=threading.RLock();self._lifecycle_lock=threading.RLock()
        self._process=None;self._reader=None;self._heartbeat=None;self._supervisor=None
        self._telemetry=None;self._received_at=None;self._desired_velocity=None;self._velocity_sequence=0
        self._state=BridgeSupervisorState.STOPPED;self._generation=0;self._reconnect_count=0;self._ever_online=False
        self._reconnect_generation=False;self._reconnect_disable_sent=False
        self._safe_gate=ReconnectSafetyGate(config.safe_samples,config.safe_speed_limit);self._retry_at=None
        self._backoff=ReconnectBackoff(config.backoff_s)
        self._last_disconnect_reason=None;self._last_connected_at=None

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
        with self._lifecycle_lock:
            if self._supervisor is not None and self._supervisor.is_alive():return self
            self._stop.clear();self._wake.clear();self._backoff.reset();self._state=BridgeSupervisorState.CONNECTING
            self._supervisor=threading.Thread(target=self._supervisor_loop,name="mid360-bridge-supervisor",daemon=True);self._supervisor.start()
        return self

    def _set_state(self,state):
        with self._data_lock:self._state=BridgeSupervisorState(state)

    def _is_current(self,generation,process):
        with self._data_lock:return self._generation==generation and self._process is process

    def _signal_failure(self,generation,process,reason,failure):
        if not self._is_current(generation,process):return
        with self._data_lock:
            if "reason" not in failure:failure["reason"]=BridgeDisconnectReason(reason)
        self._wake.set()

    def _supervisor_loop(self):
        while not self._stop.is_set():
            self._set_state(BridgeSupervisorState.CONNECTING)
            try:process=self.popen_factory(self._command(),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=0)
            except (OSError,subprocess.SubprocessError):
                self._last_disconnect_reason=BridgeDisconnectReason.CONNECT_TIMEOUT
                if self._wait_backoff(self._backoff.next_delay()):break
                continue
            with self._data_lock:
                self._generation+=1;generation=self._generation;self._process=process;self._telemetry=None;self._received_at=None
                self._reconnect_generation=self._ever_online;self._reconnect_disable_sent=False;self._safe_gate.reset()
                self._state=BridgeSupervisorState.WAITING_TELEMETRY;self._retry_at=None
            failure={};self._wake.clear();started_at=self.clock()
            reader=threading.Thread(target=self._read_loop,args=(generation,process,failure),name=f"mid360-bridge-reader-{generation}",daemon=True)
            heartbeat=threading.Thread(target=self._heartbeat_loop,args=(generation,process,failure),name=f"mid360-bridge-heartbeat-{generation}",daemon=True)
            with self._data_lock:self._reader,self._heartbeat=reader,heartbeat
            reader.start();heartbeat.start()
            reason=None
            while not self._stop.is_set():
                if process.poll() is not None:reason=failure.get("reason",BridgeDisconnectReason.PROCESS_EXITED);break
                with self._data_lock:received=self._received_at
                now=self.clock()
                if received is None and now-started_at>self.config.connect_grace_s:reason=BridgeDisconnectReason.CONNECT_TIMEOUT;break
                if received is not None and now-received>self.config.telemetry_timeout_s:reason=BridgeDisconnectReason.TELEMETRY_STALE;break
                self._wake.wait(self.config.supervisor_poll_s);self._wake.clear()
                if "reason" in failure:reason=failure["reason"];break
            application_stop=self._stop.is_set();self._cleanup_generation(generation,process,reader,heartbeat,application_stop)
            if application_stop:break
            with self._data_lock:
                self._last_disconnect_reason=BridgeDisconnectReason(reason or BridgeDisconnectReason.PROCESS_EXITED)
                if self._ever_online:self._reconnect_count+=1
            if self._wait_backoff(self._backoff.next_delay()):break
        with self._data_lock:self._state=BridgeSupervisorState.STOPPED;self._retry_at=None;self._desired_velocity=None

    def _wait_backoff(self,delay):
        with self._data_lock:self._state=BridgeSupervisorState.BACKOFF;self._retry_at=self.clock()+delay
        return bool(self.backoff_waiter(self._stop,delay))

    def _cleanup_generation(self,generation,process,reader,heartbeat,application_stop):
        with self._data_lock:self._desired_velocity=None
        if process.poll() is None:
            try:self._send_generation(generation,process,"shutdown")
            except Exception:pass
            try:process.stdin.close()
            except Exception:pass
            try:process.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                process.terminate()
                try:process.wait(timeout=2.0)
                except subprocess.TimeoutExpired:pass
        for thread in (reader,heartbeat):thread.join(timeout=1.0)
        with self._data_lock:
            if self._generation==generation and self._process is process:
                self._process=None;self._reader=None;self._heartbeat=None;self._telemetry=None;self._received_at=None
                if application_stop:self._last_disconnect_reason=BridgeDisconnectReason.APPLICATION_STOP

    def _read_loop(self,generation,process,failure):
        while not self._stop.is_set() and self._is_current(generation,process):
            try:line=process.stdout.readline()
            except (OSError,ValueError):self._signal_failure(generation,process,BridgeDisconnectReason.PROTOCOL_EOF,failure);return
            if not line:
                self._signal_failure(generation,process,BridgeDisconnectReason.PROTOCOL_EOF,failure);return
            try:message=decode_message(line)
            except ValueError:continue
            if message.get("kind")!="telemetry":continue
            try:telemetry=self._convert_telemetry(message)
            except (KeyError,TypeError,ValueError):continue
            if not self._is_current(generation,process):return
            now=self.clock()
            with self._data_lock:
                self._telemetry,self._received_at=telemetry,now
                if self._state is BridgeSupervisorState.WAITING_TELEMETRY:
                    if self._reconnect_generation:self._state=BridgeSupervisorState.WAITING_SAFE_TELEMETRY
                    elif telemetry.connected:
                        self._state=BridgeSupervisorState.ONLINE;self._ever_online=True;self._last_connected_at=now;self._backoff.reset()
                if self._state is BridgeSupervisorState.WAITING_SAFE_TELEMETRY:
                    safe=self._safe_gate.observe(telemetry)
                    if not safe:
                        speeds=(telemetry.cmd_speed_mps,telemetry.chassis_speed_mps,telemetry.cmd_angular_speed_radps,telemetry.chassis_angular_speed_radps)
                        moving=any(value is None or abs(value)>self.config.safe_speed_limit for value in speeds)
                        if (telemetry.chassis_enabled or moving) and not self._reconnect_disable_sent:
                            try:self._send_generation(generation,process,"manual_velocity_stop")
                            except (BrokenPipeError,OSError,RuntimeError):pass
                            try:self._send_generation(generation,process,"disable")
                            except (BrokenPipeError,OSError,RuntimeError):pass
                            self._reconnect_disable_sent=True
                    if safe:
                        self._state=BridgeSupervisorState.ONLINE;self._last_connected_at=now;self._backoff.reset()
            self._wake.set()

    def _heartbeat_loop(self,generation,process,failure):
        while not self._stop.wait(self.config.heartbeat_s):
            if not self._is_current(generation,process):return
            try:
                self._send_generation(generation,process,"heartbeat")
                with self._data_lock:desired=self._desired_velocity
                if desired is not None:
                    with self._data_lock:self._velocity_sequence+=1;sequence=self._velocity_sequence
                    self._send_generation(generation,process,"manual_velocity",sequence=sequence,linear_x_mps=desired[0],angular_z_radps=desired[1],valid_for_s=1.0)
            except (BrokenPipeError,OSError,RuntimeError,ValueError):
                self._signal_failure(generation,process,BridgeDisconnectReason.PIPE_BROKEN,failure);return

    @staticmethod
    def _finite(value,default=None):
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(float(value)):return default
        return float(value)

    def _convert_telemetry(self,value):
        loc=value.get("location") or {};chassis=value.get("chassis") or {};cmd=chassis.get("cmd") or {};odom=chassis.get("odom") or {};vcu=value.get("vcu_safety") or {};qr=value.get("detected_qr");watchdog=value.get("manual_watchdog") or {}
        xy=None if not loc else (self._finite(loc.get("x")),self._finite(loc.get("y")))
        if xy and None in xy:xy=None
        qr_xy=None if not qr else (self._finite(qr.get("x")),self._finite(qr.get("y")))
        if qr_xy and None in qr_xy:qr_xy=None
        timestamp=self.clock();location_age=self._finite(loc.get("age_s"));location_received_at=None if location_age is None or location_age<0 else timestamp-location_age
        qr_age=None if not qr else self._finite(qr.get("age_s"));qr_detected_at=None if qr_age is None or qr_age<0 else timestamp-qr_age
        expiry_count=max(0,int(self._finite(watchdog.get("expiry_count"),0.0)));max_gap=self._finite(watchdog.get("max_gap_s"));last_expiry_gap=self._finite(watchdog.get("last_expiry_gap_s"))
        bottom_cmd_speed=self._finite(cmd.get("vx"),self._finite(value.get("cmd_speed_mps"),0.0));odom_yaw_deg=self._finite(odom.get("yaw_deg"));odom_yaw_rad=None if odom_yaw_deg is None else math.radians(odom_yaw_deg)
        return RobotTelemetry(timestamp=timestamp,connected=bool(value.get("connected")),location_xy=xy,theta=self._finite(loc.get("theta")),location_score=self._finite(loc.get("score")),location_received_at=location_received_at,qr_initialized=bool(value.get("qr_initialized")),chassis_enabled=bool(chassis.get("enabled")),chassis_speed_mps=abs(self._finite(odom.get("vx"),0.0)),cmd_speed_mps=abs(bottom_cmd_speed),chassis_angular_speed_radps=abs(self._finite(odom.get("w"),0.0)),cmd_angular_speed_radps=abs(self._finite(cmd.get("w"),0.0)),vcu_safe=not any(bool(vcu.get(k)) for k in ("estop","front_bumper","rear_bumper")),move_state=str(value.get("move_state") or ""),detected_qr_id=None if not qr else str(qr.get("code_id")),detected_qr_xy=qr_xy,detected_qr_yaw=None if not qr else self._finite(qr.get("yaw")),qr_detected_at=qr_detected_at,manual_velocity_expiry_count=expiry_count,manual_velocity_max_gap_s=max_gap,manual_velocity_last_expiry_gap_s=last_expiry_gap,chassis_odom_yaw_rad=odom_yaw_rad)

    def _send_generation(self,generation,process,kind,**payload):
        if not self._is_current(generation,process) or process.poll() is not None:raise RuntimeError("robot bridge generation is not running")
        data=encode_message(kind,payload)
        with self._write_lock:process.stdin.write(data);process.stdin.flush()

    def send(self,kind,**payload):
        with self._data_lock:generation,process,state=self._generation,self._process,self._state
        if process is None:raise RuntimeError("robot bridge is not running")
        if state is not BridgeSupervisorState.ONLINE and kind not in {"manual_velocity_stop","disable","shutdown"}:raise RuntimeError("robot bridge is not safely online")
        self._send_generation(generation,process,kind,**payload)

    def set_manual_velocity(self,linear_x_mps,angular_z_radps):
        linear=float(linear_x_mps);angular=float(angular_z_radps)
        if not math.isfinite(linear) or not math.isfinite(angular) or abs(linear)>.08 or abs(angular)>.12:raise ValueError("manual velocity exceeds limits")
        with self._data_lock:
            fresh=self._received_at is not None and self.clock()-self._received_at<=self.config.telemetry_timeout_s
            if self._state is not BridgeSupervisorState.ONLINE or not fresh:raise RuntimeError("robot bridge is not safely online")
            self._desired_velocity=(linear,angular)

    def clear_manual_velocity(self):
        with self._data_lock:self._desired_velocity=None
        self.send("manual_velocity_stop")

    def latest_telemetry(self):
        with self._data_lock:return copy.deepcopy(self._telemetry)

    @property
    def healthy(self):
        with self._data_lock:received,state,process=self._received_at,self._state,self._process
        return state is BridgeSupervisorState.ONLINE and process is not None and process.poll() is None and received is not None and self.clock()-received<=self.config.telemetry_timeout_s

    def supervisor_snapshot(self):
        now=self.clock()
        with self._data_lock:
            retry=0.0 if self._retry_at is None else max(0.0,self._retry_at-now)
            age=None if self._received_at is None else max(0.0,now-self._received_at)
            return BridgeSupervisorSnapshot(self._state,self._generation,self._reconnect_count,self._safe_gate.consecutive_safe_samples,retry,self._last_disconnect_reason,self._last_connected_at,age)

    def stop(self):
        with self._lifecycle_lock:
            supervisor=self._supervisor
            if supervisor is None:
                self._set_state(BridgeSupervisorState.STOPPED);return
            self._stop.set();self._wake.set()
        supervisor.join(timeout=6.0)
        with self._lifecycle_lock:
            self._supervisor=None
        with self._data_lock:self._state=BridgeSupervisorState.STOPPED;self._desired_velocity=None;self._retry_at=None
