"""Pure single-robot recovery, QR handoff, and bottom-stop coordination."""

from collections import deque
from dataclasses import dataclass
from enum import StrEnum
import math
import threading

try:
    from mid360_qr_targets import get_qr_target
    from mid360_external_guidance import GuidanceInput
    from mid360_qr_quality import QrQualityEvaluator,QrQualitySample,QrQualityConfig
    from mid360_qr_search import QrSearchController,QrSearchInput,QrSearchConfig
except ModuleNotFoundError:
    from work.mid360_qr_targets import get_qr_target
    from work.mid360_external_guidance import GuidanceInput
    from work.mid360_qr_quality import QrQualityEvaluator,QrQualitySample,QrQualityConfig
    from work.mid360_qr_search import QrSearchController,QrSearchInput,QrSearchConfig


class RobotControlState(StrEnum):
    DISCONNECTED = "DISCONNECTED"
    READY = "READY"
    EXTERNAL_GUIDANCE = "EXTERNAL_GUIDANCE"
    EXTERNAL_TURN = "EXTERNAL_TURN"
    EXTERNAL_APPROACH = "EXTERNAL_APPROACH"
    QR_CREEP = "QR_CREEP"
    QR_ACQUIRE = "QR_ACQUIRE"
    FINAL_ALIGN = "FINAL_ALIGN"
    QR_SCORE_VERIFY="QR_SCORE_VERIFY"
    QR_LONGITUDINAL_SEARCH="QR_LONGITUDINAL_SEARCH"
    QR_LONGITUDINAL_RETURN="QR_LONGITUDINAL_RETURN"
    QR_LATERAL_EVIDENCE="QR_LATERAL_EVIDENCE"
    QR_LATERAL_TURN_OUT="QR_LATERAL_TURN_OUT"
    QR_LATERAL_MOVE="QR_LATERAL_MOVE"
    QR_LATERAL_TURN_BACK="QR_LATERAL_TURN_BACK"
    QR_SCORE_HOLD="QR_SCORE_HOLD"
    QR_RETURN_TURN_OUT="QR_RETURN_TURN_OUT"
    QR_RETURN_LATERAL_MOVE="QR_RETURN_LATERAL_MOVE"
    QR_RETURN_TURN_BACK="QR_RETURN_TURN_BACK"
    QR_RETURN_LONGITUDINAL="QR_RETURN_LONGITUDINAL"
    QR_FINE_NAV = "QR_FINE_NAV"
    ARRIVED = "ARRIVED"
    STOPPING = "STOPPING"
    STOPPED_DISABLED = "STOPPED_DISABLED"
    STOP_FAILED = "STOP_FAILED"
    FAILED = "FAILED"


class StopReason(StrEnum):
    MANUAL = "MANUAL"
    GEOFENCE_ALARM = "GEOFENCE_ALARM"
    TRACKING_LOST = "TRACKING_LOST"
    QR_LIDAR_CONFLICT = "QR_LIDAR_CONFLICT"
    BRIDGE_TIMEOUT = "BRIDGE_TIMEOUT"
    NAVIGATION_FAILED = "NAVIGATION_FAILED"


@dataclass(frozen=True, slots=True)
class RobotTelemetry:
    timestamp: float
    connected: bool
    location_xy: tuple[float, float] | None
    theta: float | None
    location_score: float | None
    location_received_at: float | None
    qr_initialized: bool
    chassis_enabled: bool
    chassis_speed_mps: float | None
    cmd_speed_mps: float | None
    chassis_angular_speed_radps: float | None
    cmd_angular_speed_radps: float | None
    vcu_safe: bool
    move_state: str
    detected_qr_id: str | None = None
    detected_qr_xy: tuple[float, float] | None = None
    detected_qr_yaw: float | None = None
    qr_detected_at: float | None = None
    manual_velocity_expiry_count: int = 0
    manual_velocity_max_gap_s: float | None = None
    manual_velocity_last_expiry_gap_s: float | None = None
    chassis_odom_yaw_rad: float | None = None

    @classmethod
    def ready(cls, *, timestamp, xy, theta, location_score, chassis_enabled):
        return cls(
            timestamp=float(timestamp),connected=True,location_xy=tuple(map(float,xy)),theta=float(theta),
            location_score=float(location_score),location_received_at=float(timestamp),qr_initialized=True,chassis_enabled=bool(chassis_enabled),
            chassis_speed_mps=0.0,cmd_speed_mps=0.0,chassis_angular_speed_radps=0.0,cmd_angular_speed_radps=0.0,
            vcu_safe=True,move_state="finish",
        )


@dataclass(frozen=True, slots=True)
class MonitoringObservation:
    timestamp: float
    tracking_state: str
    training_xy: tuple[float, float] | None
    speed_mps: float | None
    safety_state: str
    lidar_online: bool
    alarm_active: bool = False
    identity_anchor_level:str="NONE"
    identity_reason:str=""
    candidate_count:int=0


@dataclass(frozen=True, slots=True)
class CommandResult:
    accepted: bool
    error: str | None = None


@dataclass(frozen=True, slots=True)
class RobotControlSnapshot:
    connection: str
    state: str
    selected_target: str | None
    active_target: str | None
    localization_source: str
    location_x_m: float | None
    location_y_m: float | None
    location_yaw_deg: float | None
    location_score: float | None
    location_age_s: float | None
    score_qualified: bool
    qr_age_s: float | None
    qr_fresh: bool
    identity_anchor_level: str
    identity_reason: str
    candidate_count: int
    bridge_supervisor: dict
    chassis_enabled: bool | None
    qr_detected: str | None
    distance_to_target_m: float | None
    last_stop_reason: str | None
    error: str | None
    manual_velocity_expiry_count: int
    manual_velocity_max_gap_s: float | None
    manual_velocity_last_expiry_gap_s: float | None
    can_goto: bool
    can_stop: bool
    can_enable: bool

    def to_dict(self):
        return {name: getattr(self, name) for name in self.__dataclass_fields__}


class RobotRecoveryCoordinator:
    ENABLE_ACK_GRACE_S = 1.0
    LATE_ENABLE_ACK_S = 5.0
    TELEMETRY_TIMEOUT_S = 0.75
    TELEMETRY_FUTURE_S = 0.05
    """Thread-safe policy engine; the injected bridge owns all I/O."""

    DIRECT = {RobotControlState.EXTERNAL_TURN,RobotControlState.EXTERNAL_APPROACH,RobotControlState.QR_CREEP,RobotControlState.QR_ACQUIRE,RobotControlState.FINAL_ALIGN,RobotControlState.QR_SCORE_VERIFY,RobotControlState.QR_LONGITUDINAL_SEARCH,RobotControlState.QR_LONGITUDINAL_RETURN,RobotControlState.QR_LATERAL_EVIDENCE,RobotControlState.QR_LATERAL_TURN_OUT,RobotControlState.QR_LATERAL_MOVE,RobotControlState.QR_LATERAL_TURN_BACK,RobotControlState.QR_SCORE_HOLD,RobotControlState.QR_RETURN_TURN_OUT,RobotControlState.QR_RETURN_LATERAL_MOVE,RobotControlState.QR_RETURN_TURN_BACK,RobotControlState.QR_RETURN_LONGITUDINAL}
    ACTIVE = {RobotControlState.EXTERNAL_GUIDANCE, RobotControlState.QR_FINE_NAV}|DIRECT

    def __init__(self, bridge, effective_contains, config=None, guidance_controller=None,qr_quality_config=None,qr_search_config=None):
        self.bridge = bridge
        self.effective_contains = effective_contains
        self._lock = threading.RLock()
        self._state = RobotControlState.READY
        self._observation = None
        self._tracking_since = None
        self._uncertain_since = None
        self._active_target = None
        self._selected_target = None
        self._last_stop_reason = None
        self._error = None
        self._last_external_at = -math.inf
        self._qr_evidence = deque(maxlen=4)
        self._goal_at = None
        self._arrive_since = None
        self._enable_requested_at = None
        self._guidance_start_xy = None
        self._navigation_active_seen = False
        self._guidance_map_yaw_anchor=None;self._guidance_odom_yaw_anchor=None
        self.guidance_controller=guidance_controller;self._velocity_sequence=0
        if (qr_quality_config is None)!=(qr_search_config is None):raise ValueError("QR quality and search configs must be provided together")
        if qr_quality_config is not None and not isinstance(qr_quality_config,QrQualityConfig):
            try:qr_quality_config=QrQualityConfig(**{name:getattr(qr_quality_config,name) for name in QrQualityConfig.__dataclass_fields__})
            except (AttributeError,TypeError,ValueError) as error:raise ValueError("qr_quality_config must be QrQualityConfig-compatible") from error
        if qr_search_config is not None and not isinstance(qr_search_config,QrSearchConfig):
            try:qr_search_config=QrSearchConfig(**{name:getattr(qr_search_config,name) for name in QrSearchConfig.__dataclass_fields__});qr_search_config._validate()
            except (AttributeError,TypeError,ValueError) as error:raise ValueError("qr_search_config must be QrSearchConfig-compatible") from error
        self.qr_quality_config=qr_quality_config;self.qr_search_config=qr_search_config;self._qr_quality=None;self._qr_search=None;self._last_search_state=None

    def request_goto(self, code_id, *, now):
        target = get_qr_target(code_id)
        now = float(now)
        with self._lock:
            telemetry = self.bridge.latest_telemetry()
            self._selected_target = code_id
            error = self._goto_error(telemetry, target, now)
            if error:
                self._error = error
                return CommandResult(False, error)
            self._active_target = code_id
            self._guidance_start_xy = tuple(self._observation.training_xy)
            self._goal_at = now
            self._navigation_active_seen = False
            self._guidance_map_yaw_anchor=telemetry.theta;self._guidance_odom_yaw_anchor=telemetry.chassis_odom_yaw_rad
            self._arrive_since = None
            self._error = None
            self._qr_evidence.clear()
            self._qr_quality=None;self._qr_search=None;self._last_search_state=None
            external_xy = self._observation.training_xy
            if self.guidance_controller is not None:
                self._state=RobotControlState.EXTERNAL_TURN
                return CommandResult(True)
            if math.dist(external_xy, telemetry.location_xy) > 0.5:
                self.bridge.send(
                    "region_reloc", x=external_xy[0], y=external_xy[1],
                    theta=telemetry.theta,
                )
            self.bridge.send(
                "goto", code_id=code_id,
                pose=[target.x_m, target.y_m, target.yaw_rad],
            )
            self._state = RobotControlState.EXTERNAL_GUIDANCE
            return CommandResult(True)

    def _goto_error(self, telemetry, target, now):
        if self._state in self.ACTIVE or self._state is RobotControlState.STOPPING:
            return "NAVIGATION_ALREADY_ACTIVE"
        if not self._bridge_telemetry_fresh(telemetry,now):
            return "ROBOT_DISCONNECTED"
        if not telemetry.qr_initialized:
            return "COLD_START_UNSUPPORTED"
        if not telemetry.vcu_safe or not telemetry.chassis_enabled:
            return "CHASSIS_NOT_READY"
        if self._observation is None or not self._observation.lidar_online:
            return "LIDAR_OFFLINE"
        if self._observation.safety_state == "ALARM" or self._observation.alarm_active:
            return "GEOFENCE_ALARM"
        if self._observation.tracking_state != "TRACKING" or self._tracking_since is None or now - self._tracking_since < 0.5:
            return "TRACKING_NOT_STABLE"
        if self._observation.training_xy is None or telemetry.location_xy is None or telemetry.theta is None:
            return "LOCATION_UNAVAILABLE"
        if not self.effective_contains((target.x_m, target.y_m)):
            return "TARGET_OUTSIDE_GEOFENCE"
        return None

    def _bridge_supervisor_online(self):
        source=getattr(self.bridge,"supervisor_snapshot",None)
        if source is None:return True
        return str(source().state)=="ONLINE"

    def _bridge_telemetry_fresh(self,telemetry,reference_time):
        if not self._bridge_supervisor_online() or telemetry is None or not telemetry.connected or reference_time is None:return False
        transport_healthy=getattr(self.bridge,"healthy",None)
        if isinstance(transport_healthy,bool):return transport_healthy
        return -self.TELEMETRY_FUTURE_S<=float(reference_time)-telemetry.timestamp<=self.TELEMETRY_TIMEOUT_S

    def request_stop(self, reason, *, now):
        reason = StopReason(reason)
        with self._lock:
            if self._state in (RobotControlState.STOPPING, RobotControlState.STOPPED_DISABLED):
                return CommandResult(True)
            if self.guidance_controller is not None and self._state in self.DIRECT:
                if hasattr(self.bridge,"clear_manual_velocity"):self.bridge.clear_manual_velocity()
                else:self.bridge.send("manual_velocity_stop")
            elif self._state not in {RobotControlState.READY,RobotControlState.ARRIVED}:self.bridge.send("stop_navigation")
            self.bridge.send("disable")
            self._state = RobotControlState.STOPPING
            self._last_stop_reason = reason.value
            self._error = reason.value if reason in (StopReason.QR_LIDAR_CONFLICT,) else None
            return CommandResult(True)

    def request_enable(self, *, now):
        with self._lock:
            telemetry = self.bridge.latest_telemetry()
            if self._state is not RobotControlState.STOPPED_DISABLED:
                return CommandResult(False, "NOT_STOPPED_DISABLED")
            if self._observation and (self._observation.safety_state == "ALARM" or self._observation.alarm_active):
                return CommandResult(False, "GEOFENCE_ALARM")
            if not self._bridge_telemetry_fresh(telemetry,float(now)) or not telemetry.vcu_safe or abs(telemetry.cmd_speed_mps or 0.0) > 0.01:
                return CommandResult(False, "ENABLE_PRECHECK_FAILED")
            self.bridge.send("enable")
            self._state = RobotControlState.READY
            self._enable_requested_at = float(now)
            return CommandResult(True)

    def observe(self, observation):
        if not isinstance(observation, MonitoringObservation):
            raise TypeError("observation must be MonitoringObservation")
        with self._lock:
            if self._observation is not None and observation.timestamp < self._observation.timestamp:
                raise ValueError("observation timestamp regressed")
            self._observation = observation
            if observation.tracking_state == "TRACKING" and observation.lidar_online and observation.training_xy is not None:
                if self._tracking_since is None:
                    self._tracking_since = observation.timestamp
                self._uncertain_since = None
            else:
                self._tracking_since = None
                if self._uncertain_since is None:
                    self._uncertain_since = observation.timestamp

            if observation.safety_state == "ALARM" and self._state in self.ACTIVE:
                self.request_stop(StopReason.GEOFENCE_ALARM, now=observation.timestamp)
                return self.snapshot()
            telemetry = self.bridge.latest_telemetry()
            supervisor_online=self._bridge_supervisor_online()
            telemetry_fresh=self._bridge_telemetry_fresh(telemetry,observation.timestamp)
            if self._state in self.ACTIVE and not telemetry_fresh:
                try:
                    if self._state in self.DIRECT:
                        if hasattr(self.bridge,"clear_manual_velocity"):self.bridge.clear_manual_velocity()
                        else:self.bridge.send("manual_velocity_stop")
                    else:self.bridge.send("stop_navigation")
                except (BrokenPipeError,OSError,RuntimeError):
                    pass
                try:self.bridge.send("disable")
                except (BrokenPipeError,OSError,RuntimeError):pass
                self._state=RobotControlState.STOP_FAILED;self._error=StopReason.BRIDGE_TIMEOUT.value;self._last_stop_reason=StopReason.BRIDGE_TIMEOUT.value
                return self.snapshot()
            if self._state is RobotControlState.STOP_FAILED and self._error==StopReason.BRIDGE_TIMEOUT.value and telemetry_fresh and supervisor_online:
                stopped=not telemetry.chassis_enabled and max(abs(telemetry.chassis_speed_mps or 0.0),abs(telemetry.cmd_speed_mps or 0.0),abs(telemetry.chassis_angular_speed_radps or 0.0),abs(telemetry.cmd_angular_speed_radps or 0.0))<=0.01
                if stopped:
                    self._state=RobotControlState.STOPPED_DISABLED;self._error=None;self._enable_requested_at=None
            if telemetry is not None and telemetry.chassis_enabled:
                late_enable_ack=(self._state is RobotControlState.STOPPED_DISABLED and self._enable_requested_at is not None and observation.timestamp-self._enable_requested_at<=self.LATE_ENABLE_ACK_S)
                if late_enable_ack:self._state=RobotControlState.READY
                if self._state in {RobotControlState.READY,RobotControlState.ARRIVED}:self._enable_requested_at=None
            elif telemetry is not None and not telemetry.chassis_enabled and self._state in {RobotControlState.READY,RobotControlState.ARRIVED}:
                enable_ack_pending = (
                    self._state is RobotControlState.READY
                    and self._enable_requested_at is not None
                    and observation.timestamp - self._enable_requested_at <= self.ENABLE_ACK_GRACE_S
                )
                if not enable_ack_pending:
                    self._state=RobotControlState.STOPPED_DISABLED
            if telemetry is not None and not telemetry.chassis_enabled and self._state is RobotControlState.STOPPED_DISABLED and self._enable_requested_at is not None and observation.timestamp-self._enable_requested_at>self.LATE_ENABLE_ACK_S:
                self._enable_requested_at=None
            if self._state in {RobotControlState.EXTERNAL_GUIDANCE,RobotControlState.QR_FINE_NAV} and telemetry is not None:
                move_state = telemetry.move_state.strip().lower()
                if move_state in {"moving", "rotate", "back", "middle", "run"}:
                    self._navigation_active_seen = True
                if move_state in {"failed", "failure"} or (
                    not self._navigation_active_seen
                    and self._goal_at is not None
                    and observation.timestamp - self._goal_at >= 5.0
                ):
                    self.request_stop(StopReason.NAVIGATION_FAILED, now=observation.timestamp)
                    return self.snapshot()
            if self._state is RobotControlState.EXTERNAL_GUIDANCE:
                self._observe_guidance(observation)
            if self._state in self.DIRECT:
                self._observe_direct(observation)
            if self._state is RobotControlState.QR_FINE_NAV:
                self._observe_arrival(observation)
            if self._state is RobotControlState.STOPPING:
                telemetry = self.bridge.latest_telemetry()
                if telemetry and not telemetry.chassis_enabled and max(abs(telemetry.chassis_speed_mps or 0.0),abs(telemetry.cmd_speed_mps or 0.0),abs(telemetry.chassis_angular_speed_radps or 0.0),abs(telemetry.cmd_angular_speed_radps or 0.0)) <= 0.01:
                    self._state = RobotControlState.STOPPED_DISABLED
            return self.snapshot()

    def _observe_guidance(self, observation):
        if observation.tracking_state != "TRACKING" or not observation.lidar_online or observation.training_xy is None:
            if self._uncertain_since is not None and observation.timestamp - self._uncertain_since >= 0.5:
                self.request_stop(StopReason.TRACKING_LOST, now=observation.timestamp)
            return
        telemetry = self.bridge.latest_telemetry()
        if telemetry and observation.training_xy is not None and observation.timestamp - self._last_external_at >= 0.2:
            self.bridge.send(
                "external_pose", x=observation.training_xy[0], y=observation.training_xy[1],
                theta=telemetry.theta, score=0.95,
            )
            self._last_external_at = observation.timestamp
        self._observe_qr(telemetry, observation)

    def _observe_direct(self,observation):
        telemetry=self.bridge.latest_telemetry();target=get_qr_target(self._active_target)
        if telemetry is None or not telemetry.chassis_enabled:
            if hasattr(self.bridge,"clear_manual_velocity"):self.bridge.clear_manual_velocity()
            else:self.bridge.send("manual_velocity_stop")
            self._state=RobotControlState.STOPPED_DISABLED;self._error="CHASSIS_DISABLED";self._last_stop_reason="CHASSIS_DISABLED";return
        if observation.training_xy is None:
            if hasattr(self.bridge,"clear_manual_velocity"):self.bridge.clear_manual_velocity()
            else:self.bridge.send("manual_velocity_stop")
            if self._uncertain_since is not None and observation.timestamp-self._uncertain_since>=.5:self.request_stop(StopReason.TRACKING_LOST,now=observation.timestamp)
            return
        qr_fresh=bool(telemetry and telemetry.detected_qr_id==self._active_target and telemetry.qr_detected_at is not None and observation.timestamp-telemetry.qr_detected_at<=1.0)
        qr_xy=None if telemetry.detected_qr_xy is None else tuple(telemetry.detected_qr_xy)
        if qr_fresh and qr_xy is not None and math.dist(qr_xy,tuple(observation.training_xy))>.30:
            self.request_stop(StopReason.QR_LIDAR_CONFLICT,now=observation.timestamp);return
        qr_confirmed=bool(qr_fresh and qr_xy is not None and math.dist(qr_xy,(target.x_m,target.y_m))<=self.guidance_controller.config.final_distance_m)
        if qr_confirmed and self.qr_search_config is not None:
            self._observe_score_search(observation,telemetry,target,qr_fresh);return
        chassis_speed=math.inf if telemetry.chassis_speed_mps is None or telemetry.cmd_speed_mps is None else max(abs(telemetry.chassis_speed_mps),abs(telemetry.cmd_speed_mps))
        chassis_angular_speed=math.inf if telemetry.chassis_angular_speed_radps is None or telemetry.cmd_angular_speed_radps is None else max(abs(telemetry.chassis_angular_speed_radps),abs(telemetry.cmd_angular_speed_radps))
        guidance_theta=self._guidance_theta(telemetry)
        decision=self.guidance_controller.step(GuidanceInput(observation.timestamp,tuple(observation.training_xy),guidance_theta,(target.x_m,target.y_m),target.yaw_rad,qr_fresh,qr_confirmed,chassis_speed,chassis_angular_speed,0.0,self.effective_contains(tuple(observation.training_xy))))
        if decision.stop_reason:
            if hasattr(self.bridge,"clear_manual_velocity"):self.bridge.clear_manual_velocity()
            else:self.bridge.send("manual_velocity_stop")
            self.bridge.send("disable");self._state=RobotControlState.STOPPING;self._error=decision.stop_reason;self._last_stop_reason=decision.stop_reason;return
        self._state=RobotControlState(decision.state)
        if decision.arrived:
            for _ in range(5):
                if hasattr(self.bridge,"clear_manual_velocity"):self.bridge.clear_manual_velocity()
                else:self.bridge.send("manual_velocity_stop")
            return
        if hasattr(self.bridge,"set_manual_velocity"):self.bridge.set_manual_velocity(decision.linear_x_mps,decision.angular_z_radps)
        else:
            self._velocity_sequence+=1;self.bridge.send("manual_velocity",sequence=self._velocity_sequence,linear_x_mps=decision.linear_x_mps,angular_z_radps=decision.angular_z_radps,valid_for_s=.25)

    def _observe_score_search(self,observation,telemetry,target,qr_fresh):
        guidance_theta=self._guidance_theta(telemetry)
        if self._qr_search is None:
            self._qr_quality=QrQualityEvaluator(self._active_target,self.qr_quality_config);self._qr_search=QrSearchController(self._active_target,self.qr_search_config);self._qr_search.start(observation.timestamp,tuple(observation.training_xy),guidance_theta,(target.x_m,target.y_m));self._last_search_state="QR_SCORE_VERIFY"
        sample=QrQualitySample(observation.timestamp,telemetry.location_score,qr_fresh,telemetry.detected_qr_id,telemetry.cmd_speed_mps,telemetry.chassis_speed_mps,telemetry.cmd_angular_speed_radps,telemetry.chassis_angular_speed_radps)
        quality=self._qr_quality.add(sample)
        search_input=QrSearchInput(observation.timestamp,tuple(observation.training_xy),guidance_theta,quality.state,quality.score_median,qr_fresh,telemetry.detected_qr_id,telemetry.detected_qr_xy,(target.x_m,target.y_m),observation.tracking_state=="TRACKING",self.effective_contains(tuple(observation.training_xy)),observation.safety_state=="ALARM",telemetry.vcu_safe,0.0)
        decision=self._qr_search.step(search_input)
        if decision.linear_y_mps!=0 or (decision.linear_x_mps!=0 and decision.angular_z_radps!=0):
            decision=type(decision)("STOPPING",0.0,0.0,0.0,decision.target_offset_m,decision.best_score,decision.best_offset_m,False,"INVALID_DIFFERENTIAL_DRIVE_PRIMITIVE")
        if decision.stop_reason:
            if hasattr(self.bridge,"clear_manual_velocity"):self.bridge.clear_manual_velocity()
            else:self.bridge.send("manual_velocity_stop")
            self.bridge.send("disable");self._state=RobotControlState.STOPPING;self._error=decision.stop_reason;self._last_stop_reason=decision.stop_reason;return
        if decision.arrived:
            self._state=RobotControlState.ARRIVED
            for _ in range(5):
                if hasattr(self.bridge,"clear_manual_velocity"):self.bridge.clear_manual_velocity()
                else:self.bridge.send("manual_velocity_stop")
            return
        self._state=RobotControlState(decision.state)
        if decision.state=="QR_SCORE_HOLD" and self._last_search_state!="QR_SCORE_HOLD":self._qr_quality=QrQualityEvaluator(self._active_target,self.qr_quality_config)
        self._last_search_state=decision.state
        if hasattr(self.bridge,"set_manual_velocity"):self.bridge.set_manual_velocity(decision.linear_x_mps,decision.angular_z_radps)
        else:
            self._velocity_sequence+=1;self.bridge.send("manual_velocity",sequence=self._velocity_sequence,linear_x_mps=decision.linear_x_mps,angular_z_radps=decision.angular_z_radps,valid_for_s=.25)

    def _guidance_theta(self,telemetry):
        if self._guidance_map_yaw_anchor is None or self._guidance_odom_yaw_anchor is None or telemetry.chassis_odom_yaw_rad is None:return telemetry.theta
        delta=math.atan2(math.sin(telemetry.chassis_odom_yaw_rad-self._guidance_odom_yaw_anchor),math.cos(telemetry.chassis_odom_yaw_rad-self._guidance_odom_yaw_anchor))
        return math.atan2(math.sin(self._guidance_map_yaw_anchor+delta),math.cos(self._guidance_map_yaw_anchor+delta))

    def _observe_qr(self, telemetry, observation):
        if telemetry is None or telemetry.detected_qr_id is None or telemetry.detected_qr_xy is None or telemetry.qr_detected_at is None:
            return
        try:
            get_qr_target(telemetry.detected_qr_id)
        except (KeyError, TypeError):
            return
        if observation.timestamp - telemetry.qr_detected_at > 1.0:
            return
        if (
            telemetry.detected_qr_id != self._active_target
            and self._guidance_start_xy is not None
            and math.dist(observation.training_xy, self._guidance_start_xy) < 0.30
        ):
            return
        signature = (telemetry.detected_qr_id, telemetry.qr_detected_at)
        if self._qr_evidence and self._qr_evidence[-1][0] == signature:
            return
        discrepancy = math.dist(telemetry.detected_qr_xy, observation.training_xy)
        self._qr_evidence.append((signature, discrepancy))
        recent = [item for item in self._qr_evidence if observation.timestamp - item[0][1] <= 1.0]
        if len(recent) < 2:
            return
        if max(item[1] for item in recent[-2:]) > 0.30:
            self.request_stop(StopReason.QR_LIDAR_CONFLICT, now=observation.timestamp)
            return
        self.bridge.send("stop_external_pose")
        self._state = RobotControlState.QR_FINE_NAV

    def _observe_arrival(self, observation):
        telemetry = self.bridge.latest_telemetry()
        if telemetry is None or self._active_target is None or observation.training_xy is None:
            self._arrive_since = None; return
        target = get_qr_target(self._active_target)
        ready = (
            telemetry.timestamp >= (self._goal_at or math.inf)
            and telemetry.move_state.strip().lower() in {"finish", "finished", "arrived"}
            and math.dist(observation.training_xy, (target.x_m, target.y_m)) <= 0.25
            and abs(telemetry.chassis_speed_mps or 0.0) <= 0.01
            and abs(observation.speed_mps or 0.0) <= 0.01
        )
        if not ready:
            self._arrive_since = None; return
        if self._arrive_since is None: self._arrive_since = observation.timestamp
        if observation.timestamp - self._arrive_since >= 0.5:
            self._state = RobotControlState.ARRIVED

    def snapshot(self):
        telemetry = self.bridge.latest_telemetry()
        distance = None
        if self._active_target and self._observation and self._observation.training_xy:
            target = get_qr_target(self._active_target)
            distance = math.dist(self._observation.training_xy, (target.x_m, target.y_m))
        state = self._state.value
        alarm_active=bool(self._observation and self._observation.alarm_active)
        supervisor_source=getattr(self.bridge,"supervisor_snapshot",None)
        supervisor_snapshot=None if supervisor_source is None else supervisor_source()
        supervisor_state="ONLINE" if supervisor_snapshot is None else str(supervisor_snapshot.state)
        supervisor_dict={"state":supervisor_state,"generation":0,"reconnect_count":0,"consecutive_safe_samples":0,"retry_in_s":0.0,"last_disconnect_reason":None,"last_connected_at":None,"last_telemetry_age_s":None} if supervisor_snapshot is None else supervisor_snapshot.to_dict()
        reference_time=None if telemetry is None else (telemetry.timestamp if self._observation is None else self._observation.timestamp)
        telemetry_fresh=self._bridge_telemetry_fresh(telemetry,reference_time)
        goto_ready=bool(
            telemetry_fresh and telemetry is not None
            and telemetry.qr_initialized and telemetry.chassis_enabled and telemetry.vcu_safe
        )
        location_age=None if telemetry is None or telemetry.location_received_at is None else max(0.0,reference_time-telemetry.location_received_at)
        qr_age=None if telemetry is None or telemetry.qr_detected_at is None else max(0.0,reference_time-telemetry.qr_detected_at)
        location_xy=None if telemetry is None else telemetry.location_xy
        return RobotControlSnapshot(
            connection="ONLINE" if telemetry_fresh else "OFFLINE",
            state=state,
            selected_target=self._selected_target,
            active_target=self._active_target,
            localization_source="MID360_EXTERNAL" if self._state is RobotControlState.EXTERNAL_GUIDANCE else "QR_ODOM_IMU",
            location_x_m=None if location_xy is None else location_xy[0],
            location_y_m=None if location_xy is None else location_xy[1],
            location_yaw_deg=None if telemetry is None or telemetry.theta is None else math.degrees(telemetry.theta),
            location_score=None if telemetry is None else telemetry.location_score,
            location_age_s=location_age,
            score_qualified=bool(telemetry_fresh and telemetry.location_score is not None and telemetry.location_score>=.90),
            qr_age_s=qr_age,
            qr_fresh=bool(telemetry_fresh and qr_age is not None and 0.0<=qr_age<=.30),
            identity_anchor_level="NONE" if self._observation is None else self._observation.identity_anchor_level,
            identity_reason="" if self._observation is None else self._observation.identity_reason,
            candidate_count=0 if self._observation is None else self._observation.candidate_count,
            bridge_supervisor=supervisor_dict,
            chassis_enabled=None if telemetry is None else telemetry.chassis_enabled,
            qr_detected=None if telemetry is None else telemetry.detected_qr_id,
            distance_to_target_m=distance,
            last_stop_reason=self._last_stop_reason,
            error=self._error,
            manual_velocity_expiry_count=0 if telemetry is None else telemetry.manual_velocity_expiry_count,
            manual_velocity_max_gap_s=None if telemetry is None else telemetry.manual_velocity_max_gap_s,
            manual_velocity_last_expiry_gap_s=None if telemetry is None else telemetry.manual_velocity_last_expiry_gap_s,
            can_goto=goto_ready and state in ("READY", "ARRIVED") and not alarm_active,
            can_stop=telemetry_fresh and state not in ("STOPPING", "STOPPED_DISABLED", "STOP_FAILED"),
            can_enable=telemetry_fresh and state == "STOPPED_DISABLED" and not alarm_active,
        )
