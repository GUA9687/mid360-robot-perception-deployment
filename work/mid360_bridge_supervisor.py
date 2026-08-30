"""Pure reconnect policy contracts for the owned robot SSH bridge."""

from dataclasses import dataclass
from enum import StrEnum
import math


class BridgeSupervisorState(StrEnum):
    STOPPED="STOPPED"
    CONNECTING="CONNECTING"
    WAITING_TELEMETRY="WAITING_TELEMETRY"
    WAITING_SAFE_TELEMETRY="WAITING_SAFE_TELEMETRY"
    ONLINE="ONLINE"
    BACKOFF="BACKOFF"


class BridgeDisconnectReason(StrEnum):
    PROCESS_EXITED="PROCESS_EXITED"
    PIPE_BROKEN="PIPE_BROKEN"
    TELEMETRY_STALE="TELEMETRY_STALE"
    CONNECT_TIMEOUT="CONNECT_TIMEOUT"
    PROTOCOL_EOF="PROTOCOL_EOF"
    APPLICATION_STOP="APPLICATION_STOP"


def _nonnegative_number(value,name,*,allow_none=False):
    if allow_none and value is None:return None
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(float(value)) or float(value)<0:
        raise ValueError(f"{name} must be a finite non-negative number")
    return float(value)


def _nonnegative_integer(value,name):
    if isinstance(value,bool) or not isinstance(value,int) or value<0:
        raise ValueError(f"{name} must be a non-negative integer")
    return value


@dataclass(frozen=True,slots=True)
class BridgeSupervisorSnapshot:
    state:BridgeSupervisorState
    generation:int
    reconnect_count:int
    consecutive_safe_samples:int
    retry_in_s:float
    last_disconnect_reason:BridgeDisconnectReason|None
    last_connected_at:float|None
    last_telemetry_age_s:float|None

    def __post_init__(self):
        if not isinstance(self.state,BridgeSupervisorState):raise ValueError("state must be BridgeSupervisorState")
        for name in ("generation","reconnect_count","consecutive_safe_samples"):
            object.__setattr__(self,name,_nonnegative_integer(getattr(self,name),name))
        object.__setattr__(self,"retry_in_s",_nonnegative_number(self.retry_in_s,"retry_in_s"))
        for name in ("last_connected_at","last_telemetry_age_s"):
            object.__setattr__(self,name,_nonnegative_number(getattr(self,name),name,allow_none=True))
        if self.last_disconnect_reason is not None and not isinstance(self.last_disconnect_reason,BridgeDisconnectReason):
            raise ValueError("last_disconnect_reason must be BridgeDisconnectReason or None")

    def to_dict(self):
        return {
            "state":self.state.value,"generation":self.generation,
            "reconnect_count":self.reconnect_count,
            "consecutive_safe_samples":self.consecutive_safe_samples,
            "retry_in_s":self.retry_in_s,
            "last_disconnect_reason":None if self.last_disconnect_reason is None else self.last_disconnect_reason.value,
            "last_connected_at":self.last_connected_at,
            "last_telemetry_age_s":self.last_telemetry_age_s,
        }


class ReconnectBackoff:
    def __init__(self,delays=(.5,1.0,2.0,5.0)):
        if tuple(delays)!=(.5,1.0,2.0,5.0):raise ValueError("unsupported reconnect backoff")
        self.delays=tuple(float(value) for value in delays);self.index=0
    def next_delay(self):
        value=self.delays[min(self.index,len(self.delays)-1)];self.index+=1;return value
    def reset(self):self.index=0


class ReconnectSafetyGate:
    def __init__(self,required_samples=3,speed_limit=.01):
        if isinstance(required_samples,bool) or not isinstance(required_samples,int) or required_samples<1:raise ValueError("required_samples must be positive")
        if isinstance(speed_limit,bool) or not isinstance(speed_limit,(int,float)) or not math.isfinite(float(speed_limit)) or float(speed_limit)<0:raise ValueError("speed_limit must be finite and non-negative")
        self.required_samples=required_samples;self.speed_limit=float(speed_limit);self.consecutive_safe_samples=0
    def reset(self):self.consecutive_safe_samples=0
    def observe(self,telemetry):
        speeds=(telemetry.cmd_speed_mps,telemetry.chassis_speed_mps,telemetry.cmd_angular_speed_radps,telemetry.chassis_angular_speed_radps)
        numeric=all(not isinstance(value,bool) and isinstance(value,(int,float)) and math.isfinite(float(value)) for value in speeds)
        safe=bool(telemetry.connected and not telemetry.chassis_enabled and telemetry.vcu_safe and numeric and max(abs(float(value)) for value in speeds)<=self.speed_limit)
        if not safe:self.reset();return False
        self.consecutive_safe_samples+=1
        return self.consecutive_safe_samples>=self.required_samples
