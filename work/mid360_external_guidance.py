"""Pure segmented low-speed controller for fixed-LiDAR robot recovery."""

from dataclasses import dataclass
import json,math
from pathlib import Path

def _finite(v,name):
    if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(float(v)):raise ValueError(f"{name} must be finite")
    return float(v)
def _wrap(a):return math.atan2(math.sin(a),math.cos(a))
def _clamp(v,limit):return max(-limit,min(limit,v))

@dataclass(frozen=True,slots=True)
class GuidanceConfig:
    control_hz:float;k_heading:float;k_distance:float;approach_max_mps:float;creep_max_mps:float;minimum_mps:float
    max_angular_radps:float;creep_angular_radps:float;final_angular_radps:float;turn_gate_deg:float;return_turn_deg:float
    creep_distance_m:float;final_distance_m:float;qr_search_distance_m:float;qr_acquire_timeout_s:float;final_yaw_deg:float;arrival_hold_s:float;max_input_age_s:float
    @classmethod
    def from_json(cls,path):
        d=json.loads(Path(path).read_text(encoding="utf-8"));
        if d.pop("schema",None)!="mid360-external-guidance-v1":raise ValueError("unsupported guidance schema")
        value=cls(**{k:_finite(v,k) for k,v in d.items()})
        if not (0<value.creep_max_mps<=value.approach_max_mps<=.08 and 0<value.max_angular_radps<=.12 and 0<value.qr_search_distance_m<value.final_distance_m<value.creep_distance_m and value.minimum_mps<=value.creep_max_mps and 0<value.qr_acquire_timeout_s<=5.0):raise ValueError("invalid guidance limits")
        return value

@dataclass(frozen=True,slots=True)
class GuidanceInput:
    timestamp:float;robot_xy:tuple[float,float];robot_theta:float;target_xy:tuple[float,float];target_yaw:float
    target_qr_fresh:bool;target_qr_confirmed:bool;speed_mps:float;angular_speed_radps:float;data_age_s:float;predicted_inside:bool

@dataclass(frozen=True,slots=True)
class VelocityDecision:
    state:str;linear_x_mps:float;angular_z_radps:float;distance_m:float|None;heading_error_rad:float|None
    arrived:bool=False;stop_reason:str|None=None

class ExternalGuidanceController:
    def __init__(self,config):self.config=config;self._arrival_since=None;self._qr_acquire_since=None
    def _stop(self,reason):self._arrival_since=None;self._qr_acquire_since=None;return VelocityDecision("STOPPING",0.0,0.0,None,None,False,reason)
    def step(self,value):
        try:
            t=_finite(value.timestamp,"timestamp");x,y=map(float,value.robot_xy);tx,ty=map(float,value.target_xy)
            theta=_finite(value.robot_theta,"robot_theta");_finite(value.target_yaw,"target_yaw");speed=_finite(value.speed_mps,"speed_mps");angular_speed=_finite(value.angular_speed_radps,"angular_speed_radps");age=_finite(value.data_age_s,"data_age_s")
            if not all(math.isfinite(v) for v in (x,y,tx,ty)):raise ValueError
        except Exception:return self._stop("INVALID_GUIDANCE_INPUT")
        if age>self.config.max_input_age_s:return self._stop("STALE_GUIDANCE_INPUT")
        if not value.predicted_inside:return self._stop("PREDICTED_GEOFENCE_EXIT")
        dx,dy=tx-x,ty-y;distance=math.hypot(dx,dy);heading=_wrap(math.atan2(dy,dx)-theta)
        if value.target_qr_confirmed:
            self._qr_acquire_since=None
            if not value.target_qr_fresh:return self._stop("INVALID_GUIDANCE_INPUT")
            if abs(speed)>.01 or abs(angular_speed)>.01:
                self._arrival_since=None;return VelocityDecision("FINAL_ALIGN",0.0,0.0,distance,None)
            if self._arrival_since is None:self._arrival_since=t
            arrived=t-self._arrival_since>=self.config.arrival_hold_s
            return VelocityDecision("ARRIVED" if arrived else "FINAL_ALIGN",0.0,0.0,distance,None,arrived)
        if value.target_qr_fresh:self._qr_acquire_since=None
        elif distance<=self.config.qr_search_distance_m and self._qr_acquire_since is None:self._qr_acquire_since=t
        if self._qr_acquire_since is not None and t-self._qr_acquire_since>=self.config.qr_acquire_timeout_s:return self._stop("TARGET_QR_NOT_DETECTED")
        if distance<=self.config.final_distance_m:
            self._arrival_since=None
            if abs(heading)>math.radians(self.config.return_turn_deg):return VelocityDecision("EXTERNAL_TURN",0.0,_clamp(self.config.k_heading*heading,self.config.max_angular_radps),distance,heading)
            state="QR_ACQUIRE" if self._qr_acquire_since is not None else "QR_CREEP"
            return VelocityDecision(state,self.config.minimum_mps,_clamp(self.config.k_heading*heading,self.config.creep_angular_radps),distance,heading)
        self._arrival_since=None
        if abs(heading)>math.radians(self.config.turn_gate_deg):
            return VelocityDecision("EXTERNAL_TURN",0.0,_clamp(self.config.k_heading*heading,self.config.max_angular_radps),distance,heading)
        creep=value.target_qr_fresh or distance<=self.config.creep_distance_m
        maximum=self.config.creep_max_mps if creep else self.config.approach_max_mps
        linear=min(maximum,max(self.config.minimum_mps,self.config.k_distance*(distance-self.config.final_distance_m)))
        angular_limit=self.config.creep_angular_radps if creep else self.config.max_angular_radps
        return VelocityDecision("QR_CREEP" if creep else "EXTERNAL_APPROACH",linear,_clamp(self.config.k_heading*heading,angular_limit),distance,heading)
