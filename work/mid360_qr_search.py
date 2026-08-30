"""Pure differential-drive QR score search with no omnidirectional commands."""

from dataclasses import dataclass
import json,math,statistics
from pathlib import Path


def _finite(value,name):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(float(value)):raise ValueError(f"{name} must be finite")
    return float(value)
def _wrap(value):return math.atan2(math.sin(value),math.cos(value))
def _clamp(value,limit):return max(-limit,min(limit,value))


@dataclass(frozen=True,slots=True)
class QrSearchConfig:
    longitudinal_offsets_m:tuple[float,...];lateral_offsets_m:tuple[float,...];max_linear_mps:float;max_angular_radps:float;max_radius_m:float;xy_tolerance_m:float;yaw_tolerance_deg:float;point_timeout_s:float;longitudinal_timeout_s:float;turn_timeout_s:float;lateral_timeout_s:float;max_input_age_s:float;lateral_min_error_m:float;lateral_dominance_m:float;lateral_sign_ratio:float;evidence_window_s:float;evidence_min_samples:int
    @classmethod
    def from_json(cls,path):
        data=json.loads(Path(path).read_text(encoding="utf-8"));
        if data.pop("schema",None)!="mid360-qr-search-v1":raise ValueError("unsupported QR search schema")
        data["longitudinal_offsets_m"]=tuple(data["longitudinal_offsets_m"]);data["lateral_offsets_m"]=tuple(data["lateral_offsets_m"]);value=cls(**data);value._validate();return value
    def _validate(self):
        if self.longitudinal_offsets_m!=(0.0,.03,-.03,.06,-.06,.09,-.09) or self.lateral_offsets_m!=(.03,.06,.09):raise ValueError("unsupported QR search offsets")
        for name in ("max_linear_mps","max_angular_radps","max_radius_m","xy_tolerance_m","yaw_tolerance_deg","point_timeout_s","longitudinal_timeout_s","turn_timeout_s","lateral_timeout_s","max_input_age_s","lateral_min_error_m","lateral_dominance_m","lateral_sign_ratio","evidence_window_s"):_finite(getattr(self,name),name)
        if not (0<self.max_linear_mps<=.03 and 0<self.max_angular_radps<=.05 and self.max_radius_m==.09 and 0<self.xy_tolerance_m<.03 and 0<self.yaw_tolerance_deg<=3 and 0<self.max_input_age_s<=.5 and 0<self.lateral_sign_ratio<=1):raise ValueError("invalid QR search limits")
        usable=max(self.longitudinal_offsets_m)-min(self.longitudinal_offsets_m)-2*self.xy_tolerance_m
        if self.point_timeout_s<usable/self.max_linear_mps+1.0:raise ValueError("point timeout lacks longitudinal transition margin")
        if isinstance(self.evidence_min_samples,bool) or not isinstance(self.evidence_min_samples,int) or self.evidence_min_samples<1:raise ValueError("evidence_min_samples must be positive")


@dataclass(frozen=True,slots=True)
class QrSearchInput:
    timestamp:float;robot_xy:tuple[float,float];robot_yaw:float;quality_state:str;score_median:float|None;qr_fresh:bool;qr_id:str|None;qr_robot_xy:tuple[float,float]|None;target_xy:tuple[float,float];identity_trusted:bool;predicted_inside:bool;alarm_active:bool;vcu_safe:bool;data_age_s:float


@dataclass(frozen=True,slots=True)
class QrSearchDecision:
    state:str;linear_x_mps:float;linear_y_mps:float;angular_z_radps:float;target_offset_m:float|None;best_score:float|None;best_offset_m:float|None;arrived:bool=False;stop_reason:str|None=None


@dataclass(frozen=True,slots=True)
class LateralEvidenceSample:
    timestamp:float;forward_error_m:float;lateral_error_m:float;qr_fresh:bool;qr_lidar_consistent:bool
    def __post_init__(self):
        for name in ("timestamp","forward_error_m","lateral_error_m"):object.__setattr__(self,name,_finite(getattr(self,name),name))
        if not isinstance(self.qr_fresh,bool) or not isinstance(self.qr_lidar_consistent,bool):raise ValueError("evidence flags must be boolean")


@dataclass(frozen=True,slots=True)
class LateralEvidenceDecision:
    accepted:bool;direction_sign:int;reason:str;forward_median_m:float|None;lateral_median_m:float|None;sign_ratio:float


def evaluate_lateral_evidence(samples,config):
    if not isinstance(config,QrSearchConfig):raise ValueError("config must be QrSearchConfig")
    values=list(samples)
    if any(not isinstance(value,LateralEvidenceSample) for value in values):raise ValueError("samples must contain LateralEvidenceSample")
    if len(values)<config.evidence_min_samples or not values or values[-1].timestamp-values[0].timestamp+1e-12<config.evidence_window_s:return LateralEvidenceDecision(False,0,"EVIDENCE_WINDOW_INCOMPLETE",None,None,0.0)
    if any(values[i].timestamp<=values[i-1].timestamp for i in range(1,len(values))):raise ValueError("evidence timestamps must strictly increase")
    forward=float(statistics.median(value.forward_error_m for value in values));lateral=float(statistics.median(value.lateral_error_m for value in values))
    positives=sum(value.lateral_error_m>0 for value in values);negatives=sum(value.lateral_error_m<0 for value in values);ratio=max(positives,negatives)/len(values);sign=1 if lateral>0 else -1 if lateral<0 else 0
    if not all(value.qr_fresh for value in values):return LateralEvidenceDecision(False,0,"QR_NOT_CONTINUOUSLY_FRESH",forward,lateral,ratio)
    if not all(value.qr_lidar_consistent for value in values):return LateralEvidenceDecision(False,0,"QR_LIDAR_CONFLICT",forward,lateral,ratio)
    if abs(lateral)<config.lateral_min_error_m:return LateralEvidenceDecision(False,0,"LATERAL_ERROR_TOO_SMALL",forward,lateral,ratio)
    if abs(lateral)-abs(forward)<config.lateral_dominance_m:return LateralEvidenceDecision(False,0,"LATERAL_NOT_DOMINANT",forward,lateral,ratio)
    if ratio<config.lateral_sign_ratio:return LateralEvidenceDecision(False,0,"LATERAL_SIGN_UNSTABLE",forward,lateral,ratio)
    return LateralEvidenceDecision(True,sign,"LATERAL_EVIDENCE_ACCEPTED",forward,lateral,ratio)


class QrSearchController:
    def __init__(self,target_qr_id,config):
        if not isinstance(target_qr_id,str) or not target_qr_id:raise ValueError("target_qr_id must be non-empty")
        if not isinstance(config,QrSearchConfig):raise ValueError("config must be QrSearchConfig")
        self.target_qr_id=target_qr_id;self.config=config;self.state="IDLE";self.entry_xy=None;self.entry_yaw=None;self.target_xy=None;self._started_at=None;self._point_started_at=None;self._offset_index=0;self._best_score=None;self._best_offset=None;self._best_point=None;self._last_timestamp=None;self._hold_kind=None;self._evidence=[];self._lateral_sign=0;self._lateral_index=0;self._lateral_started_at=None;self._turn_started_at=None;self._return_started_at=None;self._return_turn_started_at=None;self._return_lateral_sign=0
    def start(self,timestamp,entry_xy,entry_yaw,target_xy):
        t=_finite(timestamp,"timestamp");xy=tuple(map(float,entry_xy));target=tuple(map(float,target_xy));yaw=_finite(entry_yaw,"entry_yaw")
        if len(xy)!=2 or len(target)!=2 or not all(math.isfinite(v) for v in (*xy,*target)):raise ValueError("entry and target XY must be finite")
        self.state="QR_SCORE_VERIFY";self.entry_xy=xy;self.entry_yaw=yaw;self.target_xy=target;self._started_at=t;self._point_started_at=t;self._offset_index=0;self._best_score=None;self._best_offset=None;self._best_point=None;self._last_timestamp=None;self._hold_kind=None;self._evidence=[];self._lateral_sign=0;self._lateral_index=0;self._lateral_started_at=None;self._turn_started_at=None;self._return_started_at=None;self._return_turn_started_at=None;self._return_lateral_sign=0
    def _decision(self,state=None,linear=0.0,angular=0.0,stop=None,arrived=False):
        return QrSearchDecision(self.state if state is None else state,float(linear),0.0,float(angular),None if self._offset_index>=len(self.config.longitudinal_offsets_m) else self.config.longitudinal_offsets_m[self._offset_index],self._best_score,self._best_offset,arrived,stop)
    def _stop(self,reason):self.state="STOPPING";return self._decision(linear=0,angular=0,stop=reason)
    def _validate_input(self,value):
        if not isinstance(value,QrSearchInput):raise TypeError("value must be QrSearchInput")
        t=_finite(value.timestamp,"timestamp");yaw=_finite(value.robot_yaw,"robot_yaw");age=_finite(value.data_age_s,"data_age_s");xy=tuple(map(float,value.robot_xy))
        if self._last_timestamp is not None and t<=self._last_timestamp:raise ValueError("timestamp must strictly increase")
        if len(xy)!=2 or not all(math.isfinite(v) for v in xy):raise ValueError("robot_xy must be finite")
        for flag in (value.qr_fresh,value.identity_trusted,value.predicted_inside,value.alarm_active,value.vcu_safe):
            if not isinstance(flag,bool):raise ValueError("search flags must be boolean")
        self._last_timestamp=t;return t,xy,yaw,age
    def _guard(self,value,t,yaw,age):
        if age>self.config.max_input_age_s:return "STALE_QR_SEARCH_INPUT"
        if not value.identity_trusted:return "IDENTITY_NOT_TRUSTED"
        if not value.predicted_inside:return "PREDICTED_GEOFENCE_EXIT"
        if value.alarm_active:return "GEOFENCE_ALARM"
        if not value.vcu_safe:return "VCU_UNSAFE"
        if value.qr_fresh and value.qr_id!=self.target_qr_id:return "QR_ID_MISMATCH"
        if self.state in ("QR_SCORE_VERIFY","QR_LONGITUDINAL_SEARCH","QR_LONGITUDINAL_RETURN","QR_LATERAL_EVIDENCE","QR_SCORE_HOLD") and abs(_wrap(yaw-self.entry_yaw))>math.radians(self.config.yaw_tolerance_deg):return "YAW_DRIFT"
        return None
    def _record_score(self,value,offset,kind="LONGITUDINAL"):
        if value.score_median is None:return
        score=_finite(value.score_median,"score_median")
        if not 0<=score<=1:raise ValueError("score_median must be in [0, 1]")
        if self._best_score is None or score>self._best_score:self._best_score=score;self._best_offset=offset;self._best_point=(offset,0.0) if kind=="LONGITUDINAL" else (0.0,offset)
    def _move_longitudinal(self,t,xy):
        if t-self._started_at>self.config.longitudinal_timeout_s:return self._stop("QR_LONGITUDINAL_TIMEOUT")
        if t-self._point_started_at>self.config.point_timeout_s:return self._stop("QR_SEARCH_POINT_TIMEOUT")
        forward=(math.cos(self.entry_yaw),math.sin(self.entry_yaw));along=(xy[0]-self.entry_xy[0])*forward[0]+(xy[1]-self.entry_xy[1])*forward[1];target=self.config.longitudinal_offsets_m[self._offset_index];error=target-along
        if abs(error)<=self.config.xy_tolerance_m:self.state="QR_SCORE_HOLD";self._hold_kind="LONGITUDINAL";return self._decision(linear=0,angular=0)
        speed=math.copysign(min(self.config.max_linear_mps,max(.01,abs(error)*.5)),error);return self._decision(state="QR_LONGITUDINAL_SEARCH",linear=speed,angular=0)
    def _longitudinal_position(self,xy):
        forward=(math.cos(self.entry_yaw),math.sin(self.entry_yaw));return (xy[0]-self.entry_xy[0])*forward[0]+(xy[1]-self.entry_xy[1])*forward[1]
    def _return_to_entry(self,t,xy):
        error=-self._longitudinal_position(xy)
        if abs(error)<=self.config.xy_tolerance_m:self.state="QR_LATERAL_EVIDENCE";self._evidence=[];self._point_started_at=t;return self._decision(state=self.state)
        if t-self._point_started_at>self.config.point_timeout_s:return self._stop("QR_SEARCH_POINT_TIMEOUT")
        speed=math.copysign(min(self.config.max_linear_mps,max(.01,abs(error)*.5)),error);return self._decision(state="QR_LONGITUDINAL_RETURN",linear=speed)
    def _turn_target_yaw(self):return _wrap(self.entry_yaw+self._lateral_sign*math.pi/2)
    def _lateral_total_timeout(self,t):return self._lateral_started_at is not None and t-self._lateral_started_at>self.config.lateral_timeout_s
    def _turn_out(self,t,yaw,xy):
        if self._lateral_total_timeout(t):return self._stop("QR_LATERAL_TIMEOUT")
        if t-self._turn_started_at>self.config.turn_timeout_s:return self._stop("QR_SEARCH_TURN_TIMEOUT")
        error=_wrap(self._turn_target_yaw()-yaw)
        if abs(error)<=math.radians(self.config.yaw_tolerance_deg):self.state="QR_LATERAL_MOVE";self._point_started_at=t;return self._move_lateral(t,yaw,xy)
        return self._decision(state="QR_LATERAL_TURN_OUT",linear=0,angular=_clamp(.8*error,self.config.max_angular_radps))
    def _move_lateral(self,t,yaw,xy):
        if self._lateral_total_timeout(t):return self._stop("QR_LATERAL_TIMEOUT")
        if t-self._point_started_at>self.config.point_timeout_s:return self._stop("QR_SEARCH_POINT_TIMEOUT")
        if abs(_wrap(self._turn_target_yaw()-yaw))>math.radians(self.config.yaw_tolerance_deg):return self._stop("LATERAL_MOVE_YAW_DRIFT")
        lateral=(-math.sin(self.entry_yaw),math.cos(self.entry_yaw));offset=self._lateral_sign*self.config.lateral_offsets_m[self._lateral_index];target=(self.entry_xy[0]+offset*lateral[0],self.entry_xy[1]+offset*lateral[1]);delta=(target[0]-xy[0],target[1]-xy[1]);distance=math.hypot(*delta)
        if distance<=self.config.xy_tolerance_m:self.state="QR_LATERAL_TURN_BACK";self._turn_started_at=t;return self._turn_back(t,yaw)
        heading=(math.cos(yaw),math.sin(yaw));along=delta[0]*heading[0]+delta[1]*heading[1];speed=math.copysign(min(self.config.max_linear_mps,max(.01,distance*.5)),along);return self._decision(state="QR_LATERAL_MOVE",linear=speed,angular=0)
    def _turn_back(self,t,yaw):
        if self._lateral_total_timeout(t):return self._stop("QR_LATERAL_TIMEOUT")
        if t-self._turn_started_at>self.config.turn_timeout_s:return self._stop("QR_SEARCH_TURN_TIMEOUT")
        error=_wrap(self.entry_yaw-yaw)
        if abs(error)<=math.radians(self.config.yaw_tolerance_deg):self.state="QR_SCORE_HOLD";self._hold_kind="LATERAL";return self._decision(state=self.state)
        return self._decision(state="QR_LATERAL_TURN_BACK",linear=0,angular=_clamp(.8*error,self.config.max_angular_radps))
    def _collect_evidence(self,value,t):
        if value.qr_robot_xy is None:return self._stop("LATERAL_EVIDENCE_REQUIRED")
        error=(value.target_xy[0]-value.qr_robot_xy[0],value.target_xy[1]-value.qr_robot_xy[1]);forward=(math.cos(self.entry_yaw),math.sin(self.entry_yaw));lateral=(-math.sin(self.entry_yaw),math.cos(self.entry_yaw));self._evidence.append(LateralEvidenceSample(t,error[0]*forward[0]+error[1]*forward[1],error[0]*lateral[0]+error[1]*lateral[1],value.qr_fresh,True));minimum=t-self.config.evidence_window_s-1e-9;self._evidence=[sample for sample in self._evidence if sample.timestamp>=minimum];result=evaluate_lateral_evidence(self._evidence,self.config)
        if result.reason=="EVIDENCE_WINDOW_INCOMPLETE":return self._decision(state="QR_LATERAL_EVIDENCE")
        if not result.accepted:return self._stop("LATERAL_EVIDENCE_REQUIRED")
        self._lateral_sign=result.direction_sign;self._lateral_index=0;self._lateral_started_at=t;self._turn_started_at=t;self.state="QR_LATERAL_TURN_OUT";return self._turn_out(t,value.robot_yaw,value.robot_xy)
    def _offsets_from_entry(self,xy):
        forward=(math.cos(self.entry_yaw),math.sin(self.entry_yaw));lateral=(-math.sin(self.entry_yaw),math.cos(self.entry_yaw));delta=(xy[0]-self.entry_xy[0],xy[1]-self.entry_xy[1]);return delta[0]*forward[0]+delta[1]*forward[1],delta[0]*lateral[0]+delta[1]*lateral[1]
    def _return_timeout(self,t):return self._return_started_at is not None and t-self._return_started_at>self.config.lateral_timeout_s
    def _begin_return(self,t,yaw,xy):
        self._return_started_at=t;self._point_started_at=t;long_now,lat_now=self._offsets_from_entry(xy);target_long,target_lat=self._best_point if self._best_point is not None else (0.0,0.0);lat_error=target_lat-lat_now
        if abs(lat_error)>self.config.xy_tolerance_m:
            self._return_lateral_sign=1 if lat_error>0 else -1;self._return_turn_started_at=t;self.state="QR_RETURN_TURN_OUT";return self._return_turn_out(t,yaw,xy)
        self.state="QR_RETURN_LONGITUDINAL";return self._return_longitudinal(t,yaw,xy)
    def _return_turn_yaw(self):return _wrap(self.entry_yaw+self._return_lateral_sign*math.pi/2)
    def _return_turn_out(self,t,yaw,xy):
        if self._return_timeout(t) or t-self._return_turn_started_at>self.config.turn_timeout_s:return self._stop("QR_SCORE_RETURN_FAILED")
        error=_wrap(self._return_turn_yaw()-yaw)
        if abs(error)<=math.radians(self.config.yaw_tolerance_deg):self.state="QR_RETURN_LATERAL_MOVE";self._point_started_at=t;return self._return_lateral_move(t,yaw,xy)
        return self._decision(state="QR_RETURN_TURN_OUT",angular=_clamp(.8*error,self.config.max_angular_radps))
    def _return_lateral_move(self,t,yaw,xy):
        if self._return_timeout(t) or t-self._point_started_at>self.config.point_timeout_s:return self._stop("QR_SCORE_RETURN_FAILED")
        if abs(_wrap(self._return_turn_yaw()-yaw))>math.radians(self.config.yaw_tolerance_deg):return self._stop("QR_SCORE_RETURN_FAILED")
        _,lat_now=self._offsets_from_entry(xy);target_lat=(self._best_point or (0.0,0.0))[1];error=target_lat-lat_now
        if abs(error)<=self.config.xy_tolerance_m:self.state="QR_RETURN_TURN_BACK";self._return_turn_started_at=t;return self._return_turn_back(t,yaw,xy)
        heading=(math.cos(yaw),math.sin(yaw));lateral=(-math.sin(self.entry_yaw),math.cos(self.entry_yaw));delta=(target_lat-lat_now);map_delta=(delta*lateral[0],delta*lateral[1]);along=map_delta[0]*heading[0]+map_delta[1]*heading[1];speed=math.copysign(min(self.config.max_linear_mps,max(.01,abs(error)*.5)),along);return self._decision(state="QR_RETURN_LATERAL_MOVE",linear=speed)
    def _return_turn_back(self,t,yaw,xy):
        if self._return_timeout(t) or t-self._return_turn_started_at>self.config.turn_timeout_s:return self._stop("QR_SCORE_RETURN_FAILED")
        error=_wrap(self.entry_yaw-yaw)
        if abs(error)<=math.radians(self.config.yaw_tolerance_deg):self.state="QR_RETURN_LONGITUDINAL";self._point_started_at=t;return self._return_longitudinal(t,yaw,xy)
        return self._decision(state="QR_RETURN_TURN_BACK",angular=_clamp(.8*error,self.config.max_angular_radps))
    def _return_longitudinal(self,t,yaw,xy):
        if self._return_timeout(t) or t-self._point_started_at>self.config.point_timeout_s:return self._stop("QR_SCORE_RETURN_FAILED")
        if abs(_wrap(self.entry_yaw-yaw))>math.radians(self.config.yaw_tolerance_deg):return self._stop("QR_SCORE_RETURN_FAILED")
        long_now,_=self._offsets_from_entry(xy);target_long=(self._best_point or (0.0,0.0))[0];error=target_long-long_now
        if abs(error)<=self.config.xy_tolerance_m:return self._stop("QR_SCORE_SEARCH_FAILED")
        speed=math.copysign(min(self.config.max_linear_mps,max(.01,abs(error)*.5)),error);return self._decision(state="QR_RETURN_LONGITUDINAL",linear=speed)
    def step(self,value):
        if self.state=="IDLE":raise RuntimeError("search controller is not started")
        t,xy,yaw,age=self._validate_input(value);reason=self._guard(value,t,yaw,age)
        if reason:return self._stop(reason)
        if self.state=="QR_SCORE_VERIFY":
            if value.quality_state=="QUALIFIED":self.state="ARRIVED";return self._decision(arrived=True)
            if value.quality_state=="FAILED_WINDOW":
                self._record_score(value,0.0);self._offset_index=1;self._point_started_at=t;self.state="QR_LONGITUDINAL_SEARCH";return self._move_longitudinal(t,xy)
            return self._decision()
        if self.state=="QR_LONGITUDINAL_SEARCH":return self._move_longitudinal(t,xy)
        if self.state=="QR_LONGITUDINAL_RETURN":return self._return_to_entry(t,xy)
        if self.state=="QR_LATERAL_EVIDENCE":return self._collect_evidence(value,t)
        if self.state=="QR_LATERAL_TURN_OUT":return self._turn_out(t,yaw,xy)
        if self.state=="QR_LATERAL_MOVE":return self._move_lateral(t,yaw,xy)
        if self.state=="QR_LATERAL_TURN_BACK":return self._turn_back(t,yaw)
        if self.state=="QR_RETURN_TURN_OUT":return self._return_turn_out(t,yaw,xy)
        if self.state=="QR_RETURN_LATERAL_MOVE":return self._return_lateral_move(t,yaw,xy)
        if self.state=="QR_RETURN_TURN_BACK":return self._return_turn_back(t,yaw,xy)
        if self.state=="QR_RETURN_LONGITUDINAL":return self._return_longitudinal(t,yaw,xy)
        if self.state=="QR_SCORE_HOLD":
            if value.quality_state=="QUALIFIED":
                offset=self._lateral_sign*self.config.lateral_offsets_m[self._lateral_index] if self._hold_kind=="LATERAL" else self.config.longitudinal_offsets_m[self._offset_index]
                self._record_score(value,offset);self.state="ARRIVED";return self._decision(arrived=True)
            if value.quality_state=="FAILED_WINDOW":
                if self._hold_kind=="LATERAL":
                    offset=self._lateral_sign*self.config.lateral_offsets_m[self._lateral_index];self._record_score(value,offset,"LATERAL");self._lateral_index+=1
                    if self._lateral_index>=len(self.config.lateral_offsets_m):return self._begin_return(t,yaw,xy)
                    self._turn_started_at=t;self.state="QR_LATERAL_TURN_OUT";return self._turn_out(t,yaw,xy)
                self._record_score(value,self.config.longitudinal_offsets_m[self._offset_index]);self._offset_index+=1
                if self._offset_index>=len(self.config.longitudinal_offsets_m):self.state="QR_LONGITUDINAL_RETURN";self._point_started_at=t;return self._return_to_entry(t,xy)
                self._point_started_at=t;self.state="QR_LONGITUDINAL_SEARCH";return self._move_longitudinal(t,xy)
            return self._decision()
        return self._decision()
