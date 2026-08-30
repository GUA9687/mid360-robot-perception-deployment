"""Pure stable-window evaluation for QR-backed robot localization quality."""

from collections import deque
from dataclasses import dataclass
import math
import statistics


def _finite(value,name):
    if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(float(value)):
        raise ValueError(f"{name} must be finite")
    return float(value)


@dataclass(frozen=True,slots=True)
class QrQualityConfig:
    window_s:float=.50
    min_samples:int=10
    score_threshold:float=.90
    min_score_ratio:float=.80
    min_qr_ratio:float=.80
    stationary_linear_mps:float=.01
    stationary_angular_radps:float=.01

    def __post_init__(self):
        for name in ("window_s","score_threshold","min_score_ratio","min_qr_ratio","stationary_linear_mps","stationary_angular_radps"):
            object.__setattr__(self,name,_finite(getattr(self,name),name))
        if isinstance(self.min_samples,bool) or not isinstance(self.min_samples,int) or self.min_samples<1:raise ValueError("min_samples must be positive")
        if self.window_s<=0 or not 0<=self.score_threshold<=1 or not 0<=self.min_score_ratio<=1 or not 0<=self.min_qr_ratio<=1 or self.stationary_linear_mps<0 or self.stationary_angular_radps<0:raise ValueError("invalid QR quality limits")


@dataclass(frozen=True,slots=True)
class QrQualitySample:
    timestamp:float
    score:float
    qr_fresh:bool
    qr_id:str|None
    cmd_linear_mps:float
    odom_linear_mps:float
    cmd_angular_radps:float
    odom_angular_radps:float

    def __post_init__(self):
        object.__setattr__(self,"timestamp",_finite(self.timestamp,"timestamp"));score=_finite(self.score,"score")
        if not 0<=score<=1:raise ValueError("score must be in [0, 1]")
        object.__setattr__(self,"score",score)
        if not isinstance(self.qr_fresh,bool):raise ValueError("qr_fresh must be boolean")
        if self.qr_id is not None and (not isinstance(self.qr_id,str) or not self.qr_id):raise ValueError("qr_id must be non-empty or None")
        for name in ("cmd_linear_mps","odom_linear_mps","cmd_angular_radps","odom_angular_radps"):
            object.__setattr__(self,name,_finite(getattr(self,name),name))


@dataclass(frozen=True,slots=True)
class QrQualityDecision:
    state:str
    qualified:bool
    reason:str
    sample_count:int
    score_min:float|None
    score_median:float|None
    score_max:float|None
    score_qualified_ratio:float
    qr_fresh_ratio:float


class QrQualityEvaluator:
    def __init__(self,target_qr_id,config):
        if not isinstance(target_qr_id,str) or not target_qr_id or any(c.isspace() for c in target_qr_id):raise ValueError("target_qr_id must be non-empty")
        if not isinstance(config,QrQualityConfig):raise ValueError("config must be QrQualityConfig")
        self.target_qr_id=target_qr_id;self.config=config;self._samples=deque();self._last_timestamp=None

    def _decision(self,state,reason):
        values=[sample.score for sample in self._samples];count=len(values)
        score_ratio=0.0 if not count else sum(value>=self.config.score_threshold for value in values)/count
        qr_ratio=0.0 if not count else sum(sample.qr_fresh and sample.qr_id==self.target_qr_id for sample in self._samples)/count
        return QrQualityDecision(state,state=="QUALIFIED",reason,count,None if not values else min(values),None if not values else float(statistics.median(values)),None if not values else max(values),score_ratio,qr_ratio)

    def add(self,sample):
        if not isinstance(sample,QrQualitySample):raise TypeError("sample must be QrQualitySample")
        if self._last_timestamp is not None and sample.timestamp<=self._last_timestamp:raise ValueError("sample timestamp must strictly increase")
        self._last_timestamp=sample.timestamp
        if sample.qr_fresh and sample.qr_id!=self.target_qr_id:
            self._samples.clear();self._samples.append(sample);return self._decision("FAILED_WINDOW","QR_ID_MISMATCH")
        moving=max(abs(sample.cmd_linear_mps),abs(sample.odom_linear_mps))>self.config.stationary_linear_mps or max(abs(sample.cmd_angular_radps),abs(sample.odom_angular_radps))>self.config.stationary_angular_radps
        if moving:
            self._samples.clear();self._samples.append(sample);return self._decision("FAILED_WINDOW","CHASSIS_MOVING")
        self._samples.append(sample);minimum=sample.timestamp-self.config.window_s
        while self._samples and self._samples[0].timestamp<minimum:self._samples.popleft()
        if len(self._samples)<self.config.min_samples or self._samples[-1].timestamp-self._samples[0].timestamp+1e-12<self.config.window_s:return self._decision("PENDING","WINDOW_INCOMPLETE")
        decision=self._decision("PENDING","EVALUATING")
        if decision.score_median<self.config.score_threshold:return self._decision("FAILED_WINDOW","SCORE_NOT_QUALIFIED")
        if decision.score_qualified_ratio<self.config.min_score_ratio:return self._decision("FAILED_WINDOW","SCORE_PASS_RATIO_LOW")
        if decision.qr_fresh_ratio<self.config.min_qr_ratio:return self._decision("FAILED_WINDOW","QR_FRESH_RATIO_LOW")
        return self._decision("QUALIFIED","QUALITY_ACCEPTED")
