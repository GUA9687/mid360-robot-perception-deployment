"""Stone Soup Kalman and Mahalanobis adapter for one Mid-360 robot track."""

from dataclasses import dataclass,replace
from datetime import datetime, timedelta, timezone
import math

import numpy as np

from stonesoup.dataassociator.neighbour import NearestNeighbour
from stonesoup.hypothesiser.distance import DistanceHypothesiser
from stonesoup.measures import Mahalanobis
from stonesoup.models.measurement.linear import LinearGaussian
from stonesoup.models.transition.linear import (
    CombinedLinearGaussianTransitionModel,
    ConstantVelocity,
)
from stonesoup.predictor.kalman import KalmanPredictor
from stonesoup.types.array import CovarianceMatrix
from stonesoup.types.detection import Detection
from stonesoup.types.state import GaussianState
from stonesoup.types.track import Track
from stonesoup.updater.kalman import KalmanUpdater

try:
    from mid360_robot_tracking import (
        RobotTrackResult,
        TrackState,
        _contains_boolean,
        _finite_float,
        _validated_candidate,
    )
except ModuleNotFoundError:
    from work.mid360_robot_tracking import (
        RobotTrackResult,
        TrackState,
        _contains_boolean,
        _finite_float,
        _validated_candidate,
    )


@dataclass(frozen=True)
class StoneSoupTrackingConfig:
    initial_gate_m: float = 0.80
    mahalanobis_gate: float = 9.21
    confirm_hits: int = 2
    max_missed_frames: int = 5
    process_noise: float = 0.25
    measurement_noise_m: float = 0.05
    extent_alpha: float = 0.40
    identity_cost_gate: float = 3.0

    def __post_init__(self):
        for name in (
            "initial_gate_m",
            "mahalanobis_gate",
            "process_noise",
            "measurement_noise_m",
            "extent_alpha",
            "identity_cost_gate",
        ):
            value = _finite_float(getattr(self, name), name)
            object.__setattr__(self, name, value)
        for name, minimum in (("confirm_hits", 1), ("max_missed_frames", 0)):
            raw = getattr(self, name)
            if isinstance(raw, (bool, np.bool_)) or not isinstance(
                raw, (int, np.integer)
            ):
                raise ValueError(f"{name} must be an integer")
            value = int(raw)
            if value < minimum:
                raise ValueError(f"{name} must be at least {minimum}")
            object.__setattr__(self, name, value)
        if (
            self.initial_gate_m <= 0
            or self.mahalanobis_gate <= 0
            or self.process_noise <= 0
            or self.measurement_noise_m <= 0
            or self.identity_cost_gate <= 0
        ):
            raise ValueError("gates and noise values must be positive")
        if not 0 < self.extent_alpha <= 1:
            raise ValueError("extent_alpha must be in (0, 1]")


@dataclass(frozen=True,slots=True)
class CandidateIdentityReference:
    extent_xyz: tuple[float,float,float]
    center_z: float
    point_count: float

    @classmethod
    def from_candidate(cls,candidate):
        value=_validated_candidate(candidate)
        return cls(tuple(map(float,value.extent_xyz)),float(value.center_xyz[2]),float(value.point_count))

    def updated(self,candidate,alpha):
        value=_validated_candidate(candidate);old=np.asarray(self.extent_xyz,dtype=np.float64)
        extent=(1.0-alpha)*old+alpha*value.extent_xyz
        return CandidateIdentityReference(tuple(map(float,extent)),(1.0-alpha)*self.center_z+alpha*float(value.center_xyz[2]),(1.0-alpha)*self.point_count+alpha*float(value.point_count))


def candidate_compatibility_cost(candidate,reference):
    if not isinstance(reference,CandidateIdentityReference):raise ValueError("reference must be CandidateIdentityReference")
    value=_validated_candidate(candidate);base=np.asarray(reference.extent_xyz,dtype=np.float64)
    scale=np.maximum(base,np.array([.15,.15,.30],dtype=np.float64))
    extent_norm=float(np.linalg.norm((value.extent_xyz-base)/scale))
    z_norm=abs(float(value.center_xyz[2])-reference.center_z)/.30
    height_norm=abs(float(value.extent_xyz[2])-base[2])/.30
    count_norm=abs(math.log((float(value.point_count)+1.0)/(reference.point_count+1.0)))
    return .45*extent_norm**2+.20*z_norm**2+.15*height_norm**2+.10*count_norm**2


def _timestamp(seconds):
    return datetime(1970, 1, 1, tzinfo=timezone.utc) + timedelta(seconds=seconds)


class StoneSoupRobotTracker:
    """Single-track adapter with the project's explicit-seed and state contract."""

    def __init__(self, initial_xy, config):
        if not isinstance(config, StoneSoupTrackingConfig):
            raise ValueError("config must be StoneSoupTrackingConfig")
        if _contains_boolean(initial_xy):
            raise ValueError("initial_xy must not contain booleans")
        try:
            hint = np.asarray(initial_xy, dtype=np.float64)
        except (TypeError, ValueError) as error:
            raise ValueError("initial_xy must be numeric") from error
        if hint.shape != (2,) or not np.isfinite(hint).all():
            raise ValueError("initial_xy must be finite with shape (2,)")
        self.config = config
        self.initial_xy = hint.copy()
        self.state = TrackState.UNINITIALIZED
        self.hit_count = 0
        self.missed_frames = 0
        self.position_z = None
        self.extent_xyz = None
        self.identity_reference = None
        self._track = None
        self._last_time = None
        self._pending_candidate = None
        self._pending_time = None
        self._pending_hits = 0

        transition = CombinedLinearGaussianTransitionModel(
            [ConstantVelocity(config.process_noise), ConstantVelocity(config.process_noise)]
        )
        self._measurement_model = LinearGaussian(
            ndim_state=4,
            mapping=(0, 2),
            noise_covar=CovarianceMatrix(
                np.eye(2, dtype=np.float64) * config.measurement_noise_m**2
            ),
        )
        self._predictor = KalmanPredictor(transition)
        self._updater = KalmanUpdater(
            self._measurement_model,
            force_symmetric_covariance=True,
            force_positive_definite_covariance=True,
        )
        hypothesiser = DistanceHypothesiser(
            self._predictor,
            self._updater,
            Mahalanobis(),
            missed_distance=math.sqrt(config.mahalanobis_gate),
        )
        self._associator = NearestNeighbour(hypothesiser)

    @property
    def covariance(self):
        if self._track is None:
            return np.empty((0, 0), dtype=np.float64)
        return np.asarray(self._track.state.covar, dtype=np.float64).copy()

    def _kinematics(self):
        if self._track is None:
            return None, np.zeros(2, dtype=np.float64)
        vector = np.asarray(self._track.state.state_vector, dtype=np.float64).reshape(-1)
        position = np.array([vector[0], vector[2], self.position_z], dtype=np.float64)
        velocity = np.array([vector[1], vector[3]], dtype=np.float64)
        return position, velocity

    def _result(self, candidate_count, candidate=None, association_distance=None):
        position, velocity = self._kinematics()
        points = (
            np.empty((0, 3), dtype=np.float64)
            if candidate is None
            else np.asarray(candidate.points_xyz, dtype=np.float64).copy()
        )
        return RobotTrackResult(
            state=self.state,
            position_xyz=None if position is None else position.copy(),
            velocity_xy=velocity.copy(),
            extent_xyz=None if self.extent_xyz is None else self.extent_xyz.copy(),
            current_points_xyz=points,
            candidate_count=int(candidate_count),
            association_distance_m=(
                None if association_distance is None else float(association_distance)
            ),
            hit_count=int(self.hit_count),
            missed_frames=int(self.missed_frames),
        )

    def _reset_pending(self):
        self._pending_candidate = None
        self._pending_time = None
        self._pending_hits = 0

    def _near_seed(self, candidates):
        eligible = []
        for candidate in candidates:
            distance = float(np.linalg.norm(candidate.center_xyz[:2] - self.initial_xy))
            if distance <= self.config.initial_gate_m:
                eligible.append((distance, -candidate.point_count, candidate))
        if not eligible:
            return None, None
        distance, _, candidate = min(eligible, key=lambda item: item[:2])
        return candidate, distance

    def _attempt_initialization(self, seconds, timestamp, candidates):
        candidate, distance = self._near_seed(candidates)
        if candidate is None:
            self._reset_pending()
            return self._result(len(candidates))
        if self._pending_candidate is None:
            self._pending_hits = 1
        else:
            displacement = float(
                np.linalg.norm(
                    candidate.center_xyz[:2] - self._pending_candidate.center_xyz[:2]
                )
            )
            self._pending_hits = self._pending_hits + 1 if displacement <= 0.5 else 1
        previous = self._pending_candidate
        previous_time = self._pending_time
        self._pending_candidate = candidate
        self._pending_time = seconds
        if self._pending_hits < self.config.confirm_hits:
            return self._result(len(candidates))
        velocity = np.zeros(2, dtype=np.float64)
        if previous is not None and previous_time is not None and seconds > previous_time:
            velocity = (candidate.center_xyz[:2] - previous.center_xyz[:2]) / (
                seconds - previous_time
            )
        state_vector = np.array(
            [candidate.center_xyz[0], velocity[0], candidate.center_xyz[1], velocity[1]],
            dtype=np.float64,
        )
        position_variance = self.config.measurement_noise_m**2
        state = GaussianState(
            state_vector,
            CovarianceMatrix(np.diag([position_variance, 1.0, position_variance, 1.0])),
            timestamp=timestamp,
        )
        self._track = Track([state])
        self.position_z = float(candidate.center_xyz[2])
        self.extent_xyz = candidate.extent_xyz.astype(np.float64).copy()
        self.identity_reference=CandidateIdentityReference.from_candidate(candidate)
        self.state = TrackState.TRACKING
        self.hit_count = self._pending_hits
        self.missed_frames = 0
        self._reset_pending()
        return self._result(len(candidates), candidate, distance)

    def _mark_missed(self, prediction, candidate_count):
        self._track.append(prediction)
        self.hit_count = 0
        self.missed_frames += 1
        if self.missed_frames <= self.config.max_missed_frames:
            self.state = TrackState.COASTING
            return self._result(candidate_count)
        self.state = TrackState.LOST
        self._track = None
        self.position_z = None
        self.extent_xyz = None
        self._reset_pending()
        return self._result(candidate_count)

    def step(self, receive_time, candidates):
        seconds = _finite_float(receive_time, "receive_time")
        if self._last_time is not None and seconds <= self._last_time:
            raise ValueError("receive_time must be strictly increasing")
        try:
            candidate_list = list(candidates)
        except TypeError as error:
            raise ValueError("candidates must be iterable") from error
        for value in candidate_list:
            _validated_candidate(value)
        self._last_time = seconds
        timestamp = _timestamp(seconds)

        if self.state in (TrackState.UNINITIALIZED, TrackState.LOST):
            return self._attempt_initialization(seconds, timestamp, candidate_list)

        compatible=[candidate for candidate in candidate_list if self.identity_reference is None or candidate_compatibility_cost(candidate,self.identity_reference)<=self.config.identity_cost_gate]
        detections = {
            Detection(
                [candidate.center_xyz[0], candidate.center_xyz[1]],
                timestamp=timestamp,
                measurement_model=self._measurement_model,
                metadata={"candidate": candidate},
            )
            for candidate in compatible
        }
        hypothesis = self._associator.associate(
            {self._track}, detections, timestamp
        )[self._track]
        if not hypothesis:
            missed=self._mark_missed(hypothesis.prediction,len(candidate_list))
            if candidate_list and not compatible and missed.state is not TrackState.LOST:
                self.state=TrackState.IDENTITY_UNCERTAIN
                return replace(missed,state=TrackState.IDENTITY_UNCERTAIN,identity_conflict_reason="SHAPE_INCOMPATIBLE")
            return missed

        candidate = hypothesis.measurement.metadata["candidate"]
        previous_position, _ = self._kinematics()
        update = self._updater.update(hypothesis)
        self._track.append(update)
        self.position_z = (
            (1.0 - self.config.extent_alpha) * self.position_z
            + self.config.extent_alpha * float(candidate.center_xyz[2])
        )
        self.extent_xyz = (
            (1.0 - self.config.extent_alpha) * self.extent_xyz
            + self.config.extent_alpha * candidate.extent_xyz
        )
        self.identity_reference=self.identity_reference.updated(candidate,self.config.extent_alpha)
        self.state = TrackState.TRACKING
        self.hit_count += 1
        self.missed_frames = 0
        distance = float(
            np.linalg.norm(candidate.center_xyz[:2] - previous_position[:2])
        )
        return self._result(len(candidate_list), candidate, distance)
