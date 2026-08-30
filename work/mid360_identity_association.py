"""Identity conflict detection and weak-prior reassociation for one robot."""

from collections import deque
from dataclasses import dataclass, replace

import numpy as np

try:
    from mid360_robot_tracking import TrackState, _contains_boolean, _finite_float
    from mid360_identity_policy import IdentityAnchor,IdentityAnchorLevel,classify_identity_anchor
    from mid360_stonesoup_tracking import (
        StoneSoupRobotTracker,
        StoneSoupTrackingConfig,
    )
except ModuleNotFoundError:
    from work.mid360_robot_tracking import TrackState, _contains_boolean, _finite_float
    from work.mid360_identity_policy import IdentityAnchor,IdentityAnchorLevel,classify_identity_anchor
    from work.mid360_stonesoup_tracking import (
        StoneSoupRobotTracker,
        StoneSoupTrackingConfig,
    )


@dataclass(frozen=True)
class RobotLocationPrior:
    """A robot-local position already transformed into the lidar tracking frame."""

    tracking_xy: tuple[float, float]
    timestamp: float
    score: float
    theta: float | None = None

    def __post_init__(self):
        if _contains_boolean(self.tracking_xy):
            raise ValueError("tracking_xy must not contain booleans")
        try:
            xy = np.asarray(self.tracking_xy, dtype=np.float64)
        except (TypeError, ValueError) as error:
            raise ValueError("tracking_xy must be numeric") from error
        if xy.shape != (2,) or not np.isfinite(xy).all():
            raise ValueError("tracking_xy must be finite with shape (2,)")
        object.__setattr__(self, "tracking_xy", (float(xy[0]), float(xy[1])))
        object.__setattr__(self, "timestamp", _finite_float(self.timestamp, "timestamp"))
        score = _finite_float(self.score, "score")
        if not 0.0 <= score <= 1.0:
            raise ValueError("score must be in [0, 1]")
        object.__setattr__(self, "score", score)
        if self.theta is not None:
            object.__setattr__(self, "theta", _finite_float(self.theta, "theta"))

    def is_valid_for(self, receive_time, max_age_s=0.5, minimum_score=0.80):
        receive_time = _finite_float(receive_time, "receive_time")
        age = receive_time - self.timestamp
        return 0.0 <= age <= max_age_s and self.score >= minimum_score


class IdentityAwareRobotTracker:
    """Wrap the mature tracker with bounded conflict detection and reassociation."""

    def __init__(
        self,
        initial_xy,
        config,
        *,
        stationary_window_s=0.8,
        stationary_displacement_m=0.03,
        prior_conflict_displacement_m=0.30,
        reassociation_hits=3,
    ):
        if not isinstance(config, StoneSoupTrackingConfig):
            raise ValueError("config must be StoneSoupTrackingConfig")
        self.stationary_window_s = _finite_float(
            stationary_window_s, "stationary_window_s"
        )
        self.stationary_displacement_m = _finite_float(
            stationary_displacement_m, "stationary_displacement_m"
        )
        self.prior_conflict_displacement_m = _finite_float(
            prior_conflict_displacement_m, "prior_conflict_displacement_m"
        )
        if (
            self.stationary_window_s <= 0
            or self.stationary_displacement_m < 0
            or self.prior_conflict_displacement_m <= 0
        ):
            raise ValueError("identity timing and displacement values are invalid")
        if isinstance(reassociation_hits, (bool, np.bool_)) or not isinstance(
            reassociation_hits, (int, np.integer)
        ):
            raise ValueError("reassociation_hits must be an integer")
        self.reassociation_hits = int(reassociation_hits)
        if self.reassociation_hits < 1:
            raise ValueError("reassociation_hits must be positive")

        self.config = config
        self._tracker = StoneSoupRobotTracker(initial_xy, config)
        self._reassociation_tracker = None
        self._reassociation_anchor_level = None
        self._reassociation_gate_m = None
        self._track_history = deque()
        self._prior_history = deque()
        self._last_result = None
        self._conflict_reason = ""

    @property
    def covariance(self):
        return self._tracker.covariance

    def _trim_history(self, receive_time):
        minimum_time = receive_time - max(3.0, self.stationary_window_s + 0.5)
        while self._track_history and self._track_history[0][0] < minimum_time:
            self._track_history.popleft()
        while self._prior_history and self._prior_history[0][0] < minimum_time:
            self._prior_history.popleft()

    @staticmethod
    def _window_displacement(history, window_start):
        values = [value for timestamp, value in history if timestamp >= window_start]
        if len(values) < 2:
            return None
        return float(np.linalg.norm(values[-1] - values[0]))

    @staticmethod
    def _nearest_prior_candidate(candidates, prior):
        if prior is None:
            return None
        target = np.asarray(prior.tracking_xy, dtype=np.float64)
        if not candidates:
            return None
        return min(
            candidates,
            key=lambda candidate: (
                float(np.linalg.norm(candidate.center_xyz[:2] - target)),
                -candidate.point_count,
            ),
        )

    @staticmethod
    def _nearest_anchor_candidate(candidates,anchor,gate_m):
        if anchor.tracking_xy is None or not candidates:return None
        target=np.asarray(anchor.tracking_xy,dtype=np.float64)
        eligible=[]
        for candidate in candidates:
            distance=float(np.linalg.norm(candidate.center_xyz[:2]-target))
            if distance<=gate_m:eligible.append((distance,-candidate.point_count,candidate))
        return None if not eligible else min(eligible,key=lambda value:value[:2])[2]

    def _uncertain(self, result):
        return replace(
            result,
            state=TrackState.IDENTITY_UNCERTAIN,
            current_points_xyz=np.empty((0, 3), dtype=np.float64),
            association_distance_m=None,
            identity_conflict_reason=self._conflict_reason,
        )

    def _continue_reassociation(self, receive_time, candidates, anchor):
        candidate = self._nearest_anchor_candidate(candidates,anchor,self._reassociation_gate_m)
        selected = [] if candidate is None else [candidate]
        result = self._reassociation_tracker.step(receive_time, selected)
        if result.state is TrackState.TRACKING:
            self._tracker = self._reassociation_tracker
            self._reassociation_tracker = None
            self._reassociation_anchor_level = None
            self._reassociation_gate_m = None
            self._track_history.clear()
            self._prior_history.clear()
            accepted = replace(
                result,
                identity_conflict_reason=self._conflict_reason,
            )
            self._last_result = accepted
            return accepted
        uncertain_source = self._last_result if self._last_result is not None else result
        self._last_result = self._uncertain(uncertain_source)
        return self._last_result

    def _begin_reassociation(self,receive_time,candidates,anchor,reason):
        candidate=self._nearest_anchor_candidate(candidates,anchor,.35 if anchor.level is IdentityAnchorLevel.QR_STRONG else .45)
        if candidate is None:
            base=self._tracker.step(receive_time,[])
            self._conflict_reason=reason
            self._last_result=self._uncertain(base)
            return self._last_result
        hits=3 if anchor.level is IdentityAnchorLevel.QR_STRONG else 5
        self._conflict_reason=reason
        self._reassociation_anchor_level=anchor.level
        self._reassociation_gate_m=.35 if anchor.level is IdentityAnchorLevel.QR_STRONG else .45
        self._reassociation_tracker=StoneSoupRobotTracker(candidate.center_xyz[:2],replace(self.config,confirm_hits=hits))
        return self._continue_reassociation(receive_time,candidates,anchor)

    def step(self, receive_time, candidates, prior=None, anchor=None):
        receive_time = _finite_float(receive_time, "receive_time")
        candidate_list = list(candidates)
        if prior is not None and not isinstance(prior, RobotLocationPrior):
            try:
                prior = RobotLocationPrior(prior.tracking_xy, prior.timestamp, prior.score)
            except (AttributeError, TypeError, ValueError) as error:
                raise ValueError("prior must provide valid tracking_xy, timestamp and score") from error
        valid_prior = (
            prior
            if isinstance(prior, RobotLocationPrior) and prior.is_valid_for(receive_time)
            else None
        )

        if anchor is None:
            anchor=classify_identity_anchor(valid_prior,receive_time,False)
        elif not isinstance(anchor,IdentityAnchor):
            raise ValueError("anchor must be an IdentityAnchor")

        if self._reassociation_tracker is not None:
            if anchor.level not in (IdentityAnchorLevel.QR_STRONG,IdentityAnchorLevel.PRIOR_STRONG):
                self._reassociation_tracker=None;self._reassociation_anchor_level=None;self._reassociation_gate_m=None
            elif anchor.level is self._reassociation_anchor_level:
                return self._continue_reassociation(receive_time,candidate_list,anchor)
            else:
                self._reassociation_tracker=None;self._reassociation_anchor_level=None;self._reassociation_gate_m=None

        if self._tracker.state is TrackState.UNINITIALIZED:
            if anchor.level in (IdentityAnchorLevel.QR_STRONG,IdentityAnchorLevel.PRIOR_STRONG):
                result=self._tracker.step(receive_time,candidate_list)
            else:
                result=self._tracker.step(receive_time,[])
                if anchor.level is IdentityAnchorLevel.PRIOR_WEAK:
                    self._conflict_reason="WEAK_PRIOR_CANNOT_INITIALIZE"
                    result=self._uncertain(result)
            self._last_result=result
            return result

        if self._tracker.state is TrackState.LOST:
            if anchor.level is IdentityAnchorLevel.QR_STRONG:
                return self._begin_reassociation(receive_time,candidate_list,anchor,"LOST_REASSOCIATION_QR")
            if anchor.level is IdentityAnchorLevel.PRIOR_STRONG:
                return self._begin_reassociation(receive_time,candidate_list,anchor,"LOST_REASSOCIATION_PRIOR")
            result=self._tracker.step(receive_time,[])
            if anchor.level is IdentityAnchorLevel.PRIOR_WEAK:
                self._conflict_reason="WEAK_PRIOR_CANNOT_REASSOCIATE"
                self._last_result=self._uncertain(result)
                return self._last_result
            self._last_result=result
            return result

        result = self._tracker.step(receive_time, candidate_list)
        if result.position_xyz is not None and result.state is TrackState.TRACKING:
            self._track_history.append((receive_time, result.position_xyz[:2].copy()))
        if valid_prior is not None:
            self._prior_history.append(
                (receive_time, np.asarray(valid_prior.tracking_xy, dtype=np.float64))
            )
        self._trim_history(receive_time)

        window_start = receive_time - self.stationary_window_s
        track_displacement = self._window_displacement(
            self._track_history, window_start
        )
        prior_displacement = self._window_displacement(
            self._prior_history, window_start
        )
        track_elapsed = (
            0.0
            if not self._track_history
            else receive_time - self._track_history[0][0]
        )
        conflict = (
            valid_prior is not None
            and track_elapsed + 1e-9 >= self.stationary_window_s
            and track_displacement is not None
            and track_displacement <= self.stationary_displacement_m
            and prior_displacement is not None
            and prior_displacement >= self.prior_conflict_displacement_m
        )
        if conflict:
            candidate = self._nearest_prior_candidate(candidate_list, valid_prior)
            if candidate is not None:
                self._conflict_reason = "STATIC_TRACK_CONFLICTS_WITH_PRIOR"
                conflict_anchor=classify_identity_anchor(valid_prior,receive_time,False)
                self._last_result=result
                return self._begin_reassociation(receive_time,candidate_list,conflict_anchor,self._conflict_reason)

        if self._conflict_reason:
            result = replace(result, identity_conflict_reason=self._conflict_reason)
        self._last_result = result
        return result
