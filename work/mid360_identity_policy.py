"""Pure fail-closed identity-anchor classification for one monitored robot."""

from dataclasses import dataclass
from enum import StrEnum
import math

import numpy as np


class IdentityAnchorLevel(StrEnum):
    QR_STRONG = "QR_STRONG"
    PRIOR_STRONG = "PRIOR_STRONG"
    PRIOR_WEAK = "PRIOR_WEAK"
    NONE = "NONE"


@dataclass(frozen=True, slots=True)
class IdentityAnchor:
    level: IdentityAnchorLevel
    tracking_xy: tuple[float, float] | None
    score: float | None
    age_s: float | None
    reason: str


def _none(reason, *, score=None, age_s=None):
    return IdentityAnchor(IdentityAnchorLevel.NONE, None, score, age_s, reason)


def _finite(value, name):
    if isinstance(value, (bool, np.bool_)):
        raise ValueError(f"{name} must be finite")
    try:
        result = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be finite") from error
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def classify_identity_anchor(prior, receive_time, qr_fresh):
    """Classify synchronized prior evidence without ever inventing a position."""
    receive_time = _finite(receive_time, "receive_time")
    if not isinstance(qr_fresh, bool):
        raise ValueError("qr_fresh must be a boolean")
    if prior is None:
        return _none("NO_PRIOR")
    try:
        timestamp = _finite(prior.timestamp, "prior.timestamp")
        score = _finite(prior.score, "prior.score")
        xy = np.asarray(prior.tracking_xy, dtype=np.float64)
        if xy.shape != (2,) or not np.isfinite(xy).all() or not 0.0 <= score <= 1.0:
            raise ValueError
    except (AttributeError, TypeError, ValueError):
        return _none("INVALID_PRIOR")
    age = receive_time - timestamp
    if age < 0.0:
        return _none("FUTURE_PRIOR", score=score, age_s=age)
    if age > 0.50:
        return _none("STALE_PRIOR", score=score, age_s=age)
    tracking_xy = (float(xy[0]), float(xy[1]))
    if qr_fresh and score >= 0.90:
        return IdentityAnchor(
            IdentityAnchorLevel.QR_STRONG,
            tracking_xy,
            score,
            age,
            "FRESH_QR_HIGH_SCORE",
        )
    if score >= 0.80:
        return IdentityAnchor(
            IdentityAnchorLevel.PRIOR_STRONG,
            tracking_xy,
            score,
            age,
            "HIGH_SCORE_PRIOR",
        )
    if score >= 0.40:
        return IdentityAnchor(
            IdentityAnchorLevel.PRIOR_WEAK,
            tracking_xy,
            score,
            age,
            "WEAK_SCORE_PRIOR_NEGATIVE_GATE_ONLY",
        )
    return _none("SCORE_TOO_LOW", score=score, age_s=age)
