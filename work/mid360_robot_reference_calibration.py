"""Pure calibration from a visible LiDAR centroid to the robot base reference."""

from copy import deepcopy
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np


SCHEMA = "mid360-robot-reference-calibration-v1"


def _finite(value, name):
    if isinstance(value, (bool, np.bool_)):
        raise ValueError(f"{name} must be a finite number")
    try:
        result = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite number") from error
    if not math.isfinite(result):
        raise ValueError(f"{name} must be a finite number")
    return result


def _vector2(value, name):
    try:
        if any(isinstance(item, (bool, np.bool_)) for item in np.asarray(value, dtype=object).flat):
            raise ValueError(f"{name} must be a finite 2-vector")
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite 2-vector") from error
    try:
        raw = np.asarray(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite 2-vector") from error
    if raw.shape != (2,) or raw.dtype.kind == "b":
        raise ValueError(f"{name} must be a finite 2-vector")
    try:
        result = raw.astype(np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} must be a finite 2-vector") from error
    if not np.isfinite(result).all():
        raise ValueError(f"{name} must be a finite 2-vector")
    return result


def _rotation2(value):
    try:
        raw = np.asarray(value)
    except (TypeError, ValueError) as error:
        raise ValueError("rotation_rows must be a proper 2D rotation") from error
    if raw.shape != (2, 2) or raw.dtype.kind == "b":
        raise ValueError("rotation_rows must be a proper 2D rotation")
    try:
        result = raw.astype(np.float64)
    except (TypeError, ValueError) as error:
        raise ValueError("rotation_rows must be a proper 2D rotation") from error
    if (
        not np.isfinite(result).all()
        or not np.allclose(result.T @ result, np.eye(2), atol=1e-6)
        or not math.isclose(float(np.linalg.det(result)), 1.0, abs_tol=1e-6)
    ):
        raise ValueError("rotation_rows must be a proper 2D rotation")
    return result


def _yaw_rotation(yaw):
    yaw = _finite(yaw, "robot_yaw_rad")
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return np.array(((cosine, -sine), (sine, cosine)), dtype=np.float64)


@dataclass(frozen=True)
class ReferenceCalibrationSample:
    qr_id: str
    centroid_training_xy: tuple[float, float]
    robot_training_xy: tuple[float, float]
    robot_yaw_rad: float
    score: float
    timestamp: float

    def __post_init__(self):
        if not isinstance(self.qr_id, str) or not self.qr_id.strip():
            raise ValueError("qr_id must be a non-empty string")
        centroid = _vector2(self.centroid_training_xy, "centroid_training_xy")
        robot = _vector2(self.robot_training_xy, "robot_training_xy")
        score = _finite(self.score, "score")
        if not 0.0 <= score <= 1.0:
            raise ValueError("score must be in [0, 1]")
        object.__setattr__(self, "centroid_training_xy", tuple(map(float, centroid)))
        object.__setattr__(self, "robot_training_xy", tuple(map(float, robot)))
        object.__setattr__(self, "robot_yaw_rad", _finite(self.robot_yaw_rad, "robot_yaw_rad"))
        object.__setattr__(self, "score", score)
        object.__setattr__(self, "timestamp", _finite(self.timestamp, "timestamp"))


@dataclass(frozen=True)
class RobotReferenceCalibration:
    version: str
    rotation_rows: tuple[tuple[float, float], tuple[float, float]]
    translation_m: tuple[float, float]
    body_centroid_offset_m: tuple[float, float]
    fit: dict

    def __post_init__(self):
        if not isinstance(self.version, str) or not self.version.strip():
            raise ValueError("version must be a non-empty string")
        rotation = _rotation2(self.rotation_rows)
        translation = _vector2(self.translation_m, "translation_m")
        offset = _vector2(self.body_centroid_offset_m, "body_centroid_offset_m")
        if not isinstance(self.fit, dict):
            raise ValueError("fit must be an object")
        object.__setattr__(self, "rotation_rows", tuple(tuple(map(float, row)) for row in rotation))
        object.__setattr__(self, "translation_m", tuple(map(float, translation)))
        object.__setattr__(self, "body_centroid_offset_m", tuple(map(float, offset)))
        object.__setattr__(self, "fit", deepcopy(self.fit))

    def apply(self, centroid_training_xy, robot_yaw_rad):
        centroid = _vector2(centroid_training_xy, "centroid_training_xy")
        rotation = np.asarray(self.rotation_rows, dtype=np.float64)
        translation = np.asarray(self.translation_m, dtype=np.float64)
        offset = np.asarray(self.body_centroid_offset_m, dtype=np.float64)
        return rotation @ centroid + translation - _yaw_rotation(robot_yaw_rad) @ offset

    def to_dict(self):
        return {
            "schema": SCHEMA,
            "version": self.version,
            "rotation_rows": [list(row) for row in self.rotation_rows],
            "translation_m": list(self.translation_m),
            "body_centroid_offset_m": list(self.body_centroid_offset_m),
            "fit": deepcopy(self.fit),
        }


def load_robot_reference_calibration(path):
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as error:
        raise ValueError("robot reference calibration must be valid JSON") from error
    if not isinstance(value, dict) or value.get("schema") != SCHEMA:
        raise ValueError("robot reference calibration schema is invalid")
    try:
        return RobotReferenceCalibration(
            version=value["version"],
            rotation_rows=value["rotation_rows"],
            translation_m=value["translation_m"],
            body_centroid_offset_m=value["body_centroid_offset_m"],
            fit=value.get("fit", {}),
        )
    except KeyError as error:
        raise ValueError(f"robot reference calibration is missing {error.args[0]}") from error


def _validated_samples(samples):
    try:
        values = list(samples)
    except TypeError as error:
        raise ValueError("samples must be an iterable of ReferenceCalibrationSample") from error
    if len(values) < 6:
        raise ValueError("at least 6 calibration samples are required")
    if not all(isinstance(sample, ReferenceCalibrationSample) for sample in values):
        raise ValueError("samples must contain ReferenceCalibrationSample values")
    positions = np.asarray([sample.robot_training_xy for sample in values], dtype=np.float64)
    unique_positions = np.unique(np.round(positions, decimals=9), axis=0)
    if len(unique_positions) < 3 or np.linalg.matrix_rank(
        unique_positions - np.mean(unique_positions, axis=0), tol=1e-6
    ) < 2:
        raise ValueError("calibration QR positions must contain at least 3 non-collinear points")
    yaws = np.asarray([sample.robot_yaw_rad for sample in values], dtype=np.float64)
    yaw_span = max(
        abs(math.atan2(math.sin(a - b), math.cos(a - b)))
        for a in yaws
        for b in yaws
    )
    if yaw_span < math.radians(45.0):
        raise ValueError("calibration yaw span must be at least 45 degrees")
    return values, float(yaw_span)


def _linear_fit_for_angle(samples, angle):
    correction = _yaw_rotation(angle)
    matrix_rows = []
    target_rows = []
    for sample in samples:
        yaw_rotation = _yaw_rotation(sample.robot_yaw_rad)
        centroid = np.asarray(sample.centroid_training_xy, dtype=np.float64)
        robot = np.asarray(sample.robot_training_xy, dtype=np.float64)
        target = robot - correction @ centroid
        matrix_rows.extend(
            (
                (1.0, 0.0, -yaw_rotation[0, 0], -yaw_rotation[0, 1]),
                (0.0, 1.0, -yaw_rotation[1, 0], -yaw_rotation[1, 1]),
            )
        )
        target_rows.extend(target)
    matrix = np.asarray(matrix_rows, dtype=np.float64)
    target = np.asarray(target_rows, dtype=np.float64)
    parameters, _, rank, _ = np.linalg.lstsq(matrix, target, rcond=None)
    if rank < 4:
        raise ValueError("calibration samples do not identify translation and body offset")
    residual = matrix @ parameters - target
    return float(np.mean(residual * residual)), parameters


def _fit_angle(samples):
    lower, upper = math.radians(-15.0), math.radians(15.0)
    grid = np.linspace(lower, upper, 601)
    scores = np.asarray([_linear_fit_for_angle(samples, angle)[0] for angle in grid])
    best = int(np.argmin(scores))
    left = grid[max(0, best - 1)]
    right = grid[min(len(grid) - 1, best + 1)]
    ratio = (math.sqrt(5.0) - 1.0) / 2.0
    c = right - ratio * (right - left)
    d = left + ratio * (right - left)
    fc = _linear_fit_for_angle(samples, c)[0]
    fd = _linear_fit_for_angle(samples, d)[0]
    for _ in range(80):
        if fc <= fd:
            right, d, fd = d, c, fc
            c = right - ratio * (right - left)
            fc = _linear_fit_for_angle(samples, c)[0]
        else:
            left, c, fc = c, d, fd
            d = left + ratio * (right - left)
            fd = _linear_fit_for_angle(samples, d)[0]
    angle = (left + right) / 2.0
    _, parameters = _linear_fit_for_angle(samples, angle)
    return float(angle), parameters


def evaluate_robot_reference_calibration(calibration, samples):
    if not isinstance(calibration, RobotReferenceCalibration):
        raise ValueError("calibration must be RobotReferenceCalibration")
    try:
        values = list(samples)
    except TypeError as error:
        raise ValueError("samples must be iterable") from error
    if not values or not all(isinstance(value, ReferenceCalibrationSample) for value in values):
        raise ValueError("samples must contain ReferenceCalibrationSample values")
    errors = []
    grouped = {}
    for sample in values:
        predicted = calibration.apply(sample.centroid_training_xy, sample.robot_yaw_rad)
        error = float(np.linalg.norm(predicted - np.asarray(sample.robot_training_xy)))
        errors.append(error)
        grouped.setdefault(sample.qr_id, []).append(error)
    array = np.asarray(errors, dtype=np.float64)
    per_qr = {
        qr_id: {
            "sample_count": len(qr_errors),
            "rmse_m": float(np.sqrt(np.mean(np.square(qr_errors)))),
            "max_error_m": float(max(qr_errors)),
        }
        for qr_id, qr_errors in sorted(grouped.items())
    }
    return {
        "sample_count": len(values),
        "qr_ids": sorted(grouped),
        "rmse_m": float(np.sqrt(np.mean(array * array))),
        "p95_error_m": float(np.percentile(array, 95.0)),
        "max_error_m": float(np.max(array)),
        "per_qr": per_qr,
    }


def fit_robot_reference_calibration(samples):
    values, yaw_span = _validated_samples(samples)
    angle, parameters = _fit_angle(values)
    correction = _yaw_rotation(angle)
    model = RobotReferenceCalibration(
        version="fitted-reference-v1",
        rotation_rows=tuple(tuple(map(float, row)) for row in correction),
        translation_m=(float(parameters[0]), float(parameters[1])),
        body_centroid_offset_m=(float(parameters[2]), float(parameters[3])),
        fit={},
    )
    evaluation = evaluate_robot_reference_calibration(model, values)
    report = {
        **evaluation,
        "yaw_span_deg": math.degrees(yaw_span),
        "correction_yaw_rad": angle,
        "correction_yaw_deg": math.degrees(angle),
        "rotation_determinant": float(np.linalg.det(correction)),
        "orthogonality_max_abs_error": float(
            np.max(np.abs(correction.T @ correction - np.eye(2)))
        ),
    }
    return RobotReferenceCalibration(
        version=model.version,
        rotation_rows=model.rotation_rows,
        translation_m=model.translation_m,
        body_centroid_offset_m=model.body_centroid_offset_m,
        fit=report,
    ), deepcopy(report)
