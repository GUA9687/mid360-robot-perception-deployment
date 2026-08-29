"""Immutable, audited floor-QR targets in the shared training_map frame."""

from dataclasses import asdict, dataclass
import math


@dataclass(frozen=True, slots=True)
class QrTarget:
    code_id: str
    label: str
    x_m: float
    y_m: float
    yaw_rad: float = 0.0


QR_TARGETS = (
    QrTarget("00000013", "QR13 · 原点", 0.0, 0.0),
    QrTarget("00000012", "QR12", 0.0, -1.0),
    QrTarget("00000011", "QR11", 0.0, -2.0),
    QrTarget("00000014", "QR14", -1.0, -2.0),
    QrTarget("00000017", "QR17", -2.0, -2.0),
    QrTarget("00000018", "QR18", -2.0, -1.0),
    QrTarget("00000021", "QR21", 0.0, 1.0),
)


def _validated_index():
    result = {}
    for target in QR_TARGETS:
        if not isinstance(target.code_id, str) or len(target.code_id) != 8 or not target.code_id.isdigit():
            raise RuntimeError("QR IDs must be unique eight-digit strings")
        if target.code_id in result:
            raise RuntimeError(f"duplicate QR ID: {target.code_id}")
        if not target.label.strip():
            raise RuntimeError("QR labels must be non-empty")
        if not all(math.isfinite(value) for value in (target.x_m, target.y_m, target.yaw_rad)):
            raise RuntimeError("QR coordinates must be finite")
        result[target.code_id] = target
    return result


_QR_BY_ID = _validated_index()


def get_qr_target(code_id):
    if isinstance(code_id, bool) or not isinstance(code_id, str):
        raise TypeError("code_id must be a string")
    try:
        return _QR_BY_ID[code_id]
    except KeyError as error:
        raise KeyError(f"unknown QR code: {code_id}") from error


def qr_targets_payload():
    return {
        "schema": "mid360-qr-targets-v1",
        "frame": "training_map",
        "targets": [asdict(target) for target in QR_TARGETS],
    }
