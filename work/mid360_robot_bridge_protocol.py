"""Bounded JSONL protocol shared by the Windows controller and ROS bridge."""

import json
import math


COMMAND_KINDS = {
    "heartbeat", "external_pose", "region_reloc", "goto", "stop_navigation", "manual_velocity", "manual_velocity_stop",
    "stop_external_pose", "disable", "enable", "shutdown", "telemetry", "result",
}
POSE_FIELDS = {"external_pose": ("x", "y", "theta", "score"), "region_reloc": ("x", "y", "theta")}


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be numeric")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


def _validate(message):
    if not isinstance(message, dict):
        raise ValueError("message must be a JSON object")
    kind = message.get("kind")
    if kind not in COMMAND_KINDS:
        raise ValueError("unknown message kind")
    if kind in POSE_FIELDS:
        for field in POSE_FIELDS[kind]:
            _number(message.get(field), field)
    if kind == "external_pose" and not 0.0 <= float(message["score"]) <= 1.0:
        raise ValueError("score must be in 0..1")
    if kind == "goto":
        code_id, pose = message.get("code_id"), message.get("pose")
        if not isinstance(code_id, str) or len(code_id) != 8 or not code_id.isdigit():
            raise ValueError("goto code_id must be an eight-digit string")
        if not isinstance(pose, list) or len(pose) != 3:
            raise ValueError("goto pose must contain three numbers")
        for index, value in enumerate(pose):
            _number(value, f"pose[{index}]")
    if kind == "manual_velocity":
        if set(message)!={"kind","sequence","linear_x_mps","angular_z_radps","valid_for_s"}:raise ValueError("manual_velocity fields are invalid")
        if isinstance(message.get("sequence"),bool) or not isinstance(message.get("sequence"),int):raise ValueError("sequence must be an integer")
        linear=_number(message.get("linear_x_mps"),"linear_x_mps");angular=_number(message.get("angular_z_radps"),"angular_z_radps");valid=_number(message.get("valid_for_s"),"valid_for_s")
        if abs(linear)>.08 or abs(angular)>.12 or not 0<valid<=.25:raise ValueError("manual velocity exceeds limits")
    if "seq" in message and (isinstance(message["seq"], bool) or not isinstance(message["seq"], int)):
        raise ValueError("seq must be an integer")
    return message


def decode_message(line, *, max_bytes=8192):
    if isinstance(line, str):
        raw = line.encode("utf-8")
    elif isinstance(line, (bytes, bytearray)):
        raw = bytes(line)
    else:
        raise TypeError("line must be bytes or str")
    if not raw or len(raw) > max_bytes:
        raise ValueError("message is empty or oversized")
    try:
        message = json.loads(raw.decode("utf-8"), parse_constant=lambda value: (_ for _ in ()).throw(ValueError(value)))
    except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as error:
        raise ValueError("invalid JSON message") from error
    return _validate(message)


def encode_message(kind, payload=None):
    message = {"kind": kind, **({} if payload is None else dict(payload))}
    _validate(message)
    raw = json.dumps(message, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8") + b"\n"
    if len(raw) > 8192:
        raise ValueError("message is oversized")
    return raw
