"""Read-only multi-frame PointCloud2 capture and offline background creation."""

import json
from pathlib import Path
import socket
import struct
import sys
import time
import xmlrpc.client

import numpy as np

MODULE_DIRECTORY = Path(__file__).resolve().parent
if str(MODULE_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(MODULE_DIRECTORY))

from mid360_background import build_voxel_background, save_background_npz, valid_xyz_mask
from ros1_topic_probe import (
    POINTCLOUD2_MD5,
    decode_pointcloud_points,
    recv_exact,
    ros_header,
)

DEFAULT_EXPECTED_POINTS_PER_FRAME = 20_000
CAPTURE_MEMORY_CAP_BYTES = 512 * 1024 * 1024


def preflight_capture_memory(
    sample_count,
    points_per_frame,
    point_itemsize=26,
    memory_cap_bytes=CAPTURE_MEMORY_CAP_BYTES,
):
    """Return a deterministic three-buffer capture estimate or reject it above the cap."""
    for name, value in (
        ("sample_count", sample_count),
        ("points_per_frame", points_per_frame),
        ("point_itemsize", point_itemsize),
        ("memory_cap_bytes", memory_cap_bytes),
    ):
        if not isinstance(value, (int, np.integer)) or isinstance(value, bool) or value <= 0:
            raise ValueError(f"{name} must be a positive integer")
    raw_sequence_bytes = int(sample_count) * int(points_per_frame) * int(point_itemsize)
    estimated_peak_bytes = raw_sequence_bytes * 3
    if estimated_peak_bytes > memory_cap_bytes:
        raise ValueError(
            f"capture estimate {estimated_peak_bytes} bytes exceeds cap {memory_cap_bytes} bytes"
        )
    return {
        "allowed": True,
        "raw_sequence_bytes": raw_sequence_bytes,
        "estimated_peak_bytes": estimated_peak_bytes,
        "memory_cap_bytes": int(memory_cap_bytes),
    }


def pack_raw_sequence(frames, metadata):
    """Pack same-dtype structured frames and JSON-safe capture metadata."""
    frame_list = list(frames)
    metadata_list = list(metadata)
    if not frame_list:
        raise ValueError("frames must not be empty")
    if len(metadata_list) != len(frame_list):
        raise ValueError("metadata length must equal frame count")
    dtype = frame_list[0].dtype
    if dtype.names is None or any(frame.dtype != dtype for frame in frame_list):
        raise ValueError("frames must be same-dtype structured arrays")
    metadata_safe = json.loads(json.dumps(metadata_list, ensure_ascii=False))
    lengths = np.array([len(frame) for frame in frame_list], dtype=np.int64)
    offsets = np.concatenate((np.array([0], dtype=np.int64), np.cumsum(lengths)))
    return {
        "points": np.concatenate(frame_list),
        "frame_offsets": offsets,
        "metadata": metadata_safe,
    }


def unpack_raw_sequence(packed):
    """Restore frames from the pure representation returned by :func:`pack_raw_sequence`."""
    points = packed["points"]
    offsets = np.asarray(packed["frame_offsets"], dtype=np.int64)
    if offsets.ndim != 1 or len(offsets) == 0 or offsets[0] != 0 or offsets[-1] != len(points):
        raise ValueError("invalid frame_offsets")
    if np.any(offsets[1:] < offsets[:-1]):
        raise ValueError("frame_offsets must be non-decreasing")
    metadata = packed["metadata"]
    if not isinstance(metadata, list):
        raise ValueError("metadata must be a JSON-safe list")
    try:
        metadata = json.loads(json.dumps(metadata, ensure_ascii=False))
    except (TypeError, ValueError) as error:
        raise ValueError("metadata must be JSON-safe") from error
    if len(metadata) != len(offsets) - 1:
        raise ValueError("metadata length must equal reconstructed frame count")
    return {
        "frames": [points[start:end].copy() for start, end in zip(offsets[:-1], offsets[1:])],
        "metadata": metadata,
    }


def save_raw_sequence_npz(path, frames, metadata):
    """Save packed raw frames in an NPZ archive that does not require pickle."""
    packed = pack_raw_sequence(frames, metadata)
    np.savez_compressed(
        Path(path),
        points=packed["points"],
        frame_offsets=packed["frame_offsets"],
        metadata_json=np.array(json.dumps(packed["metadata"], ensure_ascii=False)),
    )


def load_raw_sequence_npz(path):
    """Load exact raw structured frames and per-frame metadata without pickle."""
    try:
        with np.load(Path(path), allow_pickle=False) as loaded:
            packed = {
                "points": loaded["points"].copy(),
                "frame_offsets": loaded["frame_offsets"].copy(),
                "metadata": json.loads(str(loaded["metadata_json"])),
            }
    except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        raise ValueError("invalid raw sequence archive") from error
    return unpack_raw_sequence(packed)


def capture_pointcloud_frames(
    node_uri,
    topic,
    sample_count,
    *,
    server_proxy_factory=xmlrpc.client.ServerProxy,
    connect=socket.create_connection,
    clock=time.monotonic,
    decode=decode_pointcloud_points,
):
    """Capture one memory-bounded batch from an existing ROS1 publisher."""
    if isinstance(sample_count, bool) or not isinstance(sample_count, (int, np.integer)):
        raise ValueError("sample_count must be a positive integer")
    sample_count = int(sample_count)
    if sample_count <= 0:
        raise ValueError("sample_count must be a positive integer")
    preflight_capture_memory(sample_count, DEFAULT_EXPECTED_POINTS_PER_FRAME)
    sock = None
    try:
        response = server_proxy_factory(str(node_uri)).requestTopic(
            "/codex_readonly_background_capture", str(topic), [["TCPROS"]]
        )
        if response[0] != 1 or response[2][0] != "TCPROS":
            raise RuntimeError(f"requestTopic failed: {response!r}")
        _, host, port = response[2]
        sock = connect((host, int(port)), timeout=5)
        sock.settimeout(5)
        sock.sendall(ros_header({
            "callerid": "/codex_readonly_background_capture",
            "md5sum": POINTCLOUD2_MD5,
            "topic": str(topic),
            "type": "sensor_msgs/PointCloud2",
            "tcp_nodelay": "1",
        }))
        publisher_header_length = struct.unpack("<I", recv_exact(sock, 4))[0]
        recv_exact(sock, publisher_header_length)
        frames, metadata, times = [], [], []
        observed_max_points_per_frame = DEFAULT_EXPECTED_POINTS_PER_FRAME
        for _ in range(sample_count):
            payload_size = struct.unpack("<I", recv_exact(sock, 4))[0]
            payload = recv_exact(sock, payload_size)
            frame_metadata, points = decode(payload)
            received_at = float(clock())
            observed_max_points_per_frame = max(
                observed_max_points_per_frame, len(points)
            )
            preflight_capture_memory(
                sample_count, observed_max_points_per_frame, points.dtype.itemsize
            )
            frames.append(points)
            metadata.append({**frame_metadata, "receive_monotonic_s": received_at})
            times.append(received_at)
        intervals = [later - earlier for earlier, later in zip(times, times[1:])]
        rate = (
            len(intervals) / sum(intervals)
            if intervals and sum(intervals) > 0
            else None
        )
        return {
            "frames": frames,
            "metadata": metadata,
            "receive_times": times,
            "capture_rate_hz": rate,
            "min_interval_s": min(intervals) if intervals else None,
            "max_interval_s": max(intervals) if intervals else None,
            "transport": {"host": host, "port": int(port)},
        }
    finally:
        if sock is not None:
            sock.close()


def main(argv=None):
    """Capture exactly the requested messages through the existing read-only topic path."""
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 5:
        raise SystemExit("usage: NODE_URI TOPIC SAMPLE_COUNT RAW_SEQUENCE_NPZ BACKGROUND_NPZ")
    node_uri, topic, sample_count_text, raw_path, background_path = args
    sample_count = int(sample_count_text)
    if sample_count <= 0:
        raise ValueError("SAMPLE_COUNT must be positive")
    result = capture_pointcloud_frames(node_uri, topic, sample_count)
    frames = result["frames"]
    metadata = result["metadata"]
    try:
        save_raw_sequence_npz(raw_path, frames, metadata)
        model = build_voxel_background(frames)
        save_background_npz(background_path, model)
        valid_points = sum(int(valid_xyz_mask(frame, 0.05).sum()) for frame in frames)
        actual_budget = preflight_capture_memory(1, sum(len(frame) for frame in frames), frames[0].dtype.itemsize)
        print(json.dumps({
            "capture_rate_hz": result["capture_rate_hz"],
            "frame_count": len(frames),
            "total_points": sum(len(frame) for frame in frames),
            "raw_valid_points": valid_points,
            "raw_sequence_bytes": actual_budget["raw_sequence_bytes"],
            "estimated_peak_bytes": actual_budget["estimated_peak_bytes"],
            "unique_kept_voxels": len(model["voxel_keys"]),
            "threshold_count": model["threshold_count"],
            "raw_sequence_npz": str(raw_path),
            "background_npz": str(background_path),
        }, ensure_ascii=False))
    finally:
        frames.clear()


if __name__ == "__main__":
    main()
