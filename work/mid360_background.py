"""Deterministic, offline voxel background construction for Livox point frames."""

import math
from pathlib import Path

import numpy as np


def valid_xyz_mask(points, min_range):
    """Return the finite, sufficiently distant XYZ points in one structured frame."""
    xyz = np.column_stack((points["x"], points["y"], points["z"]))
    return np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) >= min_range)


def build_voxel_background(
    frames, voxel_size=0.05, min_presence_ratio=0.7, min_range=0.05
):
    """Create a static occupancy model from per-frame voxel presence."""
    try:
        voxel_size = float(voxel_size)
        min_presence_ratio = float(min_presence_ratio)
        min_range = float(min_range)
    except (TypeError, ValueError) as error:
        raise ValueError("voxel settings must be finite numbers") from error
    if not np.isfinite(voxel_size) or not np.isfinite(min_range):
        raise ValueError("voxel_size and min_range must be finite")
    if voxel_size <= 0:
        raise ValueError("voxel_size must be positive")
    if not np.isfinite(min_presence_ratio) or not 0 < min_presence_ratio <= 1:
        raise ValueError("min_presence_ratio must be in (0, 1]")
    if min_range < 0:
        raise ValueError("min_range must be non-negative")

    frame_list = list(frames)
    if not frame_list:
        raise ValueError("frames must not be empty")

    presence = {}
    for frame in frame_list:
        if frame.dtype.names is None or not {"x", "y", "z"}.issubset(frame.dtype.names):
            raise ValueError("each frame must be a structured array with x, y, z fields")
        mask = valid_xyz_mask(frame, min_range)
        xyz = np.column_stack((frame["x"][mask], frame["y"][mask], frame["z"][mask]))
        quantized = np.floor(xyz / voxel_size)
        int32_info = np.iinfo(np.int32)
        if np.any(quantized < int32_info.min) or np.any(quantized > int32_info.max):
            raise ValueError("quantized voxel key is outside int32 range")
        frame_voxels = {tuple(key) for key in quantized.astype(np.int32)}
        for key in frame_voxels:
            presence[key] = presence.get(key, 0) + 1

    frame_count = len(frame_list)
    threshold_count = math.ceil(frame_count * min_presence_ratio)
    kept = sorted((key, count) for key, count in presence.items() if count >= threshold_count)
    voxel_keys = np.array([key for key, _ in kept], dtype=np.int32).reshape(-1, 3)
    presence_counts = np.array([count for _, count in kept], dtype=np.int32)
    return {
        "voxel_keys": voxel_keys,
        "presence_counts": presence_counts,
        "frame_count": frame_count,
        "threshold_count": threshold_count,
        "voxel_size": voxel_size,
        "min_presence_ratio": min_presence_ratio,
        "min_range": min_range,
    }


def save_background_npz(path, model):
    """Write a background model without object arrays or pickle."""
    np.savez_compressed(
        Path(path),
        voxel_keys=np.asarray(model["voxel_keys"], dtype=np.int32),
        presence_counts=np.asarray(model["presence_counts"], dtype=np.int32),
        frame_count=np.array(model["frame_count"], dtype=np.int64),
        threshold_count=np.array(model["threshold_count"], dtype=np.int64),
        voxel_size=np.array(model["voxel_size"], dtype=np.float64),
        min_presence_ratio=np.array(model["min_presence_ratio"], dtype=np.float64),
        min_range=np.array(model["min_range"], dtype=np.float64),
    )


def load_background_npz(path):
    """Load a background model previously saved by :func:`save_background_npz`."""
    with np.load(Path(path), allow_pickle=False) as loaded:
        return {
            "voxel_keys": loaded["voxel_keys"].astype(np.int32, copy=True),
            "presence_counts": loaded["presence_counts"].astype(np.int32, copy=True),
            "frame_count": int(loaded["frame_count"]),
            "threshold_count": int(loaded["threshold_count"]),
            "voxel_size": float(loaded["voxel_size"]),
            "min_presence_ratio": float(loaded["min_presence_ratio"]),
            "min_range": float(loaded["min_range"]),
        }
