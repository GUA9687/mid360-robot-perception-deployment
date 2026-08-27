"""Offline, deterministic voxel foreground extraction for Livox point snapshots."""

import json
import sys
import importlib.util
from pathlib import Path

import numpy as np


def _validate_xyz_points(points):
    if not isinstance(points, np.ndarray) or points.dtype.names is None:
        raise ValueError("points must be a structured array with x, y, z fields")
    if not {"x", "y", "z"}.issubset(points.dtype.names):
        raise ValueError("points must be a structured array with x, y, z fields")


def _validate_settings(background_model, margin_voxels, min_range):
    if isinstance(margin_voxels, (bool, np.bool_)) or not isinstance(
        margin_voxels, (int, np.integer)
    ) or margin_voxels < 0:
        raise ValueError("margin_voxels must be a non-negative integer")
    try:
        min_range = float(min_range)
        voxel_size = float(background_model["voxel_size"])
        voxel_keys = np.asarray(background_model["voxel_keys"])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError("background model is malformed") from error
    if not np.isfinite(min_range) or min_range < 0:
        raise ValueError("min_range must be finite and non-negative")
    if not np.isfinite(voxel_size) or voxel_size <= 0:
        raise ValueError("background voxel_size must be finite and positive")
    if voxel_keys.ndim != 2 or voxel_keys.shape[1] != 3 or not np.issubdtype(
        voxel_keys.dtype, np.integer
    ):
        raise ValueError("background voxel_keys must be an (N, 3) integer array")
    int32_info = np.iinfo(np.int32)
    background = set()
    for raw_key in voxel_keys:
        key = tuple(int(component) for component in raw_key)
        if any(component < int32_info.min or component > int32_info.max for component in key):
            raise ValueError("background voxel key is outside int32 range")
        background.add(key)
    return background, voxel_size, int(margin_voxels), min_range


def foreground_mask(points, background_model, margin_voxels=1, min_range=0.05):
    """Return a mask for valid points not occupied by the nearby background."""
    _validate_xyz_points(points)
    background, voxel_size, margin_voxels, min_range = _validate_settings(
        background_model, margin_voxels, min_range
    )
    xyz = np.column_stack((points["x"], points["y"], points["z"])).astype(np.float64)
    valid = np.isfinite(xyz).all(axis=1)
    valid &= np.linalg.norm(xyz, axis=1) >= min_range
    mask = np.zeros(len(points), dtype=bool)
    if not np.any(valid):
        return mask

    with np.errstate(over="ignore", invalid="ignore"):
        quantized = np.floor(xyz[valid] / voxel_size)
    int32_info = np.iinfo(np.int32)
    if (
        not np.isfinite(quantized).all()
        or np.any(quantized < int32_info.min)
        or np.any(quantized > int32_info.max)
    ):
        raise ValueError("quantized voxel key is outside int32 range")
    keys = [tuple(int(component) for component in key) for key in quantized]
    if margin_voxels == 0:
        foreground = [key not in background for key in keys]
    else:
        foreground = [
            not any(
                (key[0] + dx, key[1] + dy, key[2] + dz) in background
                for dx in range(-margin_voxels, margin_voxels + 1)
                for dy in range(-margin_voxels, margin_voxels + 1)
                for dz in range(-margin_voxels, margin_voxels + 1)
            )
            for key in keys
        ]
    mask[valid] = foreground
    return mask


def extract_foreground(points, background_model, margin_voxels=1, min_range=0.05):
    """Return a dtype-preserving copy of points outside the background model."""
    return points[foreground_mask(points, background_model, margin_voxels, min_range)].copy()


def summarize_foreground(points):
    """Return JSON-safe foreground bounds, ignoring non-finite XYZ rows."""
    _validate_xyz_points(points)
    xyz = np.column_stack((points["x"], points["y"], points["z"])).astype(np.float64)
    finite = xyz[np.isfinite(xyz).all(axis=1)]
    if not len(finite):
        return {"point_count": 0, "center_median_xyz": None, "min_xyz": None, "max_xyz": None, "extent_xyz": None}
    minimum = np.min(finite, axis=0)
    maximum = np.max(finite, axis=0)
    return {
        "point_count": int(len(finite)),
        "center_median_xyz": np.median(finite, axis=0).tolist(),
        "min_xyz": minimum.tolist(),
        "max_xyz": maximum.tolist(),
        "extent_xyz": (maximum - minimum).tolist(),
    }


def save_foreground_npz(path, foreground_points, source_metadata, summary, background_path, margin_voxels):
    """Save foreground points and JSON-only provenance without pickle."""
    _validate_xyz_points(foreground_points)
    if foreground_points.dtype.hasobject:
        raise ValueError("foreground points must not contain object fields")
    metadata = {
        "source_metadata": source_metadata,
        "summary": summary,
        "background_path": str(background_path),
        "margin_voxels": int(margin_voxels),
    }
    np.savez_compressed(
        Path(path), points=foreground_points, metadata_json=np.array(json.dumps(metadata, ensure_ascii=False))
    )


def _load_background(path):
    """Load the sibling background module without requiring package installation."""
    module_path = Path(__file__).with_name("mid360_background.py")
    spec = importlib.util.spec_from_file_location("mid360_background", module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.load_background_npz(path)


def main(argv=None):
    """Run the offline foreground conversion CLI; no device access is performed."""
    arguments = list(sys.argv[1:] if argv is None else argv)
    if len(arguments) not in (4, 5):
        raise SystemExit("usage: CURRENT_NPZ BACKGROUND_NPZ OUTPUT_NPZ OUTPUT_JSON [MARGIN_VOXELS]")
    current_path, background_path, output_path, output_json_path = map(Path, arguments[:4])
    margin_voxels = int(arguments[4]) if len(arguments) == 5 else 1
    with np.load(current_path, allow_pickle=False) as loaded:
        current_points = loaded["points"].copy()
        source_metadata = json.loads(str(loaded["metadata_json"]))
    background_model = _load_background(background_path)
    foreground_points = extract_foreground(current_points, background_model, margin_voxels)
    summary = summarize_foreground(foreground_points)
    save_foreground_npz(output_path, foreground_points, source_metadata, summary, background_path, margin_voxels)
    report = {
        **summary,
        "current_path": str(current_path),
        "background_path": str(background_path),
        "output_path": str(output_path),
        "output_json_path": str(output_json_path),
        "input_point_count": int(len(current_points)),
        "foreground_ratio": float(len(foreground_points) / len(current_points)) if len(current_points) else 0.0,
        "voxel_size": background_model["voxel_size"],
        "margin_voxels": margin_voxels,
    }
    output_json_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
