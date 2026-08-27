import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def resolve_frame_id(metadata):
    """Return the frame ID from flat or derived snapshot metadata."""
    frame_id = metadata.get("frame_id")
    if isinstance(frame_id, str) and frame_id.strip():
        return frame_id

    source_metadata = metadata.get("source_metadata")
    if isinstance(source_metadata, dict):
        frame_id = source_metadata.get("frame_id")
        if isinstance(frame_id, str) and frame_id.strip():
            return frame_id

    return "unknown"


def prepare_plot_arrays(points, color_mode):
    xyz = np.column_stack((points["x"], points["y"], points["z"])).astype(
        np.float64,
        copy=False,
    )
    finite = np.isfinite(xyz).all(axis=1)
    xyz = xyz[finite]
    filtered = points[finite]
    if color_mode == "height":
        return xyz, xyz[:, 2], "height z (m)"
    if color_mode == "range":
        return xyz, np.linalg.norm(xyz, axis=1), "distance (m)"
    if color_mode == "intensity":
        return xyz, filtered["intensity"].astype(np.float64), "intensity"
    if color_mode == "timestamp":
        stamps = filtered["timestamp"].astype(np.float64)
        return xyz, stamps - stamps.min(), "point age from first point"
    raise ValueError(f"unsupported color mode: {color_mode}")


def main():
    parser = argparse.ArgumentParser(description="View a Mid-360 NPZ snapshot")
    parser.add_argument("snapshot", type=Path)
    parser.add_argument(
        "--color",
        choices=("height", "range", "intensity", "timestamp"),
        default="height",
    )
    parser.add_argument("--max-points", type=int, default=30000)
    parser.add_argument("--point-size", type=float, default=0.7)
    parser.add_argument("--save", type=Path)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()

    with np.load(args.snapshot, allow_pickle=False) as loaded:
        points = loaded["points"]
        metadata = json.loads(str(loaded["metadata_json"]))
    xyz, colors, color_label = prepare_plot_arrays(points, args.color)
    if len(xyz) > args.max_points:
        indices = np.linspace(0, len(xyz) - 1, args.max_points, dtype=np.int64)
        xyz = xyz[indices]
        colors = colors[indices]

    figure = plt.figure(figsize=(12, 9))
    axis = figure.add_subplot(111, projection="3d")
    scatter = axis.scatter(
        xyz[:, 0],
        xyz[:, 1],
        xyz[:, 2],
        c=colors,
        s=args.point_size,
        cmap="turbo",
        linewidths=0,
    )
    axis.set_xlabel("X (m)")
    axis.set_ylabel("Y (m)")
    axis.set_zlabel("Z (m)")
    axis.set_title(
        f"Mid-360 {resolve_frame_id(metadata)} | {len(points)} points | color={args.color}"
    )
    colorbar = figure.colorbar(scatter, ax=axis, pad=0.08, shrink=0.7)
    colorbar.set_label(color_label)

    minimum = xyz.min(axis=0)
    maximum = xyz.max(axis=0)
    center = (minimum + maximum) / 2.0
    radius = max(float((maximum - minimum).max()) / 2.0, 0.1)
    axis.set_xlim(center[0] - radius, center[0] + radius)
    axis.set_ylim(center[1] - radius, center[1] + radius)
    axis.set_zlim(center[2] - radius, center[2] + radius)
    axis.set_box_aspect((1, 1, 1))
    figure.tight_layout()

    if args.save is not None:
        args.save.parent.mkdir(parents=True, exist_ok=True)
        figure.savefig(args.save, dpi=180)
        print(f"saved={args.save.resolve()}")
    print(
        f"points={len(points)} displayed={len(xyz)} color={args.color} "
        f"x=[{minimum[0]:.3f},{maximum[0]:.3f}] "
        f"y=[{minimum[1]:.3f},{maximum[1]:.3f}] "
        f"z=[{minimum[2]:.3f},{maximum[2]:.3f}]"
    )
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
