"""Deterministic offline evaluation for two static Mid-360 robot recordings."""

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys

import numpy as np


MODULE_DIRECTORY = Path(__file__).resolve().parent
if str(MODULE_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(MODULE_DIRECTORY))

from mid360_background import load_background_npz
from mid360_rerun_pipeline import (
    SlidingPointWindow,
    iter_offline_sequence,
    load_ground_transform,
    prepare_frame_layers,
)
from mid360_robot_tracking import (
    RobotPointWindow,
    RobotTracker,
    RobotTrackingConfig,
    RobotTrackingMetrics,
    TrackState,
    process_robot_frame,
)


WORKSPACE_DIRECTORY = MODULE_DIRECTORY.parent
POINTCLOUD_DIRECTORY = WORKSPACE_DIRECTORY / "outputs" / "pointcloud"


def _seed(motion, key):
    try:
        center = np.asarray(motion[key]["center_median_xyz_m"], dtype=np.float64)
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"motion JSON is missing finite {key} center") from error
    if center.shape != (3,) or not np.isfinite(center).all():
        raise ValueError(f"motion JSON is missing finite {key} center")
    return center[:2].copy()


def require_expected_frame_count(metrics, expected=100):
    """Reject partial or unexpected evaluation archives."""
    if metrics.get("total_frames") != expected:
        raise ValueError(f"evaluation requires exactly {expected} frames")


def _planar_span(centers):
    if not centers:
        return None, None
    array = np.asarray(centers, dtype=np.float64)
    spread = np.percentile(array, 95.0, axis=0) - np.percentile(array, 5.0, axis=0)
    return spread.tolist(), float(np.linalg.norm(spread[:2]))


def evaluate_one_sequence(
    path,
    initial_xy,
    *,
    background_path,
    transform_path,
    config=None,
):
    """Run the pure tracking pipeline on one local saved sequence."""
    config = RobotTrackingConfig() if config is None else config
    if not isinstance(config, RobotTrackingConfig):
        raise ValueError("config must be RobotTrackingConfig")
    background = load_background_npz(background_path)
    transform = load_ground_transform(transform_path)
    dense_window = SlidingPointWindow(config.window_seconds)
    tracker = RobotTracker(initial_xy, config)
    robot_window = RobotPointWindow(config.window_seconds)
    metrics = RobotTrackingMetrics()
    measurement_centers = []
    for _, receive_time, points, _ in iter_offline_sequence(path):
        _, _, foreground_world = prepare_frame_layers(
            points, background, transform, dense_window, receive_time
        )
        output = process_robot_frame(
            foreground_world, receive_time, tracker, robot_window, config
        )
        metrics.update(output)
        if (
            output.track.state is TrackState.TRACKING
            and len(output.track.current_points_xyz)
        ):
            measurement_centers.append(
                np.median(output.track.current_points_xyz, axis=0).astype(np.float64)
            )
    summary = metrics.summary()
    raw_spread, raw_planar_span = _planar_span(measurement_centers)
    summary["raw_measurement_center_p95_minus_p05_xyz_m"] = raw_spread
    summary["raw_measurement_planar_span_m"] = raw_planar_span
    filtered_span = summary["planar_center_span_m"]
    summary["planar_span_improvement_ratio"] = (
        None
        if raw_planar_span in (None, 0.0) or filtered_span is None
        else float(1.0 - filtered_span / raw_planar_span)
    )
    return summary


def static_acceptance(before, after, gate_m):
    """Return every static threshold separately and a transparent overall result."""
    before_raw = before.get("raw_measurement_planar_span_m")
    before_filtered = before.get("planar_center_span_m")
    before_improved = (
        before_raw is not None
        and before_raw > 0
        and before_filtered is not None
        and before_filtered <= before_raw * 0.80
    )
    checks = {
        "before_tracking_coverage_at_least_0_90": before.get(
            "tracking_coverage", 0.0
        )
        >= 0.90,
        "after_tracking_coverage_at_least_0_90": after.get(
            "tracking_coverage", 0.0
        )
        >= 0.90,
        "before_max_jump_within_gate": before.get("max_planar_jump_m", np.inf)
        <= gate_m,
        "after_max_jump_within_gate": after.get("max_planar_jump_m", np.inf)
        <= gate_m,
        "before_span_improved_at_least_20_percent": before_improved,
        "after_planar_span_at_most_0_05_m": after.get(
            "planar_center_span_m", np.inf
        )
        <= 0.05,
        "before_speed_median_at_most_0_15_mps": before.get(
            "speed_median_mps", np.inf
        )
        <= 0.15,
        "after_speed_median_at_most_0_15_mps": after.get(
            "speed_median_mps", np.inf
        )
        <= 0.15,
        "before_compensated_center_error_p95_at_most_0_05_m": before.get(
            "compensated_center_error_p95_m", np.inf
        )
        <= 0.05,
        "after_compensated_center_error_p95_at_most_0_05_m": after.get(
            "compensated_center_error_p95_m", np.inf
        )
        <= 0.05,
        "before_seed_offset_at_most_0_10_m": before.get(
            "tracked_center_seed_offset_m", np.inf
        )
        <= 0.10,
        "after_seed_offset_at_most_0_10_m": after.get(
            "tracked_center_seed_offset_m", np.inf
        )
        <= 0.10,
    }
    checks["overall_static_acceptance"] = bool(all(checks.values()))
    return checks


def evaluate_static_sequences(
    before_path,
    after_path,
    motion_path,
    background_path,
    transform_path,
    *,
    config=None,
    sequence_runner=evaluate_one_sequence,
    expected_frames=100,
):
    """Evaluate exact before/after archives with their recorded position seeds."""
    try:
        motion = json.loads(Path(motion_path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise ValueError("invalid motion JSON") from error
    before_seed = _seed(motion, "before_move")
    after_seed = _seed(motion, "after_move")
    config = RobotTrackingConfig() if config is None else config
    runner_kwargs = {
        "background_path": Path(background_path),
        "transform_path": Path(transform_path),
        "config": config,
    }
    before = sequence_runner(Path(before_path), before_seed, **runner_kwargs)
    after = sequence_runner(Path(after_path), after_seed, **runner_kwargs)
    require_expected_frame_count(before, expected_frames)
    require_expected_frame_count(after, expected_frames)
    for metrics, seed in ((before, before_seed), (after, after_seed)):
        center = metrics.get("filtered_center_median_xyz_m")
        if center is None:
            metrics["tracked_center_seed_offset_m"] = None
        else:
            center = np.asarray(center, dtype=np.float64)
            if center.shape != (3,) or not np.isfinite(center).all():
                raise ValueError("filtered center median must be finite XYZ")
            metrics["tracked_center_seed_offset_m"] = float(
                np.linalg.norm(center[:2] - seed)
            )
    return {
        "schema": "mid360-static-tracking-evaluation-v1",
        "configuration": asdict(config),
        "acceptance_thresholds": {
            "tracking_coverage_min": 0.90,
            "max_planar_jump_m": config.association_gate_m,
            "before_span_improvement_min_ratio": 0.20,
            "after_planar_span_max_m": 0.05,
            "static_speed_median_max_mps": 0.15,
            "compensated_center_error_p95_max_m": 0.05,
            "tracked_center_seed_offset_max_m": 0.10,
        },
        "sequences": {
            "before": {"source": Path(before_path).name, "initial_xy_m": before_seed.tolist(), **before},
            "after": {"source": Path(after_path).name, "initial_xy_m": after_seed.tolist(), **after},
        },
        "acceptance": static_acceptance(
            before, after, gate_m=config.association_gate_m
        ),
    }


def save_report(path, report):
    """Write deterministic UTF-8 JSON with a single trailing newline."""
    Path(path).write_text(
        json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--before",
        type=Path,
        default=POINTCLOUD_DIRECTORY / "mid360_robot_clean_10s_frames.npz",
    )
    parser.add_argument(
        "--after",
        type=Path,
        default=POINTCLOUD_DIRECTORY / "mid360_robot_moved_10s_frames.npz",
    )
    parser.add_argument(
        "--motion",
        type=Path,
        default=POINTCLOUD_DIRECTORY / "mid360_robot_motion_confirmation_world.json",
    )
    parser.add_argument(
        "--background",
        type=Path,
        default=POINTCLOUD_DIRECTORY / "mid360_empty_background_10cm_p50.npz",
    )
    parser.add_argument(
        "--transform",
        type=Path,
        default=POINTCLOUD_DIRECTORY / "mid360_ground_frame_transform.json",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=POINTCLOUD_DIRECTORY / "mid360_robot_tracking_static_metrics.json",
    )
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    report = evaluate_static_sequences(
        args.before,
        args.after,
        args.motion,
        args.background,
        args.transform,
    )
    save_report(args.output, report)
    print(json.dumps(report, ensure_ascii=False, sort_keys=True))
    return report


if __name__ == "__main__":
    main()
