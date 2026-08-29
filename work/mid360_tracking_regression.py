"""Replay mount-v2 dynamic archives and reject false high-confidence tracks."""

import argparse
import json
from pathlib import Path
import time

import numpy as np
import psutil

try:
    from mid360_background import load_background_npz
    from mid360_candidate_providers import GridComponentCandidateProvider
    from mid360_identity_association import IdentityAwareRobotTracker
    from mid360_rerun_pipeline import (
        SlidingPointWindow,
        iter_offline_sequence,
        load_ground_transform,
        prepare_frame_layers,
    )
    from mid360_robot_tracking import RobotTrackingConfig, TrackState
    from mid360_stonesoup_tracking import StoneSoupTrackingConfig
except ModuleNotFoundError:
    from work.mid360_background import load_background_npz
    from work.mid360_candidate_providers import GridComponentCandidateProvider
    from work.mid360_identity_association import IdentityAwareRobotTracker
    from work.mid360_rerun_pipeline import (
        SlidingPointWindow,
        iter_offline_sequence,
        load_ground_transform,
        prepare_frame_layers,
    )
    from work.mid360_robot_tracking import RobotTrackingConfig, TrackState
    from work.mid360_stonesoup_tracking import StoneSoupTrackingConfig


MODULE_DIRECTORY = Path(__file__).resolve().parent
DEFAULT_ARTIFACT_ROOT = MODULE_DIRECTORY.parent / "outputs" / "pointcloud"


def evaluate_route_acceptance(metrics, route_distance_m):
    """Return an explicit verdict that cannot accept centimeter-scale false motion."""
    span = metrics.get("planar_center_span_m")
    if span is None or span < min(1.50, float(route_distance_m) * 0.25):
        return {"accepted": False, "reason": "STATIC_IDENTITY_LOCK"}
    if int(metrics.get("prior_samples", 0)) == 0:
        return {
            "accepted": False,
            "reason": "NEEDS_SYNCHRONIZED_PRIOR_CAPTURE",
        }
    checks = {
        "tracking_coverage": float(metrics.get("tracking_coverage", 0.0)) >= 0.99,
        "planar_span": float(span) >= 1.50,
        "max_jump": float(metrics.get("max_planar_jump_m", np.inf)) <= 0.15,
        "final_target_error": float(
            metrics.get("final_target_error_m", np.inf)
        )
        <= 0.30,
    }
    return {
        "accepted": bool(all(checks.values())),
        "reason": "PASS" if all(checks.values()) else "THRESHOLDS_FAILED",
        "checks": checks,
    }


def _load_map_transform(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    rotation = np.asarray(data["rotation_training_from_ground_rows"], dtype=np.float64)
    translation = np.asarray(data["translation_training_from_ground_m"], dtype=np.float64)
    if rotation.shape != (2, 2) or translation.shape != (2,):
        raise ValueError("invalid ground-to-training map transform")
    return rotation, translation


def _training_to_ground(training_xy, rotation, translation):
    return rotation.T @ (np.asarray(training_xy, dtype=np.float64) - translation)


def _ground_to_training(ground_xy, rotation, translation):
    return rotation @ np.asarray(ground_xy, dtype=np.float64) + translation


def replay_route(
    sequence_path,
    start_training_xy,
    target_training_xy,
    *,
    background_path,
    ground_transform_path,
    map_transform_path,
):
    """Replay one historical lidar-only leg through tracker v2 without inventing priors."""
    rotation, translation = _load_map_transform(map_transform_path)
    seed = _training_to_ground(start_training_xy, rotation, translation)
    background = load_background_npz(background_path)
    transform = load_ground_transform(ground_transform_path)
    robot_config = RobotTrackingConfig()
    provider = GridComponentCandidateProvider(robot_config)
    tracker = IdentityAwareRobotTracker(seed, StoneSoupTrackingConfig())
    dense_window = SlidingPointWindow(robot_config.window_seconds)
    centers = []
    state_counts = {state.name: 0 for state in TrackState}
    processing_ms = []
    frame_count = 0
    process = psutil.Process()
    peak_bytes = process.memory_info().rss
    for _, receive_time, points, _ in iter_offline_sequence(sequence_path):
        started = time.perf_counter()
        _, _, foreground_world = prepare_frame_layers(
            points, background, transform, dense_window, receive_time
        )
        result = tracker.step(
            receive_time, provider.generate(foreground_world), prior=None
        )
        processing_ms.append((time.perf_counter() - started) * 1000.0)
        peak_bytes = max(peak_bytes, process.memory_info().rss)
        state_counts[result.state.name] += 1
        frame_count += 1
        if result.state is TrackState.TRACKING and result.position_xyz is not None:
            centers.append(result.position_xyz.copy())

    array = np.asarray(centers, dtype=np.float64)
    if len(array):
        spread = np.percentile(array[:, :2], 95.0, axis=0) - np.percentile(
            array[:, :2], 5.0, axis=0
        )
        span = float(np.linalg.norm(spread))
        jumps = np.linalg.norm(np.diff(array[:, :2], axis=0), axis=1)
        max_jump = float(jumps.max()) if len(jumps) else 0.0
        final_training = _ground_to_training(array[-1, :2], rotation, translation)
        final_error = float(
            np.linalg.norm(final_training - np.asarray(target_training_xy, dtype=np.float64))
        )
    else:
        span = None
        max_jump = None
        final_error = None
    tracking_frames = state_counts[TrackState.TRACKING.name]
    return {
        "source": str(sequence_path),
        "frame_count": frame_count,
        "state_counts": state_counts,
        "tracking_coverage": tracking_frames / frame_count if frame_count else 0.0,
        "planar_center_span_m": span,
        "max_planar_jump_m": max_jump,
        "final_target_error_m": final_error,
        "identity_uncertain_frames": state_counts[TrackState.IDENTITY_UNCERTAIN.name],
        "prior_samples": 0,
        "processing_ms_p50": float(np.percentile(processing_ms, 50.0)),
        "processing_ms_p95": float(np.percentile(processing_ms, 95.0)),
        "peak_rss_bytes": int(peak_bytes),
    }


ROUTES = (
    ("QR13->QR17", "mount_v2_dynamic_leg1_qr13_to_qr17_220frames.npz", (0, 0), (-2, -2)),
    ("QR17->QR21", "mount_v2_dynamic_leg2_qr17_to_qr21_260frames.npz", (-2, -2), (0, 1)),
    ("QR21->QR11", "mount_v2_dynamic_leg3_qr21_to_qr11_230frames.npz", (0, 1), (0, -2)),
    ("QR11->QR18", "mount_v2_dynamic_leg4_qr11_to_qr18_220frames.npz", (0, -2), (-2, -1)),
)


def run_regression(artifact_root):
    artifact_root = Path(artifact_root)
    common = {
        "background_path": artifact_root / "mount_v2_empty_background_10cm_p50.npz",
        "ground_transform_path": artifact_root / "mount_v2_ground_frame_transform.json",
        "map_transform_path": artifact_root / "mount_v2_ground_to_training_map_transform.json",
    }
    routes = {}
    for name, filename, start, target in ROUTES:
        metrics = replay_route(artifact_root / filename, start, target, **common)
        distance = float(np.linalg.norm(np.asarray(target) - np.asarray(start)))
        routes[name] = {
            **metrics,
            "route_distance_m": distance,
            "acceptance": evaluate_route_acceptance(metrics, distance),
        }
    accepted = all(route["acceptance"]["accepted"] for route in routes.values())
    return {
        "schema": "mid360-tracker-v2-regression-v1",
        "tracker_backend": "stonesoup-v2",
        "candidate_provider": "grid",
        "historical_archives_have_robot_location_prior": False,
        "routes": routes,
        "accepted": accepted,
        "status": "PASS" if accepted else "NEEDS_SYNCHRONIZED_PRIOR_CAPTURE",
    }


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--artifact-root", type=Path, default=DEFAULT_ARTIFACT_ROOT)
    parser.add_argument("--output", type=Path, required=True)
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    report = run_regression(args.artifact_root)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(report, ensure_ascii=False, sort_keys=True))
    return report


if __name__ == "__main__":
    main()
