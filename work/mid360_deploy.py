"""User-facing deployment commands for a new Mid-360 monitoring site."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import statistics
import sys
import uuid
import xmlrpc.client

import numpy as np

try:
    from ros1_topic_probe import probe_pointcloud
    from ros1_background_capture import (
        capture_pointcloud_frames,
        load_raw_sequence_npz,
        save_raw_sequence_npz,
    )
    from mid360_background import (
        build_voxel_background,
        load_background_npz,
        save_background_npz,
        valid_xyz_mask,
    )
    from mid360_ground_calibration import calibrate_ground, transform_points
    from mid360_map_calibration import (
        MapReference,
        extract_position_specific_target_centers,
        fit_map_calibration,
    )
    from mid360_coverage import CoverageCapture, analyze_robot_coverage
    from mid360_foreground import foreground_mask
    from mid360_robot_samples import (
        RobotSampleWindow,
        build_robot_identity_model,
        select_candidate_features,
        wrap_angle,
    )
    from mid360_rerun_pipeline import load_ground_transform, transform_xyz
except ModuleNotFoundError:
    from work.ros1_topic_probe import probe_pointcloud
    from work.ros1_background_capture import (
        capture_pointcloud_frames,
        load_raw_sequence_npz,
        save_raw_sequence_npz,
    )
    from work.mid360_background import (
        build_voxel_background,
        load_background_npz,
        save_background_npz,
        valid_xyz_mask,
    )
    from work.mid360_ground_calibration import calibrate_ground, transform_points
    from work.mid360_map_calibration import (
        MapReference,
        extract_position_specific_target_centers,
        fit_map_calibration,
    )
    from work.mid360_coverage import CoverageCapture, analyze_robot_coverage
    from work.mid360_foreground import foreground_mask
    from work.mid360_robot_samples import (
        RobotSampleWindow,
        build_robot_identity_model,
        select_candidate_features,
        wrap_angle,
    )
    from work.mid360_rerun_pipeline import load_ground_transform, transform_xyz


POINTCLOUD2_TYPE = "sensor_msgs/PointCloud2"
SITE_ID_PATTERN = re.compile(r"^[a-z0-9][a-z0-9_-]{0,63}$")
COVERAGE_POINT_ID_PATTERN = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")
REQUIRED_FIELDS = {"x", "y", "z"}
MIN_RATE_HZ = 8.0


class PreflightError(RuntimeError):
    """One stable, user-facing preflight failure."""

    def __init__(self, code, message):
        super().__init__(str(message))
        self.code = str(code)


def discover_pointcloud_source(
    master_uri,
    publisher_node,
    topic,
    *,
    server_proxy_factory=xmlrpc.client.ServerProxy,
):
    """Resolve and type-check one ROS1 PointCloud2 publisher through the master."""
    try:
        master = server_proxy_factory(str(master_uri))
        published = master.getPublishedTopics("/mid360_deploy_preflight", "")
    except Exception as error:
        raise PreflightError(
            "ROS_MASTER_UNREACHABLE", f"Cannot connect to {master_uri}: {error}"
        ) from error
    if not isinstance(published, (list, tuple)) or len(published) < 3 or published[0] != 1:
        raise PreflightError("ROS_MASTER_UNREACHABLE", str(published))
    topic_types = {str(name): str(type_name) for name, type_name in published[2]}
    if topic not in topic_types:
        raise PreflightError("TOPIC_NOT_FOUND", f"Topic {topic} was not found")
    if topic_types[topic] != POINTCLOUD2_TYPE:
        raise PreflightError(
            "TOPIC_TYPE_MISMATCH",
            f"Expected {POINTCLOUD2_TYPE}, received {topic_types[topic]}",
        )
    try:
        lookup = master.lookupNode("/mid360_deploy_preflight", str(publisher_node))
    except Exception as error:
        raise PreflightError(
            "PUBLISHER_NOT_FOUND", f"Cannot resolve {publisher_node}: {error}"
        ) from error
    if not isinstance(lookup, (list, tuple)) or len(lookup) < 3 or lookup[0] != 1:
        raise PreflightError(
            "PUBLISHER_NOT_FOUND", f"Node {publisher_node} was not found"
        )
    return {
        "node_uri": str(lookup[2]),
        "message_type": topic_types[topic],
    }


def atomic_write_json(path, payload):
    """Write deterministic UTF-8 JSON and replace the target atomically."""
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(f".{target.name}.{uuid.uuid4().hex}.tmp")
    try:
        temporary.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )
        os.replace(temporary, target)
    finally:
        if temporary.exists():
            temporary.unlink()


def _validate_probe_report(report, samples):
    point_counts = [int(value) for value in report.get("point_counts", ())]
    if len(point_counts) != samples:
        raise PreflightError(
            "POINTCLOUD_TIMEOUT",
            f"Expected {samples} frames, received {len(point_counts)}",
        )
    fields = {
        str(value.get("name"))
        for value in report.get("first_message", {}).get("fields", ())
        if isinstance(value, dict)
    }
    missing = sorted(REQUIRED_FIELDS - fields)
    if missing:
        raise PreflightError(
            "REQUIRED_FIELDS_MISSING", f"Missing fields: {', '.join(missing)}"
        )
    if not point_counts or min(point_counts) <= 0:
        raise PreflightError("EMPTY_POINTCLOUD", "One or more frames contain no points")
    rate = report.get("observed_rate_hz")
    if rate is None or float(rate) < MIN_RATE_HZ:
        raise PreflightError(
            "POINTCLOUD_RATE_LOW", f"Observed rate {rate!r} Hz is below {MIN_RATE_HZ} Hz"
        )
    return point_counts, fields


def run_preflight(
    site,
    master_uri,
    publisher_node,
    topic,
    samples,
    output_root,
    *,
    discover=discover_pointcloud_source,
    probe=probe_pointcloud,
):
    """Run Step 1 and publish all three outputs only after validation passes."""
    site = str(site)
    if SITE_ID_PATTERN.fullmatch(site) is None:
        raise PreflightError(
            "INVALID_SITE_ID",
            "Site ID must contain lowercase letters, digits, '-' or '_'",
        )
    if isinstance(samples, bool) or not isinstance(samples, int) or samples < 2:
        raise PreflightError("INVALID_SAMPLE_COUNT", "Samples must be an integer >= 2")
    output_root = Path(output_root)
    output_root.mkdir(parents=True, exist_ok=True)
    stage = output_root / f".{site}.preflight-{uuid.uuid4().hex}"
    stage.mkdir()
    snapshot_stage = stage / "preflight_snapshot.npz"
    try:
        source = discover(master_uri, publisher_node, topic)
        try:
            probe_report = probe(
                source["node_uri"], topic, samples, snapshot_stage
            )
        except PreflightError:
            raise
        except Exception as error:
            raise PreflightError("POINTCLOUD_TIMEOUT", str(error)) from error
        point_counts, fields = _validate_probe_report(probe_report, samples)
        if not snapshot_stage.is_file():
            raise PreflightError("SNAPSHOT_MISSING", "Probe did not create a snapshot")

        first_message = probe_report["first_message"]
        report = {
            "schema": "mid360-preflight-v1",
            "result": "PASS",
            "site_id": site,
            "topic": str(topic),
            "message_type": source["message_type"],
            "frames_requested": samples,
            "frames_received": len(point_counts),
            "observed_rate_hz": float(probe_report["observed_rate_hz"]),
            "min_interval_s": probe_report.get("min_interval_s"),
            "max_interval_s": probe_report.get("max_interval_s"),
            "points_per_frame_min": min(point_counts),
            "points_per_frame_median": statistics.median(point_counts),
            "points_per_frame_max": max(point_counts),
            "frame_id": first_message.get("frame_id"),
            "fields": sorted(fields),
            "point_step": first_message.get("point_step"),
            "snapshot": "preflight_snapshot.npz",
        }
        site_config = {
            "schema": "mid360-site-v1",
            "site_id": site,
            "pointcloud": {
                "master_uri": str(master_uri),
                "publisher_node": str(publisher_node),
                "topic": str(topic),
                "message_type": source["message_type"],
            },
        }
        atomic_write_json(stage / "preflight_report.json", report)
        atomic_write_json(stage / "site.json", site_config)

        site_dir = output_root / site
        site_dir.mkdir(parents=True, exist_ok=True)
        for name in ("preflight_snapshot.npz", "preflight_report.json", "site.json"):
            os.replace(stage / name, site_dir / name)
        return report
    finally:
        shutil.rmtree(stage, ignore_errors=True)


def _read_json(path, code):
    try:
        value = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise PreflightError(code, str(error)) from error
    if not isinstance(value, dict):
        raise PreflightError(code, f"{path} must contain a JSON object")
    return value


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def run_background_capture(
    site,
    output_root,
    *,
    discover=discover_pointcloud_source,
    capture=capture_pointcloud_frames,
):
    """Capture two bounded batches and publish one selected empty-scene model."""
    site = str(site)
    if SITE_ID_PATTERN.fullmatch(site) is None:
        raise PreflightError("INVALID_SITE_ID", "Invalid site ID")
    site_dir = Path(output_root) / site
    site_path = site_dir / "site.json"
    preflight_path = site_dir / "preflight_report.json"
    if not site_path.is_file() or not preflight_path.is_file():
        raise PreflightError("SITE_NOT_FOUND", f"Step 1 outputs are missing for {site}")
    site_config = _read_json(site_path, "SITE_NOT_FOUND")
    preflight = _read_json(preflight_path, "PREFLIGHT_NOT_PASSED")
    if preflight.get("result") != "PASS":
        raise PreflightError("PREFLIGHT_NOT_PASSED", "Step 1 result is not PASS")
    pointcloud = site_config.get("pointcloud", {})
    try:
        master_uri = pointcloud["master_uri"]
        publisher_node = pointcloud["publisher_node"]
        topic = pointcloud["topic"]
    except KeyError as error:
        raise PreflightError("SITE_NOT_FOUND", f"Missing pointcloud field {error}") from error

    stage = Path(output_root) / f".{site}.background-{uuid.uuid4().hex}"
    stage.mkdir(parents=True)
    try:
        source = discover(master_uri, publisher_node, topic)
        batch_summaries = []
        all_times = []
        part_paths = []
        for batch_index in range(2):
            try:
                result = capture(source["node_uri"], topic, 150)
            except Exception as error:
                raise PreflightError("POINTCLOUD_TIMEOUT", str(error)) from error
            frames = result.get("frames", [])
            metadata = result.get("metadata", [])
            times = [float(value) for value in result.get("receive_times", [])]
            if len(frames) != 150 or len(metadata) != 150 or len(times) != 150:
                raise PreflightError(
                    "FRAME_COUNT_MISMATCH",
                    f"Batch {batch_index + 1} did not contain 150 frames",
                )
            part_path = stage / f"empty_part{batch_index + 1}_150frames.npz"
            save_raw_sequence_npz(part_path, frames, metadata)
            part_paths.append(part_path)
            batch_summaries.append(
                {
                    "frames": 150,
                    "capture_rate_hz": result.get("capture_rate_hz"),
                    "min_interval_s": result.get("min_interval_s"),
                    "max_interval_s": result.get("max_interval_s"),
                }
            )
            all_times.extend(times)
            frames.clear()
            metadata.clear()
        if any(later <= earlier for earlier, later in zip(all_times, all_times[1:])):
            raise PreflightError(
                "TIMESTAMP_ORDER_INVALID", "Receive times are not strictly increasing"
            )

        loaded_parts = [load_raw_sequence_npz(path) for path in part_paths]
        frames = [frame for part in loaded_parts for frame in part["frames"]]
        metadata = [item for part in loaded_parts for item in part["metadata"]]
        if len(frames) != 300:
            raise PreflightError("FRAME_COUNT_MISMATCH", "Merged sequence is not 300 frames")
        raw_stage = stage / "empty_sequence.npz"
        background_stage = stage / "background.npz"
        report_stage = stage / "background_report.json"
        save_raw_sequence_npz(raw_stage, frames, metadata)
        model = build_voxel_background(
            frames, voxel_size=0.10, min_presence_ratio=0.50, min_range=0.05
        )
        if len(model["voxel_keys"]) == 0:
            raise PreflightError("BACKGROUND_EMPTY", "No stable background voxels")
        save_background_npz(background_stage, model)

        restored = load_raw_sequence_npz(raw_stage)
        restored_model = load_background_npz(background_stage)
        if len(restored["frames"]) != 300 or len(restored_model["voxel_keys"]) == 0:
            raise PreflightError("BACKGROUND_WRITE_FAILED", "Written outputs failed validation")
        total_points = sum(len(frame) for frame in frames)
        valid_points = sum(
            int(valid_xyz_mask(frame, 0.05).sum()) for frame in frames
        )
        batch_rates = [
            float(item["capture_rate_hz"])
            for item in batch_summaries
            if item["capture_rate_hz"] is not None
        ]
        report = {
            "schema": "mid360-background-report-v1",
            "result": "PASS",
            "site_id": site,
            "frames_requested": 300,
            "frames_captured": 300,
            "batch_frames": [150, 150],
            "batch_capture_rate_hz": batch_rates,
            "capture_rate_hz": statistics.mean(batch_rates) if batch_rates else None,
            "total_points": total_points,
            "valid_points": valid_points,
            "timestamps_strictly_increasing": True,
            "voxel_size_m": 0.10,
            "min_presence_ratio": 0.50,
            "min_range_m": 0.05,
            "threshold_count": int(model["threshold_count"]),
            "stable_voxels": int(len(model["voxel_keys"])),
            "raw_sequence": "empty_sequence.npz",
            "background": "background.npz",
            "raw_sequence_sha256": _sha256(raw_stage),
            "background_sha256": _sha256(background_stage),
        }
        atomic_write_json(report_stage, report)
        for name in ("empty_sequence.npz", "background.npz", "background_report.json"):
            os.replace(stage / name, site_dir / name)
        updated_site = dict(site_config)
        updated_site["artifacts"] = {
            **updated_site.get("artifacts", {}),
            "empty_sequence": "empty_sequence.npz",
            "background": "background.npz",
            "background_report": "background_report.json",
        }
        atomic_write_json(site_path, updated_site)
        return report
    finally:
        shutil.rmtree(stage, ignore_errors=True)


def _save_ground_preview(path, raw_xyz, calibration):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    stride = max(1, len(raw_xyz) // 80_000)
    ground = transform_points(raw_xyz[::stride], calibration)
    figure, axes = plt.subplots(1, 2, figsize=(11, 5), constrained_layout=True)
    scatter = axes[0].scatter(
        ground[:, 0], ground[:, 1], c=np.clip(ground[:, 2], -0.1, 2.0),
        s=1, cmap="viridis", rasterized=True,
    )
    axes[0].set_title("Ground-frame scene")
    axes[0].set_xlabel("X (m)"); axes[0].set_ylabel("Y (m)")
    axes[0].axis("equal"); figure.colorbar(scatter, ax=axes[0], label="Z (m)")
    axes[1].hist(ground[:, 2], bins=120, range=(-0.2, 2.5), color="#167d8d")
    axes[1].axvline(0.0, color="red", linewidth=1)
    axes[1].set_title("Ground-frame height")
    axes[1].set_xlabel("Z (m)"); axes[1].set_ylabel("Points")
    figure.savefig(path, dpi=140)
    plt.close(figure)


def run_ground_calibration(
    site,
    output_root,
    *,
    calibrate=calibrate_ground,
):
    """Fit and publish the ground transform from accepted Step 2 artifacts."""
    site = str(site)
    if SITE_ID_PATTERN.fullmatch(site) is None:
        raise PreflightError("INVALID_SITE_ID", "Invalid site ID")
    site_dir = Path(output_root) / site
    site_path = site_dir / "site.json"
    sequence_path = site_dir / "empty_sequence.npz"
    background_path = site_dir / "background.npz"
    background_report_path = site_dir / "background_report.json"
    if not all(path.is_file() for path in (site_path, sequence_path, background_path, background_report_path)):
        raise PreflightError("BACKGROUND_NOT_FOUND", f"Step 2 outputs are missing for {site}")
    site_config = _read_json(site_path, "BACKGROUND_NOT_FOUND")
    if _read_json(background_report_path, "BACKGROUND_NOT_FOUND").get("result") != "PASS":
        raise PreflightError("BACKGROUND_NOT_FOUND", "Step 2 result is not PASS")

    sequence = load_raw_sequence_npz(sequence_path)
    model = load_background_npz(background_path)
    background_xyz = (
        model["voxel_keys"].astype(np.float64) + 0.5
    ) * model["voxel_size"]
    raw_parts = []
    for frame in sequence["frames"]:
        mask = valid_xyz_mask(frame, 0.05)
        raw_parts.append(
            np.column_stack((frame["x"][mask], frame["y"][mask], frame["z"][mask]))
        )
    raw_xyz = np.concatenate(raw_parts, axis=0).astype(np.float64, copy=False)
    try:
        calibration = calibrate(background_xyz, raw_xyz)
    except ValueError as error:
        message = str(error)
        if "residual" in message:
            code = "GROUND_FIT_POOR"
        elif "height" in message:
            code = "GROUND_HEIGHT_INVALID"
        elif "rotation" in message:
            code = "GROUND_TRANSFORM_INVALID"
        else:
            code = "GROUND_PLANE_NOT_FOUND"
        raise PreflightError(code, message) from error

    stage = Path(output_root) / f".{site}.ground-{uuid.uuid4().hex}"
    stage.mkdir(parents=True)
    try:
        transform_stage = stage / "ground_transform.json"
        report_stage = stage / "ground_report.json"
        preview_stage = stage / "ground_preview.png"
        transform_payload = calibration.to_transform_dict()
        atomic_write_json(transform_stage, transform_payload)
        _save_ground_preview(preview_stage, raw_xyz, calibration)
        if not preview_stage.is_file() or preview_stage.stat().st_size <= 1000:
            raise PreflightError("GROUND_WRITE_FAILED", "Ground preview was not written")
        report = {
            "schema": "mid360-ground-report-v1",
            "result": "PASS",
            "site_id": site,
            "frames_used": len(sequence["frames"]),
            "radar_height_m": calibration.radar_height_m,
            **calibration.metrics,
            "transform": "ground_transform.json",
            "preview": "ground_preview.png",
            "empty_sequence_sha256": _sha256(sequence_path),
            "background_sha256": _sha256(background_path),
        }
        atomic_write_json(report_stage, report)
        for name in ("ground_transform.json", "ground_report.json", "ground_preview.png"):
            os.replace(stage / name, site_dir / name)
        updated_site = dict(site_config)
        updated_site["artifacts"] = {
            **updated_site.get("artifacts", {}),
            "ground_transform": "ground_transform.json",
            "ground_report": "ground_report.json",
            "ground_preview": "ground_preview.png",
        }
        atomic_write_json(site_path, updated_site)
        return report
    finally:
        shutil.rmtree(stage, ignore_errors=True)


def _save_map_preview(path, calibration):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    measured = np.asarray(
        [value.measured_ground_xy for value in calibration.references], dtype=float
    )
    targets = np.asarray(
        [value.target_training_xy for value in calibration.references], dtype=float
    )
    predicted = calibration.predicted_training_xy
    figure, axes = plt.subplots(1, 2, figsize=(10, 4.5), constrained_layout=True)
    axes[0].scatter(measured[:, 0], measured[:, 1], color="#167d8d")
    axes[0].set_title("Measured mid360_ground references")
    axes[0].set_xlabel("X (m)"); axes[0].set_ylabel("Y (m)"); axes[0].axis("equal")
    axes[1].scatter(targets[:, 0], targets[:, 1], color="#222", label="target")
    axes[1].scatter(predicted[:, 0], predicted[:, 1], color="#e36f47", marker="x", label="fit")
    for reference, target, fit in zip(calibration.references, targets, predicted):
        axes[1].plot((target[0], fit[0]), (target[1], fit[1]), color="#999", linewidth=1)
        axes[1].annotate(reference.reference_id, target)
    axes[1].set_title("training_map residuals")
    axes[1].set_xlabel("X (m)"); axes[1].set_ylabel("Y (m)"); axes[1].axis("equal")
    axes[1].legend()
    figure.savefig(path, dpi=140)
    plt.close(figure)


def run_map_calibration(
    site,
    output_root,
    references,
    *,
    sequences=None,
    input_fn=input,
    discover=discover_pointcloud_source,
    capture=capture_pointcloud_frames,
    extract=None,
    fit=fit_map_calibration,
):
    """Interactively capture known references and publish one 2D rigid transform."""
    site = str(site)
    if SITE_ID_PATTERN.fullmatch(site) is None:
        raise PreflightError("INVALID_SITE_ID", "Invalid site ID")
    raw_references = tuple(references)
    if len(raw_references) < 3:
        raise PreflightError("REFERENCE_COUNT_LOW", "At least three references are required")
    parsed = []
    for value in raw_references:
        if len(value) != 3:
            raise PreflightError("REFERENCE_COUNT_LOW", "Reference must contain ID X Y")
        reference_id = str(value[0]).strip()
        try:
            x, y = float(value[1]), float(value[2])
        except (TypeError, ValueError) as error:
            raise PreflightError("REFERENCE_COORDINATE_INVALID", str(value)) from error
        if not reference_id or not np.isfinite((x, y)).all():
            raise PreflightError("REFERENCE_COORDINATE_INVALID", str(value))
        parsed.append((reference_id, x, y))
    ids = [value[0] for value in parsed]
    if len(set(ids)) != len(ids):
        raise PreflightError("REFERENCE_ID_DUPLICATE", "Reference IDs must be unique")
    raw_sequences = tuple(sequences or ())
    replay_paths = None
    if raw_sequences:
        replay_paths = {}
        for value in raw_sequences:
            if len(value) != 2:
                raise PreflightError("MAP_INPUT_MIXED", "Sequence must contain ID PATH")
            reference_id = str(value[0]).strip()
            if reference_id in replay_paths:
                raise PreflightError("MAP_INPUT_MIXED", "Sequence IDs must be unique")
            replay_paths[reference_id] = Path(value[1])
        if set(replay_paths) != set(ids):
            raise PreflightError(
                "MAP_INPUT_MIXED",
                "Provide one replay sequence for every reference, or none",
            )
        for reference_id, path in replay_paths.items():
            if not path.is_file():
                raise PreflightError("MAP_SEQUENCE_MISSING", f"{reference_id}: {path}")
    mode = "replay" if replay_paths is not None else "live"

    site_dir = Path(output_root) / site
    required = {
        "site": site_dir / "site.json",
        "background": site_dir / "background.npz",
        "background_report": site_dir / "background_report.json",
        "ground_transform": site_dir / "ground_transform.json",
        "ground_report": site_dir / "ground_report.json",
    }
    if not all(path.is_file() for path in required.values()):
        raise PreflightError("GROUND_NOT_FOUND", f"Step 3 outputs are missing for {site}")
    if _read_json(required["background_report"], "BACKGROUND_NOT_FOUND").get("result") != "PASS":
        raise PreflightError("BACKGROUND_NOT_FOUND", "Step 2 result is not PASS")
    if _read_json(required["ground_report"], "GROUND_NOT_FOUND").get("result") != "PASS":
        raise PreflightError("GROUND_NOT_FOUND", "Step 3 result is not PASS")
    site_config = _read_json(required["site"], "GROUND_NOT_FOUND")
    pointcloud = site_config["pointcloud"]
    source = None
    if mode == "live":
        source = discover(
            pointcloud["master_uri"], pointcloud["publisher_node"], pointcloud["topic"]
        )
    background_model = load_background_npz(required["background"])
    ground_transform = load_ground_transform(required["ground_transform"])

    stage = Path(output_root) / f".{site}.map-{uuid.uuid4().hex}"
    stage.mkdir(parents=True)
    try:
        frame_sets = {}
        raw_names = {}
        for index, (reference_id, x, y) in enumerate(parsed, start=1):
            if mode == "live":
                input_fn(
                    f"[{index}/{len(parsed)}] Place target at {reference_id} "
                    f"({x:.3f}, {y:.3f}) and press Enter"
                )
                try:
                    captured = capture(source["node_uri"], pointcloud["topic"], 100)
                except Exception as error:
                    raise PreflightError("POINTCLOUD_TIMEOUT", str(error)) from error
                frames = list(captured.get("frames", ()))
                metadata = list(captured.get("metadata", ()))
            else:
                try:
                    restored = load_raw_sequence_npz(replay_paths[reference_id])
                except (OSError, ValueError) as error:
                    raise PreflightError(
                        "MAP_SEQUENCE_MISSING", f"{reference_id}: {error}"
                    ) from error
                frames = list(restored["frames"])
                metadata = list(restored["metadata"])
            if len(frames) < 100 or len(metadata) < 100:
                raise PreflightError("MAP_FRAME_COUNT_LOW", reference_id)
            frames = frames[:100]
            metadata = metadata[:100]
            raw_name = f"map_reference_{reference_id}.npz"
            raw_names[reference_id] = raw_name
            save_raw_sequence_npz(stage / raw_name, frames, metadata)
            frame_sets[reference_id] = frames

        try:
            if extract is None:
                extracted = extract_position_specific_target_centers(
                    ((reference_id, frame_sets[reference_id]) for reference_id in ids),
                    ground_transform,
                )
            else:
                extracted = {
                    reference_id: extract(
                        frame_sets[reference_id], background_model, ground_transform
                    )
                    for reference_id in ids
                }
        except ValueError as error:
            raise PreflightError("CALIBRATION_TARGET_NOT_FOUND", str(error)) from error

        observations = []
        map_references = []
        for reference_id, x, y in parsed:
            observation = extracted[reference_id]
            try:
                reference = MapReference(
                    reference_id,
                    (x, y),
                    observation.center_ground_xy,
                )
            except ValueError as error:
                raise PreflightError("CALIBRATION_TARGET_NOT_FOUND", str(error)) from error
            map_references.append(reference)
            observations.append(
                {
                    "id": reference_id,
                    "target_training_xy": [x, y],
                    "measured_ground_xy": list(observation.center_ground_xy),
                    "frames": observation.frame_count,
                    "point_count": observation.point_count,
                    "stable_voxels": observation.stable_voxels,
                    "extent_ground_xyz": list(observation.extent_ground_xyz),
                    "raw_sequence": raw_names[reference_id],
                }
            )
        try:
            calibration = fit(map_references)
        except ValueError as error:
            message = str(error)
            code = (
                "REFERENCE_POINTS_COLLINEAR"
                if "collinear" in message
                else "MAP_CALIBRATION_POOR"
                if "residual" in message
                else "MAP_TRANSFORM_INVALID"
            )
            raise PreflightError(code, message) from error

        samples_payload = {
            "schema": "mid360-map-reference-samples-v1",
            "site_id": site,
            "references": observations,
        }
        transform_payload = calibration.to_transform_dict()
        report = {
            "schema": "mid360-map-report-v1",
            "result": "PASS",
            "site_id": site,
            "mode": mode,
            "reference_count": len(map_references),
            "rmse_m": calibration.rmse_m,
            "max_error_m": calibration.max_error_m,
            "per_reference_error_m": calibration.per_reference_error_m,
            "transform": "map_transform.json",
            "samples": "map_reference_samples.json",
            "preview": "map_preview.png",
        }
        atomic_write_json(stage / "map_reference_samples.json", samples_payload)
        atomic_write_json(stage / "map_transform.json", transform_payload)
        atomic_write_json(stage / "map_report.json", report)
        _save_map_preview(stage / "map_preview.png", calibration)
        if (stage / "map_preview.png").stat().st_size <= 1000:
            raise PreflightError("MAP_WRITE_FAILED", "Map preview was not written")
        final_names = [
            *(f"map_reference_{reference_id}.npz" for reference_id, _x, _y in parsed),
            "map_reference_samples.json",
            "map_transform.json",
            "map_report.json",
            "map_preview.png",
        ]
        for name in final_names:
            os.replace(stage / name, site_dir / name)
        updated_site = dict(site_config)
        updated_site["artifacts"] = {
            **updated_site.get("artifacts", {}),
            "map_transform": "map_transform.json",
            "map_reference_samples": "map_reference_samples.json",
            "map_report": "map_report.json",
            "map_preview": "map_preview.png",
        }
        atomic_write_json(required["site"], updated_site)
        return report
    finally:
        shutil.rmtree(stage, ignore_errors=True)


def _parse_coverage_points(points):
    values = tuple(points)
    if len(values) < 3:
        raise PreflightError(
            "COVERAGE_POINT_COUNT_LOW", "At least three coverage points are required"
        )
    parsed = []
    for value in values:
        if len(value) != 3:
            raise PreflightError("COVERAGE_POINT_INVALID", "Point must contain ID X Y")
        point_id = str(value[0]).strip()
        try:
            x, y = float(value[1]), float(value[2])
        except (TypeError, ValueError) as error:
            raise PreflightError("COVERAGE_POINT_INVALID", str(value)) from error
        if COVERAGE_POINT_ID_PATTERN.fullmatch(point_id) is None:
            raise PreflightError("COVERAGE_POINT_INVALID", point_id)
        if not np.isfinite((x, y)).all():
            raise PreflightError("COVERAGE_POINT_INVALID", str(value))
        parsed.append((point_id, x, y))
    ids = [value[0] for value in parsed]
    if len(set(ids)) != len(ids):
        raise PreflightError(
            "COVERAGE_POINT_ID_DUPLICATE", "Coverage point IDs must be unique"
        )
    return parsed


def _parse_coverage_sequences(sequences, point_ids):
    values = tuple(sequences or ())
    if not values:
        return None
    parsed = {}
    for value in values:
        if len(value) != 2:
            raise PreflightError(
                "COVERAGE_INPUT_MIXED", "Sequence must contain POINT_ID PATH"
            )
        point_id = str(value[0]).strip()
        if point_id in parsed:
            raise PreflightError(
                "COVERAGE_INPUT_MIXED", "Replay sequence IDs must be unique"
            )
        parsed[point_id] = Path(value[1])
    if set(parsed) != set(point_ids):
        raise PreflightError(
            "COVERAGE_INPUT_MIXED",
            "Provide one replay sequence for every coverage point, or none",
        )
    for point_id, path in parsed.items():
        if not path.is_file():
            raise PreflightError(
                "COVERAGE_SEQUENCE_MISSING", f"{point_id}: {path}"
            )
    return parsed


def _load_map_transform_payload(path):
    payload = _read_json(path, "MAP_NOT_FOUND")
    try:
        rotation = np.asarray(
            payload["rotation_training_from_ground_rows"], dtype=np.float64
        )
        translation = np.asarray(
            payload["translation_training_from_ground_m"], dtype=np.float64
        )
    except (KeyError, TypeError, ValueError) as error:
        raise PreflightError("MAP_NOT_FOUND", "Invalid map transform") from error
    if rotation.shape != (2, 2) or translation.shape != (2,):
        raise PreflightError("MAP_NOT_FOUND", "Invalid map transform")
    return payload


def _save_coverage_preview(path, report):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axis = plt.subplots(figsize=(7, 6), constrained_layout=True)
    for point_id, point in report["points"].items():
        expected = np.asarray(point["expected_training_xy_m"], dtype=float)
        measured = np.asarray(point["measured_training_xy_m"], dtype=float)
        color = "#14866d" if point["verdict"] == "PASS" else "#d1495b"
        axis.scatter(expected[0], expected[1], color="#222", marker="+")
        axis.scatter(measured[0], measured[1], color=color, marker="o")
        axis.plot(
            (expected[0], measured[0]),
            (expected[1], measured[1]),
            color=color,
            linewidth=1,
        )
        axis.annotate(point_id, measured)
    axis.set_title("Robot coverage in training_map")
    axis.set_xlabel("X (m)")
    axis.set_ylabel("Y (m)")
    axis.axis("equal")
    axis.grid(True, linewidth=.4, alpha=.4)
    figure.savefig(path, dpi=140)
    plt.close(figure)


def run_coverage_verification(
    site,
    output_root,
    points,
    *,
    sequences=None,
    input_fn=input,
    discover=discover_pointcloud_source,
    capture=capture_pointcloud_frames,
    analyze=analyze_robot_coverage,
):
    """Capture or replay stationary robot positions and publish one coverage verdict."""
    site = str(site)
    if SITE_ID_PATTERN.fullmatch(site) is None:
        raise PreflightError("INVALID_SITE_ID", "Invalid site ID")
    parsed_points = _parse_coverage_points(points)
    point_ids = [value[0] for value in parsed_points]
    replay_paths = _parse_coverage_sequences(sequences, point_ids)
    mode = "replay" if replay_paths is not None else "live"

    site_dir = Path(output_root) / site
    required = {
        "site": site_dir / "site.json",
        "ground_transform": site_dir / "ground_transform.json",
        "ground_report": site_dir / "ground_report.json",
        "map_transform": site_dir / "map_transform.json",
        "map_report": site_dir / "map_report.json",
    }
    if not all(path.is_file() for path in required.values()):
        raise PreflightError("MAP_NOT_FOUND", f"Step 4 outputs are missing for {site}")
    if _read_json(required["ground_report"], "GROUND_NOT_FOUND").get("result") != "PASS":
        raise PreflightError("GROUND_NOT_FOUND", "Step 3 result is not PASS")
    if _read_json(required["map_report"], "MAP_NOT_FOUND").get("result") != "PASS":
        raise PreflightError("MAP_NOT_FOUND", "Step 4 result is not PASS")
    site_config = _read_json(required["site"], "MAP_NOT_FOUND")
    ground_transform = load_ground_transform(required["ground_transform"])
    map_transform = _load_map_transform_payload(required["map_transform"])

    source = None
    pointcloud = site_config.get("pointcloud", {})
    if mode == "live":
        try:
            source = discover(
                pointcloud["master_uri"],
                pointcloud["publisher_node"],
                pointcloud["topic"],
            )
        except KeyError as error:
            raise PreflightError("SITE_NOT_FOUND", f"Missing pointcloud field {error}") from error

    stage = Path(output_root) / f".{site}.coverage-{uuid.uuid4().hex}"
    stage.mkdir(parents=True)
    try:
        captures = []
        raw_names = {}
        for index, (point_id, x, y) in enumerate(parsed_points, start=1):
            raw_name = f"coverage_{point_id}.npz"
            raw_names[point_id] = raw_name
            if mode == "live":
                input_fn(
                    f"[{index}/{len(parsed_points)}] Move robot to {point_id} "
                    f"({x:.3f}, {y:.3f}), keep it stationary, then press Enter"
                )
                try:
                    captured = capture(source["node_uri"], pointcloud["topic"], 100)
                except Exception as error:
                    raise PreflightError("POINTCLOUD_TIMEOUT", str(error)) from error
                frames = list(captured.get("frames", ()))
                metadata = list(captured.get("metadata", ()))
            else:
                try:
                    restored = load_raw_sequence_npz(replay_paths[point_id])
                except (OSError, ValueError) as error:
                    raise PreflightError(
                        "COVERAGE_SEQUENCE_MISSING", f"{point_id}: {error}"
                    ) from error
                frames = list(restored["frames"])
                metadata = list(restored["metadata"])
            if len(frames) < 100 or len(metadata) < 100:
                raise PreflightError(
                    "COVERAGE_FRAME_COUNT_LOW", f"{point_id}: expected 100 frames"
                )
            frames = frames[:100]
            metadata = metadata[:100]
            save_raw_sequence_npz(stage / raw_name, frames, metadata)
            captures.append(CoverageCapture(point_id, (x, y), frames))

        try:
            analysis = analyze(captures, ground_transform, map_transform)
        except ValueError as error:
            raise PreflightError("COVERAGE_TARGET_NOT_FOUND", str(error)) from error
        report = {
            **analysis,
            "schema": "mid360-coverage-report-v1",
            "site_id": site,
            "mode": mode,
            "preview": "coverage_preview.png",
        }
        report["points"] = {
            point_id: {
                **point,
                "raw_sequence": raw_names[point_id],
                "raw_sequence_sha256": _sha256(stage / raw_names[point_id]),
            }
            for point_id, point in analysis["points"].items()
        }
        if report["result"] != "PASS":
            failures = [
                f"{point_id}: {','.join(point['failure_reasons'])}"
                for point_id, point in report["points"].items()
                if point["verdict"] != "PASS"
            ]
            raise PreflightError("COVERAGE_FAILED", "; ".join(failures))
        atomic_write_json(stage / "coverage_report.json", report)
        _save_coverage_preview(stage / "coverage_preview.png", report)
        if (stage / "coverage_preview.png").stat().st_size <= 1000:
            raise PreflightError("COVERAGE_WRITE_FAILED", "Coverage preview was not written")
        final_names = [
            *(raw_names[point_id] for point_id in point_ids),
            "coverage_report.json",
            "coverage_preview.png",
        ]
        for name in final_names:
            os.replace(stage / name, site_dir / name)
        updated_site = dict(site_config)
        updated_site["artifacts"] = {
            **updated_site.get("artifacts", {}),
            "coverage_sequences": raw_names,
            "coverage_report": "coverage_report.json",
            "coverage_preview": "coverage_preview.png",
        }
        atomic_write_json(required["site"], updated_site)
        return report
    finally:
        shutil.rmtree(stage, ignore_errors=True)


def _robot_sample_preview(path, report):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figure, axis = plt.subplots(figsize=(8, 5), constrained_layout=True)
    for window in report["windows"]:
        color = "#14866d" if window["verdict"] == "PASS" else "#d1495b"
        axis.scatter(
            window["view_angle_deg"],
            window["distance_m"],
            c=color,
            s=max(15, window["valid_candidate_frames"]),
        )
    axis.set_title("Robot sample windows")
    axis.set_xlabel("Relative view angle (deg)")
    axis.set_ylabel("Lidar distance (m)")
    axis.set_xticks(range(-180, 181, 45))
    axis.grid(True, linewidth=.4, alpha=.4)
    figure.savefig(path, dpi=140)
    plt.close(figure)


def _sample_foreground_frames(frames, background_model, ground_transform):
    ground_frames = []
    for frame in frames:
        mask = foreground_mask(frame, background_model, margin_voxels=1, min_range=.05)
        lidar = np.column_stack((frame["x"][mask], frame["y"][mask], frame["z"][mask]))
        ground_frames.append(
            transform_xyz(lidar, ground_transform)
            if len(lidar)
            else np.empty((0, 3), dtype=np.float64)
        )
    return ground_frames


def run_robot_sample_capture(
    site,
    output_root,
    point_ids,
    *,
    replay_manifest=None,
    input_fn=input,
    discover=discover_pointcloud_source,
    capture=capture_pointcloud_frames,
    feature_selector=select_candidate_features,
    model_builder=build_robot_identity_model,
):
    """Capture or replay four-by-eight stationary robot sample windows."""
    site = str(site)
    if SITE_ID_PATTERN.fullmatch(site) is None:
        raise PreflightError("INVALID_SITE_ID", "Invalid site ID")
    selected_ids = tuple(str(value).strip() for value in point_ids)
    if replay_manifest is None:
        if len(selected_ids) != 4 or len(set(selected_ids)) != 4:
            raise PreflightError(
                "ROBOT_SAMPLE_POINT_COUNT", "Exactly four unique coverage points are required"
            )
        mode = "live"
    else:
        if selected_ids:
            raise PreflightError(
                "ROBOT_SAMPLE_INPUT_MIXED", "Replay manifest cannot be combined with --point"
            )
        mode = "replay"

    site_dir = Path(output_root) / site
    required = {
        "site": site_dir / "site.json",
        "background": site_dir / "background.npz",
        "ground_transform": site_dir / "ground_transform.json",
        "ground_report": site_dir / "ground_report.json",
        "map_transform": site_dir / "map_transform.json",
        "map_report": site_dir / "map_report.json",
        "coverage_report": site_dir / "coverage_report.json",
    }
    if not all(path.is_file() for path in required.values()):
        raise PreflightError("ROBOT_SAMPLE_SITE_INCOMPLETE", f"Step 5 outputs missing for {site}")
    if _read_json(required["coverage_report"], "COVERAGE_FAILED").get("result") != "PASS":
        raise PreflightError("COVERAGE_FAILED", "Step 5 result is not PASS")
    site_config = _read_json(required["site"], "ROBOT_SAMPLE_SITE_INCOMPLETE")
    coverage = _read_json(required["coverage_report"], "COVERAGE_FAILED")
    background = load_background_npz(required["background"])
    ground_transform = load_ground_transform(required["ground_transform"])
    map_transform = _load_map_transform_payload(required["map_transform"])
    lidar_training_xy = tuple(map(float, map_transform["translation_training_from_ground_m"]))

    windows = []
    if mode == "live":
        for point_id in selected_ids:
            if point_id not in coverage.get("points", {}):
                raise PreflightError("ROBOT_SAMPLE_POINT_UNKNOWN", point_id)
        pointcloud = site_config.get("pointcloud", {})
        try:
            source = discover(
                pointcloud["master_uri"], pointcloud["publisher_node"], pointcloud["topic"]
            )
        except KeyError as error:
            raise PreflightError("SITE_NOT_FOUND", f"Missing pointcloud field {error}") from error
        for point_id in selected_ids:
            robot_xy = np.asarray(
                coverage["points"][point_id]["expected_training_xy_m"], dtype=float
            )
            bearing = math.atan2(
                robot_xy[1] - lidar_training_xy[1], robot_xy[0] - lidar_training_xy[0]
            )
            for bin_index in range(8):
                window_id = f"{point_id}_view{bin_index:03d}"
                desired_yaw = wrap_angle(bearing + math.radians(bin_index * 45))
                raw_yaw = input_fn(
                    f"Place robot at {point_id}; target yaw {math.degrees(desired_yaw):.1f} deg. "
                    "Enter measured yaw in degrees"
                )
                try:
                    measured_yaw = math.radians(float(raw_yaw))
                except (TypeError, ValueError) as error:
                    raise PreflightError("ROBOT_SAMPLE_YAW_INVALID", window_id) from error
                if not math.isfinite(measured_yaw):
                    raise PreflightError("ROBOT_SAMPLE_YAW_INVALID", window_id)
                try:
                    captured = capture(source["node_uri"], pointcloud["topic"], 60)
                except Exception as error:
                    raise PreflightError("POINTCLOUD_TIMEOUT", str(error)) from error
                frames = list(captured.get("frames", ()))
                metadata = list(captured.get("metadata", ()))
                windows.append((window_id, point_id, measured_yaw, frames, metadata, None))
    else:
        manifest_path = Path(replay_manifest)
        manifest = _read_json(manifest_path, "ROBOT_SAMPLE_MANIFEST_INVALID")
        manifest_windows = manifest.get("windows")
        if not isinstance(manifest_windows, list):
            raise PreflightError("ROBOT_SAMPLE_MANIFEST_INVALID", "windows must be a list")
        for entry in manifest_windows:
            try:
                window_id = str(entry["window_id"])
                point_id = str(entry["point_id"])
                measured_yaw = math.radians(float(entry["robot_yaw_deg"]))
                source_path = manifest_path.parent / entry["raw_sequence"]
            except (KeyError, TypeError, ValueError) as error:
                raise PreflightError("ROBOT_SAMPLE_MANIFEST_INVALID", str(error)) from error
            try:
                restored = load_raw_sequence_npz(source_path)
            except (OSError, ValueError) as error:
                raise PreflightError("ROBOT_SAMPLE_SEQUENCE_MISSING", str(source_path)) from error
            robot_entry = coverage.get("points", {}).get(point_id)
            if robot_entry is None:
                raise PreflightError("ROBOT_SAMPLE_POINT_UNKNOWN", point_id)
            windows.append(
                (window_id, point_id, measured_yaw, list(restored["frames"]), list(restored["metadata"]), source_path)
            )

    if len(windows) != 32:
        raise PreflightError("ROBOT_SAMPLE_WINDOW_COUNT", f"Expected 32 windows, received {len(windows)}")
    stage = Path(output_root) / f".{site}.robot-samples-{uuid.uuid4().hex}"
    sample_stage = stage / "robot_samples"
    sample_stage.mkdir(parents=True)
    try:
        sample_windows = []
        manifest_entries = []
        for window_id, point_id, measured_yaw, frames, metadata, _source_path in windows:
            if len(frames) < 60 or len(metadata) < 60:
                raise PreflightError("ROBOT_SAMPLE_FRAME_COUNT", window_id)
            frames = frames[:60]
            metadata = metadata[:60]
            raw_relative = Path("robot_samples") / f"{window_id}.npz"
            raw_stage = stage / raw_relative
            save_raw_sequence_npz(raw_stage, frames, metadata)
            expected_xy = coverage["points"][point_id]["expected_training_xy_m"]
            foreground = _sample_foreground_frames(frames, background, ground_transform)
            features = feature_selector(foreground, expected_xy, map_transform)
            sample_windows.append(
                RobotSampleWindow(
                    window_id,
                    point_id,
                    expected_xy,
                    lidar_training_xy,
                    measured_yaw,
                    features,
                )
            )
            manifest_entries.append(
                {
                    "window_id": window_id,
                    "point_id": point_id,
                    "robot_yaw_deg": math.degrees(measured_yaw),
                    "raw_sequence": raw_relative.as_posix(),
                    "raw_sequence_sha256": _sha256(raw_stage),
                    "frame_count": 60,
                    "valid_candidate_frames": len(features),
                }
            )
        built = model_builder(sample_windows)
        report = {
            **built["report"],
            "result": "PASS" if built["report"]["production_ready"] else "INCOMPLETE",
            "site_id": site,
            "mode": mode,
            "preview": "robot_samples_preview.png",
        }
        manifest_payload = {
            "schema": "mid360-robot-samples-manifest-v1",
            "site_id": site,
            "windows": manifest_entries,
        }
        atomic_write_json(stage / "robot_samples_manifest.json", manifest_payload)
        atomic_write_json(stage / "robot_samples_report.json", report)
        _robot_sample_preview(stage / "robot_samples_preview.png", report)
        if report["production_ready"]:
            atomic_write_json(stage / "robot_identity_model.json", built["model"])
            atomic_write_json(
                stage / "tracking_config.json",
                {
                    "schema": "mid360-tracking-config-v1",
                    "candidate_provider": "grid",
                    "robot_identity_model": "robot_identity_model.json",
                    "online_template_update": False,
                },
            )
        final_samples = site_dir / "robot_samples"
        final_samples.mkdir(parents=True, exist_ok=True)
        for path in sample_stage.iterdir():
            os.replace(path, final_samples / path.name)
        final_names = [
            "robot_samples_manifest.json",
            "robot_samples_report.json",
            "robot_samples_preview.png",
        ]
        if report["production_ready"]:
            final_names.extend(("robot_identity_model.json", "tracking_config.json"))
        for name in final_names:
            os.replace(stage / name, site_dir / name)
        updated_site = dict(site_config)
        updated_site["artifacts"] = {
            **updated_site.get("artifacts", {}),
            "robot_samples_manifest": "robot_samples_manifest.json",
            "robot_samples_report": "robot_samples_report.json",
        }
        if report["production_ready"]:
            updated_site["artifacts"].update(
                {
                    "robot_identity_model": "robot_identity_model.json",
                    "tracking_config": "tracking_config.json",
                }
            )
        atomic_write_json(required["site"], updated_site)
        if not report["production_ready"]:
            raise PreflightError(
                "ROBOT_SAMPLES_INCOMPLETE",
                f"missing={report['missing_windows']}, sparse={report['sparse_windows']}",
            )
        return report
    finally:
        shutil.rmtree(stage, ignore_errors=True)


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    preflight = commands.add_parser(
        "preflight", help="verify and save one Mid-360 PointCloud2 input"
    )
    preflight.add_argument("--site", required=True)
    preflight.add_argument("--master-uri", required=True)
    preflight.add_argument("--publisher-node", required=True)
    preflight.add_argument("--topic", required=True)
    preflight.add_argument("--samples", type=int, default=30)
    preflight.add_argument("--output-root", type=Path, default=Path("outputs/sites"))
    background = commands.add_parser(
        "capture-background", help="capture 300 empty-scene frames and build a background"
    )
    background.add_argument("--site", required=True)
    background.add_argument("--output-root", type=Path, default=Path("outputs/sites"))
    ground = commands.add_parser(
        "calibrate-ground", help="fit the floor and create the Mid-360 ground frame"
    )
    ground.add_argument("--site", required=True)
    ground.add_argument("--output-root", type=Path, default=Path("outputs/sites"))
    map_command = commands.add_parser(
        "calibrate-map", help="capture known references and fit training_map"
    )
    map_command.add_argument("--site", required=True)
    map_command.add_argument(
        "--reference", action="append", nargs=3, metavar=("ID", "X", "Y"), required=True
    )
    map_command.add_argument(
        "--sequence", action="append", nargs=2, metavar=("ID", "NPZ")
    )
    map_command.add_argument("--output-root", type=Path, default=Path("outputs/sites"))
    coverage = commands.add_parser(
        "verify-coverage", help="capture or replay stationary robot coverage points"
    )
    coverage.add_argument("--site", required=True)
    coverage.add_argument(
        "--point", action="append", nargs=3, metavar=("ID", "X", "Y"), required=True
    )
    coverage.add_argument(
        "--sequence", action="append", nargs=2, metavar=("ID", "NPZ")
    )
    coverage.add_argument("--output-root", type=Path, default=Path("outputs/sites"))
    samples = commands.add_parser(
        "capture-robot-samples", help="capture or replay a four-by-eight robot view matrix"
    )
    samples.add_argument("--site", required=True)
    samples.add_argument("--point", action="append", default=[])
    samples.add_argument("--replay-manifest", type=Path)
    samples.add_argument("--output-root", type=Path, default=Path("outputs/sites"))
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        if args.command == "preflight":
            report = run_preflight(
                args.site,
                args.master_uri,
                args.publisher_node,
                args.topic,
                args.samples,
                args.output_root,
            )
        elif args.command == "capture-background":
            report = run_background_capture(args.site, args.output_root)
        elif args.command == "calibrate-ground":
            report = run_ground_calibration(args.site, args.output_root)
        elif args.command == "calibrate-map":
            report = run_map_calibration(
                args.site, args.output_root, args.reference, sequences=args.sequence
            )
        elif args.command == "verify-coverage":
            report = run_coverage_verification(
                args.site,
                args.output_root,
                args.point,
                sequences=args.sequence,
            )
        else:
            report = run_robot_sample_capture(
                args.site,
                args.output_root,
                args.point,
                replay_manifest=args.replay_manifest,
            )
    except PreflightError as error:
        print(f"[FAIL] {error.code}\n{error}", file=sys.stderr)
        return 2
    site_output = Path(args.output_root) / report["site_id"]
    if args.command == "preflight":
        print("[PASS] Mid-360 point cloud is ready")
        print(f"Site:             {report['site_id']}")
        print(f"Topic:            {report['topic']}")
        print(f"Frames received:  {report['frames_received']}/{report['frames_requested']}")
        print(f"Observed rate:    {report['observed_rate_hz']:.2f} Hz")
        print(f"Points per frame: {report['points_per_frame_median']}")
        print(f"Report:           {site_output / 'preflight_report.json'}")
        print(
            "Next:             python work/mid360_deploy.py "
            f"capture-background --site {report['site_id']}"
        )
    elif args.command == "capture-background":
        print("[PASS] Empty-scene background created")
        print(f"Site:               {report['site_id']}")
        print(f"Frames captured:    {report['frames_captured']}/{report['frames_requested']}")
        print(f"Observed rate:      {report['capture_rate_hz']:.2f} Hz")
        print(f"Total points:       {report['total_points']}")
        print(f"Valid points:       {report['valid_points']}")
        print(f"Stable voxels:      {report['stable_voxels']}")
        print(f"Background:         {site_output / 'background.npz'}")
        print(
            "Next:               python work/mid360_deploy.py "
            f"calibrate-ground --site {report['site_id']}"
        )
    elif args.command == "calibrate-ground":
        print("[PASS] Ground coordinate frame calibrated")
        print(f"Site:              {report['site_id']}")
        print(f"Frames used:       {report['frames_used']}")
        print(f"Ground height:     {report['radar_height_m']:.3f} m")
        print(f"Ground inliers:    {report['raw_inliers_within_5cm']}")
        print(f"Median error:      {report['median_abs_error_m']:.4f} m")
        print(f"P95 error:         {report['p95_abs_error_m']:.4f} m")
        print(f"Transform:         {site_output / 'ground_transform.json'}")
        print(
            "Next:              python work/mid360_deploy.py "
            f"calibrate-map --site {report['site_id']}"
        )
    elif args.command == "calibrate-map":
        print("[PASS] Training-map calibration completed")
        print(f"Site:               {report['site_id']}")
        print(f"Mode:               {report['mode']}")
        print(f"Reference points:   {report['reference_count']}")
        print(f"RMSE:               {report['rmse_m']:.4f} m")
        print(f"Maximum error:      {report['max_error_m']:.4f} m")
        print(f"Transform:          {site_output / 'map_transform.json'}")
        print(
            "Next:               python work/mid360_deploy.py "
            f"verify-coverage --site {report['site_id']}"
        )
    elif args.command == "verify-coverage":
        print("[PASS] Robot coverage verified")
        print(f"Site:               {report['site_id']}")
        print(f"Mode:               {report['mode']}")
        print(f"Coverage points:    {report['point_count']}")
        for point_id, point in report["points"].items():
            print(
                f"  {point_id}: {point['frames_with_robot']}/{point['frames_total']} frames, "
                f"median {point['points_per_frame_median']:.1f} points, "
                f"error {point['position_error_m']:.3f} m"
            )
        print(f"Report:             {site_output / 'coverage_report.json'}")
        print(
            "Next:               python work/mid360_deploy.py "
            f"capture-robot-samples --site {report['site_id']}"
        )
    else:
        print("[PASS] Multi-view robot samples completed")
        print(f"Site:               {report['site_id']}")
        print(f"Mode:               {report['mode']}")
        print(f"Sample windows:     {report['window_count']}/32")
        print(f"Training windows:   {report['training_window_count']}")
        print(f"Holdout windows:    {report['holdout_window_count']}")
        print(f"Production ready:   {report['production_ready']}")
        print(f"Model:              {site_output / 'robot_identity_model.json'}")
        print(
            "Next:               python work/mid360_deploy.py "
            f"validate-tracking --site {report['site_id']}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
