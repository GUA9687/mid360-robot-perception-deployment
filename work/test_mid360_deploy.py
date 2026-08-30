"""Behavior tests for the stranger-facing Mid-360 deployment preflight."""

import json
import contextlib
import importlib
import io
import math
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import numpy as np

try:
    from mid360_deploy import (
        PreflightError,
        discover_pointcloud_source,
        run_background_capture,
        run_ground_calibration,
        run_map_calibration,
        run_coverage_verification,
        run_preflight,
    )
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_deploy import (
            PreflightError,
            discover_pointcloud_source,
            run_background_capture,
            run_ground_calibration,
            run_map_calibration,
            run_coverage_verification,
            run_preflight,
        )
    except (ImportError, ModuleNotFoundError):
        PreflightError = None
        discover_pointcloud_source = None
        run_background_capture = None
        run_ground_calibration = None
        run_map_calibration = None
        run_coverage_verification = None
        run_preflight = None

_deploy_module = importlib.import_module(run_preflight.__module__) if run_preflight else None
run_robot_sample_capture = (
    getattr(_deploy_module, "run_robot_sample_capture", None) if _deploy_module else None
)


class FakeMaster:
    def __init__(self, *, topic_type="sensor_msgs/PointCloud2", lookup_code=1):
        self.topic_type = topic_type
        self.lookup_code = lookup_code

    def getPublishedTopics(self, _caller_id, _subgraph):
        return [1, "topics", [["/livox/lidar", self.topic_type]]]

    def lookupNode(self, _caller_id, _node):
        return [self.lookup_code, "node", "http://publisher:34567/"]


def fake_probe_report(*, fields=("x", "y", "z", "intensity"), rate=10.0, counts=(20_000,) * 30):
    return {
        "topic": "/livox/lidar",
        "transport": {"host": "192.168.61.20", "port": 45678},
        "publisher_header_bytes": 50,
        "samples": len(counts),
        "observed_rate_hz": rate,
        "min_interval_s": 0.09,
        "max_interval_s": 0.11,
        "first_message": {
            "frame_id": "livox_frame",
            "point_step": 26,
            "fields": [
                {"name": name, "offset": index * 4, "datatype": 7, "count": 1}
                for index, name in enumerate(fields)
            ],
        },
        "snapshot_path": None,
        "snapshot_points": counts[0] if counts else 0,
        "point_counts": list(counts),
    }


class Mid360DeployTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(run_preflight, "mid360_deploy is not implemented")

    def test_discovers_publisher_uri_and_requires_pointcloud2_topic(self):
        """Catches exposing the dynamic ROS node URI to a new user."""
        source = discover_pointcloud_source(
            "http://master:11311/",
            "/livox_lidar_publisher2",
            "/livox/lidar",
            server_proxy_factory=lambda _uri: FakeMaster(),
        )

        self.assertEqual(source["node_uri"], "http://publisher:34567/")
        self.assertEqual(source["message_type"], "sensor_msgs/PointCloud2")
        with self.assertRaises(PreflightError) as raised:
            discover_pointcloud_source(
                "http://master:11311/",
                "/livox_lidar_publisher2",
                "/livox/lidar",
                server_proxy_factory=lambda _uri: FakeMaster(topic_type="std_msgs/String"),
            )
        self.assertEqual(raised.exception.code, "TOPIC_TYPE_MISMATCH")

    def test_success_creates_snapshot_report_and_reusable_site_config(self):
        """Catches a PASS result that does not feed the next deployment command."""
        def probe(_node_uri, _topic, _samples, snapshot_path):
            points = np.zeros(20_000, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
            np.savez_compressed(
                snapshot_path,
                points=points,
                metadata_json=np.asarray(json.dumps({"frame_id": "livox_frame"})),
            )
            return fake_probe_report()

        with tempfile.TemporaryDirectory() as directory:
            result = run_preflight(
                "my_site",
                "http://master:11311/",
                "/livox_lidar_publisher2",
                "/livox/lidar",
                30,
                Path(directory),
                discover=lambda *_args, **_kwargs: {
                    "node_uri": "http://publisher:34567/",
                    "message_type": "sensor_msgs/PointCloud2",
                },
                probe=probe,
            )
            site_dir = Path(directory) / "my_site"
            site = json.loads((site_dir / "site.json").read_text(encoding="utf-8"))
            report = json.loads(
                (site_dir / "preflight_report.json").read_text(encoding="utf-8")
            )
            with np.load(site_dir / "preflight_snapshot.npz", allow_pickle=False) as loaded:
                saved_count = len(loaded["points"])

        self.assertEqual(result["result"], "PASS")
        self.assertEqual(site["pointcloud"]["master_uri"], "http://master:11311/")
        self.assertEqual(report["points_per_frame_median"], 20_000)
        self.assertEqual(report["snapshot"], "preflight_snapshot.npz")
        self.assertEqual(saved_count, 20_000)

    def test_invalid_site_name_is_rejected_before_discovery(self):
        """Catches path traversal or ambiguous site directories."""
        called = []
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(PreflightError) as raised:
                run_preflight(
                    "../lab",
                    "http://master:11311/",
                    "/node",
                    "/topic",
                    30,
                    Path(directory),
                    discover=lambda *_args, **_kwargs: called.append(True),
                )
        self.assertEqual(raised.exception.code, "INVALID_SITE_ID")
        self.assertEqual(called, [])

    def test_failed_validation_leaves_no_final_site_or_report(self):
        """Catches a failed preflight looking deployable to the next command."""
        cases = (
            (fake_probe_report(fields=("x", "y")), "REQUIRED_FIELDS_MISSING"),
            (fake_probe_report(counts=(0,) * 30), "EMPTY_POINTCLOUD"),
            (fake_probe_report(rate=7.99), "POINTCLOUD_RATE_LOW"),
        )
        for probe_report, expected_code in cases:
            with self.subTest(expected_code=expected_code), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                with self.assertRaises(PreflightError) as raised:
                    run_preflight(
                        "failed_site",
                        "http://master:11311/",
                        "/node",
                        "/livox/lidar",
                        30,
                        root,
                        discover=lambda *_args, **_kwargs: {
                            "node_uri": "http://publisher:34567/",
                            "message_type": "sensor_msgs/PointCloud2",
                        },
                        probe=lambda *_args, **_kwargs: probe_report,
                    )
                self.assertEqual(raised.exception.code, expected_code)
                self.assertFalse((root / "failed_site" / "site.json").exists())
                self.assertFalse(
                    (root / "failed_site" / "preflight_report.json").exists()
                )

    @staticmethod
    def _background_site(root, site_id="empty_lab"):
        site_dir = root / site_id
        site_dir.mkdir()
        (site_dir / "site.json").write_text(
            json.dumps(
                {
                    "schema": "mid360-site-v1",
                    "site_id": site_id,
                    "pointcloud": {
                        "master_uri": "http://master:11311/",
                        "publisher_node": "/livox_lidar_publisher2",
                        "topic": "/livox/lidar",
                        "message_type": "sensor_msgs/PointCloud2",
                    },
                }
            ),
            encoding="utf-8",
        )
        (site_dir / "preflight_report.json").write_text(
            json.dumps({"result": "PASS"}), encoding="utf-8"
        )
        return site_dir

    def test_background_command_captures_two_batches_and_writes_selected_model(self):
        """Catches reverting to one 300-frame allocation or the old 5cm/70% defaults."""
        self.assertIsNotNone(run_background_capture)
        calls = []
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])

        def capture(_node_uri, _topic, count):
            batch = len(calls)
            calls.append(count)
            start = batch * 15.0
            frames = [np.array([(1.01, 2.01, 0.01)], dtype=dtype) for _ in range(count)]
            metadata = [
                {"seq": batch * count + index, "receive_monotonic_s": start + index * 0.1}
                for index in range(count)
            ]
            return {
                "frames": frames,
                "metadata": metadata,
                "receive_times": [item["receive_monotonic_s"] for item in metadata],
                "capture_rate_hz": 10.0,
                "min_interval_s": 0.1,
                "max_interval_s": 0.1,
            }

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            site_dir = self._background_site(root)
            report = run_background_capture(
                "empty_lab",
                root,
                discover=lambda *_args, **_kwargs: {
                    "node_uri": "http://publisher:34567/",
                    "message_type": "sensor_msgs/PointCloud2",
                },
                capture=capture,
            )
            from work.ros1_background_capture import load_raw_sequence_npz
            from work.mid360_background import load_background_npz
            sequence = load_raw_sequence_npz(site_dir / "empty_sequence.npz")
            model = load_background_npz(site_dir / "background.npz")
            updated_site = json.loads((site_dir / "site.json").read_text(encoding="utf-8"))

        self.assertEqual(calls, [150, 150])
        self.assertEqual(len(sequence["frames"]), 300)
        self.assertEqual(model["voxel_size"], 0.10)
        self.assertEqual(model["min_presence_ratio"], 0.50)
        self.assertEqual(report["stable_voxels"], 1)
        self.assertEqual(len(report["raw_sequence_sha256"]), 64)
        self.assertEqual(updated_site["artifacts"]["background"], "background.npz")

    def test_background_failure_does_not_replace_existing_outputs(self):
        """Catches an invalid second batch destroying the last accepted background."""
        self.assertIsNotNone(run_background_capture)
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        calls = []

        def capture(_node_uri, _topic, count):
            batch = len(calls); calls.append(count)
            start = 1.0 if batch == 0 else 0.5
            frames = [np.array([(1.0, 2.0, 0.0)], dtype=dtype) for _ in range(count)]
            metadata = [
                {"receive_monotonic_s": start + index * 0.001}
                for index in range(count)
            ]
            return {"frames": frames, "metadata": metadata, "receive_times": [m["receive_monotonic_s"] for m in metadata], "capture_rate_hz": 10.0}

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._background_site(root)
            (site_dir / "background.npz").write_bytes(b"accepted-background")
            with self.assertRaises(PreflightError) as raised:
                run_background_capture(
                    "empty_lab", root,
                    discover=lambda *_args, **_kwargs: {"node_uri": "http://publisher:34567/", "message_type": "sensor_msgs/PointCloud2"},
                    capture=capture,
                )
            current = (site_dir / "background.npz").read_bytes()

        self.assertEqual(raised.exception.code, "TIMESTAMP_ORDER_INVALID")
        self.assertEqual(current, b"accepted-background")

    @staticmethod
    def _ground_site(root, site_id="ground_lab"):
        from work.mid360_background import build_voxel_background, save_background_npz
        from work.ros1_background_capture import save_raw_sequence_npz

        site_dir = Mid360DeployTests._background_site(root, site_id)
        xs = np.linspace(-2.0, 2.0, 12)
        ys = np.linspace(-1.5, 1.5, 10)
        floor = np.array([(x, y, 1.5) for x in xs for y in ys], dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        frames = [floor.copy() for _ in range(300)]
        metadata = [{"receive_monotonic_s": index * 0.1} for index in range(300)]
        save_raw_sequence_npz(site_dir / "empty_sequence.npz", frames, metadata)
        model = build_voxel_background(frames, voxel_size=.10, min_presence_ratio=.50, min_range=.05)
        save_background_npz(site_dir / "background.npz", model)
        (site_dir / "background_report.json").write_text(
            json.dumps({"result": "PASS"}), encoding="utf-8"
        )
        return site_dir

    def test_ground_command_writes_transform_report_preview_and_site_index(self):
        """Catches a fitted plane that cannot be consumed by the live runtime."""
        self.assertIsNotNone(run_ground_calibration)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._ground_site(root)
            report = run_ground_calibration("ground_lab", root)
            from work.mid360_rerun_pipeline import load_ground_transform
            loaded = load_ground_transform(site_dir / "ground_transform.json")
            site = json.loads((site_dir / "site.json").read_text(encoding="utf-8"))
            preview_size = (site_dir / "ground_preview.png").stat().st_size

        self.assertEqual(report["result"], "PASS")
        self.assertAlmostEqual(report["radar_height_m"], 1.5, delta=.02)
        self.assertEqual(loaded["R"].shape, (3, 3))
        self.assertGreater(preview_size, 1000)
        self.assertEqual(site["artifacts"]["ground_transform"], "ground_transform.json")

    def test_ground_failure_does_not_replace_existing_transform(self):
        """Catches a poor refit destroying the last accepted ground frame."""
        self.assertIsNotNone(run_ground_calibration)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._ground_site(root)
            target = site_dir / "ground_transform.json"
            target.write_bytes(b"accepted-transform")
            with self.assertRaises(PreflightError) as raised:
                run_ground_calibration(
                    "ground_lab", root,
                    calibrate=lambda *_args, **_kwargs: (_ for _ in ()).throw(ValueError("poor plane")),
                )
            current = target.read_bytes()

        self.assertEqual(raised.exception.code, "GROUND_PLANE_NOT_FOUND")
        self.assertEqual(current, b"accepted-transform")

    @staticmethod
    def _map_site(root, site_id="map_lab"):
        site_dir = Mid360DeployTests._ground_site(root, site_id)
        transform = {
            "schema": "mid360-ground-transform-v1",
            "source_frame": "livox_frame",
            "target_frame": "mid360_ground",
            "ground_origin_in_lidar": [0, 0, 0],
            "rotation_world_from_lidar_rows": np.eye(3).tolist(),
        }
        (site_dir / "ground_transform.json").write_text(
            json.dumps(transform), encoding="utf-8"
        )
        (site_dir / "ground_report.json").write_text(
            json.dumps({"result": "PASS"}), encoding="utf-8"
        )
        return site_dir

    def test_map_command_captures_references_and_writes_runtime_transform(self):
        """Catches an interactive calibration that cannot be replayed or loaded."""
        self.assertIsNotNone(run_map_calibration)
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        captures = []
        centers = iter(((0.0, 0.0), (1.0, 0.0), (0.0, 1.0)))

        def capture(_node_uri, _topic, count):
            captures.append(count)
            frames = [np.array([(1.0, 2.0, .5)], dtype=dtype) for _ in range(count)]
            metadata = [{"receive_monotonic_s": index * .1} for index in range(count)]
            return {
                "frames": frames,
                "metadata": metadata,
                "receive_times": [m["receive_monotonic_s"] for m in metadata],
                "capture_rate_hz": 10.0,
            }

        def extract(_frames, _background, _transform):
            from work.mid360_map_calibration import TargetObservation
            return TargetObservation(next(centers), 100, 8000, 12, (.4, .4, 1.0))

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._map_site(root)
            report = run_map_calibration(
                "map_lab", root,
                (("origin", 0, 0), ("x_axis", 1, 0), ("y_axis", 0, 1)),
                input_fn=lambda _prompt: "",
                discover=lambda *_args, **_kwargs: {
                    "node_uri": "http://publisher:34567/",
                    "message_type": "sensor_msgs/PointCloud2",
                },
                capture=capture,
                extract=extract,
            )
            transform = json.loads(
                (site_dir / "map_transform.json").read_text(encoding="utf-8")
            )
            samples = json.loads(
                (site_dir / "map_reference_samples.json").read_text(encoding="utf-8")
            )
            preview_size = (site_dir / "map_preview.png").stat().st_size

        self.assertEqual(captures, [100, 100, 100])
        self.assertEqual(report["result"], "PASS")
        np.testing.assert_allclose(
            transform["rotation_training_from_ground_rows"],
            np.eye(2),
            atol=1e-12,
        )
        self.assertEqual(len(samples["references"]), 3)
        self.assertGreater(preview_size, 1000)

    def test_map_failure_does_not_replace_existing_transform(self):
        """Catches an invalid reference set replacing an accepted map."""
        self.assertIsNotNone(run_map_calibration)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._map_site(root)
            target = site_dir / "map_transform.json"
            target.write_bytes(b"accepted-map")
            with self.assertRaises(PreflightError) as raised:
                run_map_calibration(
                    "map_lab", root,
                    (("same", 0, 0), ("same", 1, 0), ("p2", 0, 1)),
                    input_fn=lambda _prompt: "",
                )
            current = target.read_bytes()

        self.assertEqual(raised.exception.code, "REFERENCE_ID_DUPLICATE")
        self.assertEqual(current, b"accepted-map")

    def test_map_replay_uses_all_saved_sequences_without_ros(self):
        """Catches Step 4 replay reconnecting to ROS or using only part of the references."""
        from work.ros1_background_capture import save_raw_sequence_npz
        from work.mid360_map_calibration import TargetObservation

        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        centers = iter(((0.0, 0.0), (1.0, 0.0), (0.0, 1.0)))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._map_site(root)
            sequences = []
            for point_id in ("origin", "east", "north"):
                path = root / f"{point_id}.npz"
                frames = [np.array([(1.0, 2.0, .5)], dtype=dtype) for _ in range(100)]
                save_raw_sequence_npz(path, frames, [{"seq": index} for index in range(100)])
                sequences.append((point_id, path))
            report = run_map_calibration(
                "map_lab",
                root,
                (("origin", 0, 0), ("east", 1, 0), ("north", 0, 1)),
                sequences=sequences,
                discover=lambda *_args, **_kwargs: self.fail("map replay must not discover ROS"),
                capture=lambda *_args, **_kwargs: self.fail("map replay must not capture ROS"),
                extract=lambda *_args, **_kwargs: TargetObservation(
                    next(centers), 100, 8000, 12, (.4, .4, 1.0)
                ),
            )
            saved = json.loads((site_dir / "map_report.json").read_text(encoding="utf-8"))
            raw_count = sum(
                (site_dir / f"map_reference_{point_id}.npz").is_file()
                for point_id in ("origin", "east", "north")
            )

        self.assertEqual(report["result"], "PASS")
        self.assertEqual(report["mode"], "replay")
        self.assertEqual(saved["mode"], "replay")
        self.assertEqual(raw_count, 3)

    def test_map_replay_rejects_partial_sequence_mapping_before_ros(self):
        """Catches silently mixing replay references with newly captured live references."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); self._map_site(root)
            with self.assertRaises(PreflightError) as raised:
                run_map_calibration(
                    "map_lab",
                    root,
                    (("origin", 0, 0), ("east", 1, 0), ("north", 0, 1)),
                    sequences=(("origin", root / "origin.npz"),),
                    discover=lambda *_args, **_kwargs: self.fail("invalid replay must stop before ROS"),
                )

        self.assertEqual(raised.exception.code, "MAP_INPUT_MIXED")

    @staticmethod
    def _coverage_site(root, site_id="coverage_lab"):
        site_dir = Mid360DeployTests._map_site(root, site_id)
        (site_dir / "map_transform.json").write_text(
            json.dumps(
                {
                    "schema": "mid360-map-transform-v1",
                    "rotation_training_from_ground_rows": np.eye(2).tolist(),
                    "translation_training_from_ground_m": [0.0, 0.0],
                }
            ),
            encoding="utf-8",
        )
        (site_dir / "map_report.json").write_text(
            json.dumps({"result": "PASS"}), encoding="utf-8"
        )
        return site_dir

    @staticmethod
    def _coverage_frames(center, robot_points=60):
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        rng = np.random.default_rng(818)
        frames = []
        for _ in range(100):
            shared = rng.normal((8.0, 8.0, .1), (.02, .02, .01), size=(80, 3))
            robot = rng.normal((center[0], center[1], .7), (.02, .02, .06), size=(robot_points, 3))
            xyz = np.vstack((shared, robot)).astype(np.float32)
            frame = np.empty(len(xyz), dtype=dtype)
            frame["x"], frame["y"], frame["z"] = xyz.T
            frames.append(frame)
        return frames

    def test_coverage_live_capture_writes_replayable_sequences_report_and_preview(self):
        """Catches a live-only coverage result that cannot be audited or replayed."""
        self.assertIsNotNone(run_coverage_verification)
        centers = iter(((0.0, 0.0), (1.0, 0.0), (0.0, 1.0)))
        capture_counts = []

        def capture(_node_uri, _topic, count):
            capture_counts.append(count)
            frames = self._coverage_frames(next(centers))
            metadata = [{"receive_monotonic_s": index * .1} for index in range(100)]
            return {"frames": frames, "metadata": metadata}

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._coverage_site(root)
            report = run_coverage_verification(
                "coverage_lab",
                root,
                (("origin", 0, 0), ("east", 1, 0), ("north", 0, 1)),
                input_fn=lambda _prompt: "",
                discover=lambda *_args, **_kwargs: {
                    "node_uri": "http://publisher:34567/",
                    "message_type": "sensor_msgs/PointCloud2",
                },
                capture=capture,
            )
            saved = json.loads((site_dir / "coverage_report.json").read_text(encoding="utf-8"))
            site = json.loads((site_dir / "site.json").read_text(encoding="utf-8"))
            preview_size = (site_dir / "coverage_preview.png").stat().st_size
            from work.ros1_background_capture import load_raw_sequence_npz
            replay_frames = len(load_raw_sequence_npz(site_dir / "coverage_origin.npz")["frames"])

        self.assertEqual(capture_counts, [100, 100, 100])
        self.assertEqual(report["result"], "PASS")
        self.assertEqual(report["mode"], "live")
        self.assertEqual(saved["points"]["east"]["frames_with_robot"], 100)
        self.assertEqual(replay_frames, 100)
        self.assertGreater(preview_size, 1000)
        self.assertEqual(site["artifacts"]["coverage_report"], "coverage_report.json")

    def test_coverage_replay_uses_saved_npz_without_ros_and_produces_same_metrics(self):
        """Catches historical validation silently reconnecting to live ROS."""
        self.assertIsNotNone(run_coverage_verification)
        from work.ros1_background_capture import save_raw_sequence_npz

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); self._coverage_site(root)
            sequences = []
            for point_id, center in (("origin", (0, 0)), ("east", (1, 0)), ("north", (0, 1))):
                path = root / f"source_{point_id}.npz"
                frames = self._coverage_frames(center)
                save_raw_sequence_npz(path, frames, [{"seq": index} for index in range(100)])
                sequences.append((point_id, path))
            report = run_coverage_verification(
                "coverage_lab",
                root,
                (("origin", 0, 0), ("east", 1, 0), ("north", 0, 1)),
                sequences=sequences,
                discover=lambda *_args, **_kwargs: self.fail("replay must not discover ROS"),
                capture=lambda *_args, **_kwargs: self.fail("replay must not capture ROS"),
            )

        self.assertEqual(report["result"], "PASS")
        self.assertEqual(report["mode"], "replay")
        self.assertEqual(report["points"]["origin"]["frames_with_robot"], 100)

    def test_coverage_rejects_mixed_input_and_failure_preserves_last_acceptance(self):
        """Catches partial replay or failed analysis replacing the accepted site state."""
        self.assertIsNotNone(run_coverage_verification)
        points = (("origin", 0, 0), ("east", 1, 0), ("north", 0, 1))
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._coverage_site(root)
            accepted = b'{"result":"PASS","accepted":true}\n'
            (site_dir / "coverage_report.json").write_bytes(accepted)
            with self.assertRaises(PreflightError) as mixed:
                run_coverage_verification(
                    "coverage_lab", root, points, sequences=(("origin", root / "one.npz"),)
                )
            self.assertEqual(mixed.exception.code, "COVERAGE_INPUT_MIXED")

            centers = iter(((0.0, 0.0), (1.0, 0.0), (0.0, 1.0)))
            def sparse_capture(_node_uri, _topic, _count):
                frames = self._coverage_frames(next(centers), robot_points=40)
                return {"frames": frames, "metadata": [{"seq": index} for index in range(100)]}

            with self.assertRaises(PreflightError) as failed:
                run_coverage_verification(
                    "coverage_lab", root, points,
                    input_fn=lambda _prompt: "",
                    discover=lambda *_args, **_kwargs: {
                        "node_uri": "http://publisher:34567/",
                        "message_type": "sensor_msgs/PointCloud2",
                    },
                    capture=sparse_capture,
                )
            current = (site_dir / "coverage_report.json").read_bytes()

        self.assertEqual(failed.exception.code, "COVERAGE_FAILED")
        self.assertEqual(current, accepted)

    def test_coverage_cli_prints_the_selected_output_root(self):
        """Catches CLI instructions pointing at the default path after a custom output root."""
        module = importlib.import_module(run_coverage_verification.__module__)
        report = {
            "result": "PASS",
            "site_id": "demo",
            "mode": "replay",
            "point_count": 3,
            "points": {
                "origin": {
                    "frames_with_robot": 100,
                    "frames_total": 100,
                    "points_per_frame_median": 60.0,
                    "position_error_m": .01,
                }
            },
        }
        output = io.StringIO()
        with mock.patch.object(module, "run_coverage_verification", return_value=report):
            with contextlib.redirect_stdout(output):
                result = module.main(
                    [
                        "verify-coverage", "--site", "demo",
                        "--output-root", "custom-root",
                        "--point", "origin", "0", "0",
                        "--point", "east", "1", "0",
                        "--point", "north", "0", "1",
                    ]
                )

        self.assertEqual(result, 0)
        self.assertIn(
            str(Path("custom-root") / "demo" / "coverage_report.json"),
            output.getvalue(),
        )

    @staticmethod
    def _robot_sample_site(root, site_id="sample_lab"):
        site_dir = Mid360DeployTests._coverage_site(root, site_id)
        points = {
            "p0": {"expected_training_xy_m": [1.0, 0.0]},
            "p1": {"expected_training_xy_m": [2.5, 0.0]},
            "p2": {"expected_training_xy_m": [3.5, 0.0]},
            "p3": {"expected_training_xy_m": [0.0, 3.5]},
        }
        (site_dir / "coverage_report.json").write_text(
            json.dumps({"result": "PASS", "points": points}), encoding="utf-8"
        )
        return site_dir

    def test_robot_samples_live_then_manifest_replay_share_one_model_path(self):
        """Catches replay reconnecting to ROS or building a different template contract."""
        self.assertIsNotNone(run_robot_sample_capture)
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        points = (("p0", (1.0, 0.0)), ("p1", (2.5, 0.0)), ("p2", (3.5, 0.0)), ("p3", (0.0, 3.5)))
        yaws = []
        capture_centers = []
        for _point_id, xy in points:
            bearing = math.atan2(xy[1], xy[0])
            yaws.extend(math.degrees(bearing + math.radians(index * 45)) for index in range(8))
            capture_centers.extend([xy] * 8)
        yaw_values = iter(yaws)
        center_values = iter(capture_centers)
        capture_calls = []
        rng = np.random.default_rng(419)

        def capture(_node_uri, _topic, count):
            capture_calls.append(count)
            center = next(center_values)
            frames = []
            for _ in range(count):
                xyz = rng.normal((center[0], center[1], .75), (.10, .08, .25), size=(120, 3)).astype(np.float32)
                frame = np.empty(len(xyz), dtype=dtype)
                frame["x"], frame["y"], frame["z"] = xyz.T
                frames.append(frame)
            return {"frames": frames, "metadata": [{"seq": index} for index in range(count)]}
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._robot_sample_site(root)
            live = run_robot_sample_capture(
                "sample_lab", root, ("p0", "p1", "p2", "p3"),
                input_fn=lambda _prompt: str(next(yaw_values)),
                discover=lambda *_args, **_kwargs: {
                    "node_uri": "http://publisher:34567/",
                    "message_type": "sensor_msgs/PointCloud2",
                },
                capture=capture,
            )
            manifest = site_dir / "robot_samples_manifest.json"
            replay = run_robot_sample_capture(
                "sample_lab", root, (), replay_manifest=manifest,
                discover=lambda *_args, **_kwargs: self.fail("replay must not discover ROS"),
                capture=lambda *_args, **_kwargs: self.fail("replay must not capture ROS"),
            )
            model = json.loads((site_dir / "robot_identity_model.json").read_text(encoding="utf-8"))

        self.assertEqual(capture_calls, [60] * 32)
        self.assertTrue(live["production_ready"])
        self.assertEqual(live["mode"], "live")
        self.assertTrue(replay["production_ready"])
        self.assertEqual(replay["mode"], "replay")
        self.assertEqual(model["holdout_view_bins"], [2, 6])

    def test_robot_samples_rejects_wrong_point_count_before_ros(self):
        """Catches a partial location matrix starting a long live capture."""
        self.assertIsNotNone(run_robot_sample_capture)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); self._robot_sample_site(root)
            with self.assertRaises(PreflightError) as raised:
                run_robot_sample_capture(
                    "sample_lab", root, ("p0", "p1", "p2"),
                    discover=lambda *_args, **_kwargs: self.fail("invalid plan must stop before ROS"),
                )
        self.assertEqual(raised.exception.code, "ROBOT_SAMPLE_POINT_COUNT")

    def test_incomplete_robot_samples_preserve_raw_evidence_without_model(self):
        """Catches one sparse window deleting the expensive 32-window capture evidence."""
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        frames = [np.array([(1.0, 0.0, .7)], dtype=dtype) for _ in range(60)]
        feature = {
            "extent_x_m": .4, "extent_y_m": .5, "extent_z_m": 1.2,
            "center_z_m": .7, "point_count": 100.0, "log_point_count": 4.615,
            "xy_eigen_major": .04, "xy_eigen_minor": .02, "xy_axis_ratio": 2.0,
            "voxel_count_10cm": 45.0, "point_density": 900.0,
            "center_x_m": 0.0, "center_y_m": 0.0,
        }
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); site_dir = self._robot_sample_site(root)
            with self.assertRaises(PreflightError) as raised:
                run_robot_sample_capture(
                    "sample_lab", root, ("p0", "p1", "p2", "p3"),
                    input_fn=lambda _prompt: "0",
                    discover=lambda *_args, **_kwargs: {
                        "node_uri": "http://publisher:34567/",
                        "message_type": "sensor_msgs/PointCloud2",
                    },
                    capture=lambda *_args, **_kwargs: {
                        "frames": frames,
                        "metadata": [{"seq": index} for index in range(60)],
                    },
                    feature_selector=lambda *_args, **_kwargs: tuple(dict(feature) for _ in range(56)),
                )
            report_exists = (site_dir / "robot_samples_report.json").is_file()
            manifest_exists = (site_dir / "robot_samples_manifest.json").is_file()
            raw_count = len(list((site_dir / "robot_samples").glob("*.npz")))
            model_exists = (site_dir / "robot_identity_model.json").exists()

        self.assertEqual(raised.exception.code, "ROBOT_SAMPLES_INCOMPLETE")
        self.assertTrue(report_exists)
        self.assertTrue(manifest_exists)
        self.assertEqual(raw_count, 32)
        self.assertFalse(model_exists)


if __name__ == "__main__":
    unittest.main()
