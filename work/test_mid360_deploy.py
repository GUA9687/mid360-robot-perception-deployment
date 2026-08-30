"""Behavior tests for the stranger-facing Mid-360 deployment preflight."""

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

try:
    from mid360_deploy import (
        PreflightError,
        discover_pointcloud_source,
        run_preflight,
    )
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_deploy import (
            PreflightError,
            discover_pointcloud_source,
            run_preflight,
        )
    except (ImportError, ModuleNotFoundError):
        PreflightError = None
        discover_pointcloud_source = None
        run_preflight = None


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


if __name__ == "__main__":
    unittest.main()
