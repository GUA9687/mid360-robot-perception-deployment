import importlib.util
import json
from pathlib import Path
import tempfile
import struct
import unittest

import numpy as np


MODULE_PATH = Path(__file__).with_name("ros1_topic_probe.py")
SPEC = importlib.util.spec_from_file_location("ros1_topic_probe", MODULE_PATH)
PROBE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PROBE)


def encode_string(value):
    encoded = value.encode("utf-8")
    return struct.pack("<I", len(encoded)) + encoded


def make_payload():
    fields = [
        ("x", 0, 7, 1),
        ("y", 4, 7, 1),
        ("z", 8, 7, 1),
        ("intensity", 12, 7, 1),
        ("tag", 16, 2, 1),
        ("line", 17, 2, 1),
        ("timestamp", 18, 8, 1),
    ]
    point_data = b"".join(
        [
            struct.pack("<ffffBBd", 1.0, 2.0, 3.0, 4.0, 5, 6, 7.5),
            struct.pack("<ffffBBd", -1.0, -2.0, -3.0, 8.0, 9, 10, 11.5),
        ]
    )
    payload = [
        struct.pack("<III", 42, 100, 200),
        encode_string("livox_frame"),
        struct.pack("<II", 1, 2),
        struct.pack("<I", len(fields)),
    ]
    for name, offset, datatype, count in fields:
        payload.extend(
            [
                encode_string(name),
                struct.pack("<I", offset),
                struct.pack("<B", datatype),
                struct.pack("<I", count),
            ]
        )
    payload.extend(
        [
            struct.pack("<BII", 0, 26, 52),
            struct.pack("<I", len(point_data)),
            point_data,
            struct.pack("<B", 1),
        ]
    )
    return b"".join(payload)


class PointCloudDecodeTests(unittest.TestCase):
    def test_decodes_livox_point_fields_and_values(self):
        """Catches field-offset, dtype, endianness, or timestamp decoding bugs."""
        decode = getattr(PROBE, "decode_pointcloud_points", None)
        self.assertIsNotNone(decode, "decode_pointcloud_points is missing")

        metadata, points = decode(make_payload())

        self.assertEqual(metadata["frame_id"], "livox_frame")
        self.assertEqual(metadata["width"], 2)
        self.assertEqual(points.dtype.names, (
            "x", "y", "z", "intensity", "tag", "line", "timestamp"
        ))
        self.assertEqual(len(points), 2)
        self.assertAlmostEqual(float(points[0]["x"]), 1.0)
        self.assertAlmostEqual(float(points[1]["z"]), -3.0)
        self.assertEqual(int(points[0]["tag"]), 5)
        self.assertEqual(int(points[1]["line"]), 10)
        self.assertAlmostEqual(float(points[1]["timestamp"]), 11.5)

    def test_npz_round_trip_preserves_points_and_metadata(self):
        """Catches lossy snapshot files or metadata/point-count disagreement."""
        decode = getattr(PROBE, "decode_pointcloud_points", None)
        save = getattr(PROBE, "save_pointcloud_npz", None)
        self.assertIsNotNone(save, "save_pointcloud_npz is missing")
        metadata, points = decode(make_payload())

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "snapshot.npz"
            save(path, metadata, points)
            with np.load(path, allow_pickle=False) as loaded:
                restored = loaded["points"]
                restored_metadata = json.loads(str(loaded["metadata_json"]))

        self.assertEqual(restored.dtype, points.dtype)
        self.assertEqual(len(restored), 2)
        self.assertAlmostEqual(float(restored[1]["timestamp"]), 11.5)
        self.assertEqual(restored_metadata["frame_id"], "livox_frame")
        self.assertEqual(restored_metadata["width"], 2)


if __name__ == "__main__":
    unittest.main()
