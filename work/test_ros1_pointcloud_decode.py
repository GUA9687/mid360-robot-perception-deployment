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


class FakeNodeProxy:
    def __init__(self, host="127.0.0.1", port=43210):
        self.host = host
        self.port = port

    def requestTopic(self, caller_id, topic, protocols):
        return [1, "ready", ["TCPROS", self.host, self.port]]


class FakeSocket:
    def __init__(self, frames):
        publisher_header = b"callerid=/livox_lidar_publisher2"
        stream = [struct.pack("<I", len(publisher_header)), publisher_header]
        for payload in frames:
            stream.extend((struct.pack("<I", len(payload)), payload))
        self.buffer = bytearray(b"".join(stream))
        self.sent = []
        self.closed = False

    def settimeout(self, _value):
        return None

    def sendall(self, value):
        self.sent.append(bytes(value))

    def recv(self, size):
        value = bytes(self.buffer[:size])
        del self.buffer[:size]
        return value

    def close(self):
        self.closed = True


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

    def test_callable_probe_reads_all_frames_saves_first_and_reports_counts(self):
        """Catches the public wrapper needing to duplicate the low-level TCPROS loop."""
        probe = getattr(PROBE, "probe_pointcloud", None)
        self.assertIsNotNone(probe, "probe_pointcloud is missing")
        sock = FakeSocket([make_payload(), make_payload(), make_payload()])
        times = iter((1.0, 1.1, 1.2))
        with tempfile.TemporaryDirectory() as directory:
            snapshot = Path(directory) / "snapshot.npz"
            report = probe(
                "http://publisher:1234/",
                "/livox/lidar",
                3,
                snapshot,
                server_proxy_factory=lambda _uri: FakeNodeProxy(),
                connect=lambda _address, timeout: sock,
                clock=lambda: next(times),
            )
            with np.load(snapshot, allow_pickle=False) as loaded:
                saved_points = loaded["points"]

        self.assertEqual(report["samples"], 3)
        self.assertEqual(report["point_counts"], [2, 2, 2])
        self.assertAlmostEqual(report["observed_rate_hz"], 10.0)
        self.assertEqual(len(saved_points), 2)
        self.assertTrue(sock.closed)

    def test_callable_probe_closes_socket_when_frame_decode_fails(self):
        """Catches a malformed frame leaking the TCPROS connection."""
        probe = getattr(PROBE, "probe_pointcloud", None)
        self.assertIsNotNone(probe, "probe_pointcloud is missing")
        sock = FakeSocket([b"bad"])

        with self.assertRaises(Exception):
            probe(
                "http://publisher:1234/",
                "/livox/lidar",
                1,
                server_proxy_factory=lambda _uri: FakeNodeProxy(),
                connect=lambda _address, timeout: sock,
            )

        self.assertTrue(sock.closed)


if __name__ == "__main__":
    unittest.main()
