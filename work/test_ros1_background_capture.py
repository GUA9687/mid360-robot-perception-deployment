import importlib.util
from pathlib import Path
import tempfile
import struct
import unittest

import numpy as np


MODULE_PATH = Path(__file__).with_name("ros1_background_capture.py")
SPEC = importlib.util.spec_from_file_location("ros1_background_capture", MODULE_PATH)
CAPTURE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(CAPTURE)


POINT_DTYPE = np.dtype(
    [("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("tag", "u1"), ("line", "u1"), ("timestamp", "<f8")]
)


class FakeNodeProxy:
    def requestTopic(self, _caller_id, _topic, _protocols):
        return [1, "ready", ["TCPROS", "127.0.0.1", 45678]]


class FakeSocket:
    def __init__(self, payloads):
        header = b"publisher"
        chunks = [struct.pack("<I", len(header)), header]
        for payload in payloads:
            chunks.extend((struct.pack("<I", len(payload)), payload))
        self.buffer = bytearray(b"".join(chunks))
        self.closed = False

    def settimeout(self, _value): pass
    def sendall(self, _value): pass
    def recv(self, size):
        value = bytes(self.buffer[:size]); del self.buffer[:size]; return value
    def close(self): self.closed = True


class RawSequenceTests(unittest.TestCase):
    def test_raw_sequence_round_trip_preserves_frame_boundaries_dtype_and_livox_fields(self):
        """Catches concatenation or NPZ loading that loses frame cuts, fields, or timestamps."""
        pack = getattr(CAPTURE, "pack_raw_sequence", None)
        unpack = getattr(CAPTURE, "unpack_raw_sequence", None)
        save = getattr(CAPTURE, "save_raw_sequence_npz", None)
        load = getattr(CAPTURE, "load_raw_sequence_npz", None)
        self.assertIsNotNone(pack, "pack_raw_sequence is missing")
        self.assertIsNotNone(unpack, "unpack_raw_sequence is missing")
        self.assertIsNotNone(save, "save_raw_sequence_npz is missing")
        self.assertIsNotNone(load, "load_raw_sequence_npz is missing")
        frames = [
            np.array([(1, 2, 3, 4, 5, 6, 7.25), (-1, -2, -3, 8, 9, 10, 11.5)], dtype=POINT_DTYPE),
            np.array([], dtype=POINT_DTYPE),
            np.array([(0.1, 0.2, 0.3, 0.4, 1, 2, 13.75)], dtype=POINT_DTYPE),
        ]
        metadata = [{"seq": 1, "stamp": {"sec": 10, "nsec": 20}}, {"seq": 2}, {"seq": 3, "frame_id": "livox"}]

        packed = pack(frames, metadata)
        self.assertEqual(packed["frame_offsets"].tolist(), [0, 2, 2, 3])
        restored_before_save = unpack(packed)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "sequence.npz"
            save(path, frames, metadata)
            restored = load(path)

        self.assertEqual(restored_before_save["metadata"], metadata)
        self.assertEqual(restored["metadata"], metadata)
        self.assertEqual(len(restored["frames"]), 3)
        for expected, actual in zip(frames, restored["frames"]):
            self.assertEqual(actual.dtype, POINT_DTYPE)
            np.testing.assert_array_equal(actual, expected)
        self.assertEqual(float(restored["frames"][0][1]["timestamp"]), 11.5)

    def test_unpack_and_load_reject_non_list_or_mismatched_metadata(self):
        """Catches corrupt archives returning metadata that cannot describe reconstructed frames."""
        unpack = getattr(CAPTURE, "unpack_raw_sequence", None)
        load = getattr(CAPTURE, "load_raw_sequence_npz", None)
        self.assertIsNotNone(unpack, "unpack_raw_sequence is missing")
        self.assertIsNotNone(load, "load_raw_sequence_npz is missing")
        point_data = np.array([(1, 2, 3, 4, 5, 6, 7)], dtype=POINT_DTYPE)
        packed = {"points": point_data, "frame_offsets": np.array([0, 1], dtype=np.int64)}
        for metadata in ({"seq": 1}, [], [object()]):
            with self.subTest(metadata=repr(metadata)):
                with self.assertRaises(ValueError):
                    unpack({**packed, "metadata": metadata})
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "malformed.npz"
            np.savez_compressed(
                path,
                points=point_data,
                frame_offsets=np.array([0, 1], dtype=np.int64),
                metadata_json=np.array('{"not": "a list"}'),
            )
            with self.assertRaises(ValueError):
                load(path)

    def test_capture_memory_preflight_allows_expected_300_frame_layout_and_rejects_excess(self):
        """Catches unbounded multi-frame retention before it can exhaust local capture memory."""
        preflight = getattr(CAPTURE, "preflight_capture_memory", None)
        self.assertIsNotNone(preflight, "preflight_capture_memory is missing")

        expected = preflight(300, 20_000, POINT_DTYPE.itemsize)

        self.assertTrue(expected["allowed"])
        self.assertEqual(expected["raw_sequence_bytes"], 300 * 20_000 * 26)
        self.assertGreaterEqual(expected["estimated_peak_bytes"], expected["raw_sequence_bytes"] * 3)
        with self.assertRaises(ValueError):
            preflight(400, 20_000, POINT_DTYPE.itemsize)

    def test_callable_batch_capture_returns_frames_times_rate_and_closes_socket(self):
        """Catches the deployment command needing a second TCPROS implementation."""
        capture = getattr(CAPTURE, "capture_pointcloud_frames", None)
        self.assertIsNotNone(capture, "capture_pointcloud_frames is missing")
        sock = FakeSocket((b"a", b"b", b"c"))
        decoded = iter(
            (
                ({"seq": 1}, np.zeros(2, dtype=POINT_DTYPE)),
                ({"seq": 2}, np.zeros(3, dtype=POINT_DTYPE)),
                ({"seq": 3}, np.zeros(4, dtype=POINT_DTYPE)),
            )
        )
        times = iter((1.0, 1.1, 1.2))

        result = capture(
            "http://publisher:1234/",
            "/livox/lidar",
            3,
            server_proxy_factory=lambda _uri: FakeNodeProxy(),
            connect=lambda _address, timeout: sock,
            clock=lambda: next(times),
            decode=lambda _payload: next(decoded),
        )

        self.assertEqual([len(frame) for frame in result["frames"]], [2, 3, 4])
        self.assertEqual(
            [item["receive_monotonic_s"] for item in result["metadata"]],
            [1.0, 1.1, 1.2],
        )
        self.assertAlmostEqual(result["capture_rate_hz"], 10.0)
        self.assertTrue(sock.closed)

    def test_callable_batch_capture_closes_socket_on_decode_error(self):
        """Catches a failed batch leaving the publisher connection open."""
        capture = getattr(CAPTURE, "capture_pointcloud_frames", None)
        self.assertIsNotNone(capture, "capture_pointcloud_frames is missing")
        sock = FakeSocket((b"bad",))

        with self.assertRaisesRegex(ValueError, "decode failed"):
            capture(
                "http://publisher:1234/",
                "/livox/lidar",
                1,
                server_proxy_factory=lambda _uri: FakeNodeProxy(),
                connect=lambda _address, timeout: sock,
                decode=lambda _payload: (_ for _ in ()).throw(ValueError("decode failed")),
            )

        self.assertTrue(sock.closed)


if __name__ == "__main__":
    unittest.main()
