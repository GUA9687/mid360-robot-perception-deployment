import math
import unittest

try:
    from mid360_robot_bridge_protocol import decode_message, encode_message
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_robot_bridge_protocol import decode_message, encode_message
    except (ImportError, ModuleNotFoundError):
        decode_message = encode_message = None


class BridgeProtocolTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(decode_message, "bridge protocol is not implemented")

    def test_round_trip_is_single_line_bounded_json(self):
        encoded = encode_message("external_pose", {"x": 1.0, "y": -2.0, "theta": 0.2, "score": 0.95})
        self.assertTrue(encoded.endswith(b"\n"))
        self.assertEqual(decode_message(encoded)["kind"], "external_pose")

    def test_rejects_unknown_non_object_boolean_nonfinite_and_oversize(self):
        lines = (
            b"[]\n", b'{"kind":"unknown"}\n',
            b'{"kind":"external_pose","x":true,"y":0,"theta":0,"score":0.95}\n',
            b'{"kind":"external_pose","x":NaN,"y":0,"theta":0,"score":0.95}\n',
            b"{" + b"x" * 8192 + b"}\n",
        )
        for line in lines:
            with self.subTest(line=line[:30]), self.assertRaises(ValueError):
                decode_message(line)

    def test_goto_requires_exact_three_finite_pose_values(self):
        for pose in ([0, 1], [0, 1, True], [0, 1, math.inf]):
            with self.subTest(pose=pose), self.assertRaises(ValueError):
                encode_message("goto", {"code_id": "00000021", "pose": pose})

    def test_manual_velocity_accepts_limits_and_rejects_invalid_frames(self):
        valid={"sequence":1,"linear_x_mps":.08,"angular_z_radps":.12,"valid_for_s":1.0}
        self.assertEqual(decode_message(encode_message("manual_velocity",valid))["sequence"],1)
        for update in ({"sequence":True},{"linear_x_mps":.081},{"angular_z_radps":.121},{"valid_for_s":1.001},{"valid_for_s":0}):
            payload={**valid,**update}
            with self.subTest(update=update),self.assertRaises(ValueError):encode_message("manual_velocity",payload)


if __name__ == "__main__": unittest.main()
