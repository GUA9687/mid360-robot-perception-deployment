"""Behavior tests for the audited floor-QR target registry."""

import unittest

try:
    from mid360_qr_targets import QR_TARGETS, get_qr_target, qr_targets_payload
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_qr_targets import QR_TARGETS, get_qr_target, qr_targets_payload
    except (ImportError, ModuleNotFoundError):
        QR_TARGETS = None
        get_qr_target = None
        qr_targets_payload = None


class QrTargetTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(QR_TARGETS, "mid360_qr_targets is not implemented")

    def test_registry_has_exact_audited_coordinates_and_origin(self):
        targets = {target.code_id: target for target in QR_TARGETS}
        self.assertEqual(len(targets), 7)
        self.assertEqual(
            (targets["00000013"].x_m, targets["00000013"].y_m, targets["00000013"].yaw_rad),
            (0.0, 0.0, 0.0),
        )
        self.assertEqual((targets["00000017"].x_m, targets["00000017"].y_m), (-2.0, -2.0))

    def test_registry_order_and_labels_are_stable_for_the_dashboard(self):
        self.assertEqual(
            [target.code_id for target in QR_TARGETS],
            ["00000013", "00000012", "00000011", "00000014", "00000017", "00000018", "00000021"],
        )
        self.assertEqual(QR_TARGETS[0].label, "QR13 · 原点")

    def test_lookup_rejects_unknown_non_string_and_boolean_ids(self):
        for value in ("00009999", 13, True, None):
            with self.subTest(value=value), self.assertRaises((KeyError, TypeError, ValueError)):
                get_qr_target(value)

    def test_payload_is_json_safe_and_returns_copies(self):
        first = qr_targets_payload()
        self.assertEqual((first["schema"], first["frame"]), ("mid360-qr-targets-v1", "training_map"))
        first["targets"][0]["x_m"] = 99.0
        self.assertEqual(qr_targets_payload()["targets"][0]["x_m"], 0.0)


if __name__ == "__main__":
    unittest.main()
