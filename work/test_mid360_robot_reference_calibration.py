import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

try:
    import mid360_robot_reference_calibration as CALIBRATION
except (ImportError, ModuleNotFoundError):
    try:
        from work import mid360_robot_reference_calibration as CALIBRATION
    except (ImportError, ModuleNotFoundError):
        CALIBRATION = None

ReferenceCalibrationSample = None if CALIBRATION is None else CALIBRATION.ReferenceCalibrationSample
RobotReferenceCalibration = None if CALIBRATION is None else CALIBRATION.RobotReferenceCalibration
load_robot_reference_calibration = None if CALIBRATION is None else CALIBRATION.load_robot_reference_calibration
fit_robot_reference_calibration = None if CALIBRATION is None else getattr(CALIBRATION, "fit_robot_reference_calibration", None)
evaluate_robot_reference_calibration = None if CALIBRATION is None else getattr(CALIBRATION, "evaluate_robot_reference_calibration", None)


class RobotReferenceCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(
            RobotReferenceCalibration,
            "mid360_robot_reference_calibration is not implemented",
        )

    @staticmethod
    def model():
        return RobotReferenceCalibration(
            version="test-v1",
            rotation_rows=((1.0, 0.0), (0.0, 1.0)),
            translation_m=(0.03, -0.02),
            body_centroid_offset_m=(0.12, -0.04),
            fit={"rmse_m": 0.01},
        )

    def test_apply_returns_base_reference_after_yaw_rotated_centroid_offset(self):
        model = self.model()

        yaw_zero = model.apply((1.12, 1.96), 0.0)
        yaw_ninety = model.apply((1.04, 2.12), np.pi / 2.0)

        self.assertTrue(np.allclose(yaw_zero, [1.03, 1.98], atol=1e-12))
        self.assertTrue(np.allclose(yaw_ninety, [1.03, 1.98], atol=1e-12))
        self.assertFalse(np.shares_memory(yaw_zero, yaw_ninety))

    def test_model_rejects_nonfinite_boolean_and_nonorthogonal_parameters(self):
        cases = (
            {"rotation_rows": ((1.0, 0.2), (0.0, 1.0))},
            {"translation_m": (True, 0.0)},
            {"body_centroid_offset_m": (np.nan, 0.0)},
        )
        for override in cases:
            values = {
                "version": "bad",
                "rotation_rows": ((1.0, 0.0), (0.0, 1.0)),
                "translation_m": (0.0, 0.0),
                "body_centroid_offset_m": (0.0, 0.0),
                "fit": {},
                **override,
            }
            with self.subTest(override=override), self.assertRaises(ValueError):
                RobotReferenceCalibration(**values)

    def test_json_loader_round_trips_and_rejects_wrong_schema(self):
        model = self.model()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "calibration.json"
            path.write_text(
                json.dumps(model.to_dict(), ensure_ascii=False), encoding="utf-8"
            )
            loaded = load_robot_reference_calibration(path)
            bad = model.to_dict()
            bad["schema"] = "wrong"
            path.write_text(json.dumps(bad), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "schema"):
                load_robot_reference_calibration(path)

        self.assertEqual(loaded.version, "test-v1")
        self.assertTrue(np.allclose(loaded.apply((0.0, 0.0), 0.0), [-0.09, 0.02]))

    @staticmethod
    def synthetic_samples():
        delta = np.deg2rad(2.0)
        correction = np.array(
            ((np.cos(delta), -np.sin(delta)), (np.sin(delta), np.cos(delta)))
        )
        translation = np.array((0.03, -0.02))
        body_offset = np.array((0.12, -0.04))
        windows = (
            ("00000012", (0.0, -1.0), -1.7),
            ("00000012", (0.0, -1.0), -0.4),
            ("00000013", (0.0, 0.0), -1.2),
            ("00000013", (0.0, 0.0), 0.2),
            ("00000021", (0.0, 1.0), -0.9),
            ("00000021", (0.0, 1.0), 0.6),
            ("00000018", (-2.0, -1.0), -2.4),
            ("00000018", (-2.0, -1.0), -0.1),
        )
        samples = []
        for index, (qr_id, robot_xy, yaw) in enumerate(windows):
            yaw_rotation = np.array(
                ((np.cos(yaw), -np.sin(yaw)), (np.sin(yaw), np.cos(yaw)))
            )
            robot = np.asarray(robot_xy, dtype=np.float64)
            centroid = correction.T @ (robot - translation + yaw_rotation @ body_offset)
            samples.append(
                ReferenceCalibrationSample(
                    qr_id,
                    tuple(centroid),
                    tuple(robot),
                    yaw,
                    0.99,
                    100.0 + index,
                )
            )
        return samples

    def test_fit_recovers_known_joint_correction_and_reports_residuals(self):
        self.assertIsNotNone(fit_robot_reference_calibration)

        model, report = fit_robot_reference_calibration(self.synthetic_samples())
        evaluation = evaluate_robot_reference_calibration(model, self.synthetic_samples())

        expected_delta = np.deg2rad(2.0)
        self.assertAlmostEqual(
            np.arctan2(model.rotation_rows[1][0], model.rotation_rows[0][0]),
            expected_delta,
            places=6,
        )
        self.assertTrue(np.allclose(model.translation_m, [0.03, -0.02], atol=1e-6))
        self.assertTrue(np.allclose(model.body_centroid_offset_m, [0.12, -0.04], atol=1e-6))
        self.assertLess(report["rmse_m"], 1e-6)
        self.assertLess(evaluation["max_error_m"], 1e-6)
        self.assertEqual(evaluation["sample_count"], 8)
        self.assertEqual(evaluation["qr_ids"], ["00000012", "00000013", "00000018", "00000021"])

    def test_fit_rejects_insufficient_collinear_or_low_yaw_diversity_samples(self):
        self.assertIsNotNone(fit_robot_reference_calibration)
        valid = self.synthetic_samples()
        collinear = [sample for sample in valid if sample.qr_id != "00000018"]
        low_yaw = [
            ReferenceCalibrationSample(
                sample.qr_id,
                sample.centroid_training_xy,
                sample.robot_training_xy,
                0.01 * index,
                sample.score,
                sample.timestamp,
            )
            for index, sample in enumerate(valid)
        ]

        with self.assertRaisesRegex(ValueError, "at least 6"):
            fit_robot_reference_calibration(valid[:5])
        with self.assertRaisesRegex(ValueError, "non-collinear"):
            fit_robot_reference_calibration(collinear)
        with self.assertRaisesRegex(ValueError, "yaw span"):
            fit_robot_reference_calibration(low_yaw)


if __name__ == "__main__":
    unittest.main()
