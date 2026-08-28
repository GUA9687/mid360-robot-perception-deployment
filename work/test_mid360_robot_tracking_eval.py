"""Tests reproducible static-sequence robot tracking evaluation."""

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

try:
    import work.mid360_robot_tracking_eval as evaluator
except (ImportError, ModuleNotFoundError):
    evaluator = None


class RobotTrackingEvaluatorTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(evaluator, "mid360_robot_tracking_eval is not implemented")

    def test_static_acceptance_reports_each_threshold_without_hiding_failure(self):
        """Catches a single overall boolean hiding which static criterion failed."""
        before = {
            "tracking_coverage": 0.95,
            "max_planar_jump_m": 0.2,
            "planar_center_span_m": 0.15,
            "raw_measurement_planar_span_m": 0.25,
            "speed_median_mps": 0.10,
            "compensated_center_error_p95_m": 0.04,
            "tracked_center_seed_offset_m": 0.03,
        }
        after = {
            "tracking_coverage": 0.89,
            "max_planar_jump_m": 0.1,
            "planar_center_span_m": 0.02,
            "raw_measurement_planar_span_m": 0.03,
            "speed_median_mps": 0.01,
            "compensated_center_error_p95_m": 0.01,
            "tracked_center_seed_offset_m": 0.02,
        }

        acceptance = evaluator.static_acceptance(before, after, gate_m=0.5)

        self.assertTrue(acceptance["before_tracking_coverage_at_least_0_90"])
        self.assertTrue(acceptance["before_max_jump_within_gate"])
        self.assertTrue(acceptance["before_span_improved_at_least_20_percent"])
        self.assertFalse(acceptance["after_tracking_coverage_at_least_0_90"])
        self.assertTrue(acceptance["after_planar_span_at_most_0_05_m"])
        self.assertTrue(acceptance["before_speed_median_at_most_0_15_mps"])
        self.assertTrue(
            acceptance["before_compensated_center_error_p95_at_most_0_05_m"]
        )
        self.assertTrue(acceptance["before_seed_offset_at_most_0_10_m"])
        self.assertFalse(acceptance["overall_static_acceptance"])

    def test_evaluate_static_sequences_uses_exact_before_after_seeds(self):
        """Catches evaluating both archives with the same robot position hint."""
        calls = []

        def fake_runner(path, initial_xy, **kwargs):
            calls.append((Path(path).name, np.asarray(initial_xy).tolist()))
            return {
                "total_frames": 100,
                "tracking_coverage": 0.99,
                "max_planar_jump_m": 0.1,
                "planar_center_span_m": 0.02,
                "raw_measurement_planar_span_m": 0.04,
                "speed_median_mps": 0.01,
                "compensated_center_error_p95_m": 0.01,
                "filtered_center_median_xyz_m": [initial_xy[0], initial_xy[1], 0.8],
            }

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            motion_path = root / "motion.json"
            motion_path.write_text(
                json.dumps(
                    {
                        "before_move": {"center_median_xyz_m": [-2.8, -1.3, 0.9]},
                        "after_move": {"center_median_xyz_m": [-1.4, -1.6, 0.8]},
                    }
                ),
                encoding="utf-8",
            )
            report = evaluator.evaluate_static_sequences(
                before_path=root / "before.npz",
                after_path=root / "after.npz",
                motion_path=motion_path,
                background_path=root / "background.npz",
                transform_path=root / "transform.json",
                sequence_runner=fake_runner,
            )

        self.assertEqual(
            calls,
            [
                ("before.npz", [-2.8, -1.3]),
                ("after.npz", [-1.4, -1.6]),
            ],
        )
        self.assertEqual(report["schema"], "mid360-static-tracking-evaluation-v1")
        self.assertEqual(report["sequences"]["before"]["source"], "before.npz")
        self.assertEqual(report["sequences"]["after"]["source"], "after.npz")
        self.assertTrue(report["acceptance"]["overall_static_acceptance"])

    def test_invalid_motion_and_wrong_frame_count_are_rejected(self):
        """Catches malformed seed metadata or silently evaluating partial archives."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            bad_motion = root / "motion.json"
            bad_motion.write_text('{"before_move": {}}', encoding="utf-8")
            with self.assertRaises(ValueError):
                evaluator.evaluate_static_sequences(
                    root / "before.npz",
                    root / "after.npz",
                    bad_motion,
                    root / "background.npz",
                    root / "transform.json",
                    sequence_runner=lambda *args, **kwargs: {},
                )

        with self.assertRaisesRegex(ValueError, "100 frames"):
            evaluator.require_expected_frame_count({"total_frames": 99}, expected=100)

    def test_report_json_round_trip_is_deterministic_and_pickle_free(self):
        """Catches object serialization or nondeterministic report ordering."""
        report = {
            "schema": "mid360-static-tracking-evaluation-v1",
            "sequences": {"before": {"tracking_coverage": 0.99}},
            "acceptance": {"overall_static_acceptance": True},
        }
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "metrics.json"
            evaluator.save_report(output, report)
            first = output.read_bytes()
            evaluator.save_report(output, report)
            second = output.read_bytes()

        self.assertEqual(first, second)
        self.assertEqual(json.loads(first)["schema"], report["schema"])


if __name__ == "__main__":
    unittest.main()
