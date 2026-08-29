"""Behavior tests for dynamic tracking regression verdicts."""

import unittest

try:
    from mid360_tracking_regression import evaluate_route_acceptance
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_tracking_regression import evaluate_route_acceptance
    except (ImportError, ModuleNotFoundError):
        evaluate_route_acceptance = None


class TrackingRegressionTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(
            evaluate_route_acceptance,
            "mid360_tracking_regression is not implemented",
        )

    def test_centimeter_span_cannot_pass_with_high_tracking_coverage(self):
        """Catches the exact Leg 4 false high-TRACKING acceptance failure."""
        verdict = evaluate_route_acceptance(
            {
                "tracking_coverage": 0.997,
                "planar_center_span_m": 0.0146,
                "max_planar_jump_m": 0.013,
                "final_target_error_m": 2.20,
                "identity_uncertain_frames": 0,
                "prior_samples": 0,
            },
            route_distance_m=2.236,
        )

        self.assertFalse(verdict["accepted"])
        self.assertEqual(verdict["reason"], "STATIC_IDENTITY_LOCK")

    def test_good_dynamic_route_passes_all_thresholds(self):
        """Catches a verdict that rejects a long, continuous, bounded-jump trajectory."""
        verdict = evaluate_route_acceptance(
            {
                "tracking_coverage": 0.995,
                "planar_center_span_m": 2.05,
                "max_planar_jump_m": 0.10,
                "final_target_error_m": 0.12,
                "identity_uncertain_frames": 3,
                "prior_samples": 120,
            },
            route_distance_m=2.236,
        )

        self.assertTrue(verdict["accepted"])
        self.assertEqual(verdict["reason"], "PASS")

    def test_missing_prior_archive_requests_synchronized_capture(self):
        """Catches historical lidar-only archives being claimed as identity-verified."""
        verdict = evaluate_route_acceptance(
            {
                "tracking_coverage": 0.80,
                "planar_center_span_m": 1.80,
                "max_planar_jump_m": 0.12,
                "final_target_error_m": 0.20,
                "identity_uncertain_frames": 5,
                "prior_samples": 0,
            },
            route_distance_m=2.236,
        )

        self.assertFalse(verdict["accepted"])
        self.assertEqual(verdict["reason"], "NEEDS_SYNCHRONIZED_PRIOR_CAPTURE")


if __name__ == "__main__":
    unittest.main()
