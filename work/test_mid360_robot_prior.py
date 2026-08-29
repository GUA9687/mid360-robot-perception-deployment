"""Behavior tests for synchronized robot-location weak priors."""

import unittest

import numpy as np

try:
    from mid360_robot_prior import RobotPriorBuffer, parse_location_csv_line
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_robot_prior import RobotPriorBuffer, parse_location_csv_line
    except (ImportError, ModuleNotFoundError):
        RobotPriorBuffer = None
        parse_location_csv_line = None


class RobotPriorTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(RobotPriorBuffer, "mid360_robot_prior is not implemented")

    def test_csv_parser_ignores_diagnostics_and_extracts_location_fields(self):
        """Catches ROS warnings or malformed CSV becoming fake position samples."""
        warning = "A message was lost!!!"
        line = "1781553393,501074688,map,0.993,-1.99,-0.97,0.05"

        self.assertIsNone(parse_location_csv_line(warning))
        self.assertEqual(
            parse_location_csv_line(line),
            {"score": 0.993, "training_xy": (-1.99, -0.97), "theta": 0.05},
        )

    def test_buffer_transforms_training_map_xy_and_uses_local_receipt_time(self):
        """Catches remote clock values being compared to local lidar monotonic time."""
        rotation = np.array([[0.0, -1.0], [1.0, 0.0]])
        translation = np.array([1.0, 2.0])
        buffer = RobotPriorBuffer(rotation, translation)

        accepted = buffer.update_csv_line(
            "1,2,map,0.99,1.0,3.0,0.0", received_time=10.25
        )
        prior = buffer.latest()

        self.assertTrue(accepted)
        self.assertEqual(prior.timestamp, 10.25)
        self.assertEqual(prior.score, 0.99)
        self.assertTrue(np.allclose(prior.tracking_xy, [1.0, 0.0]))

    def test_malformed_or_low_score_lines_do_not_replace_last_sample(self):
        """Catches a partial SSH line corrupting the last valid weak prior."""
        buffer = RobotPriorBuffer(np.eye(2), np.zeros(2))
        buffer.update_csv_line("1,2,map,0.95,0.5,0.6,0.0", received_time=4.0)

        self.assertFalse(buffer.update_csv_line("bad,line", received_time=4.1))
        self.assertEqual(buffer.latest().timestamp, 4.0)

    def test_latest_at_never_returns_a_prior_from_after_the_lidar_frame(self):
        """Catches processing latency making the newest asynchronous prior time-travel."""
        buffer = RobotPriorBuffer(np.eye(2), np.zeros(2))
        buffer.update_csv_line("1,2,map,0.95,0.1,0.0,0.0", received_time=10.00)
        buffer.update_csv_line("1,3,map,0.96,0.2,0.0,0.0", received_time=10.04)

        selected = buffer.latest_at(10.02)

        self.assertEqual(selected.timestamp, 10.00)
        self.assertEqual(selected.score, 0.95)


if __name__ == "__main__":
    unittest.main()
