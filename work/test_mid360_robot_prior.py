"""Behavior tests for synchronized robot-location weak priors."""

import unittest
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
from unittest import mock

import numpy as np

try:
    from mid360_robot_prior import BridgeRobotPriorSource,RobotPriorBuffer, SshRobotPriorSource, parse_location_csv_line
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_robot_prior import BridgeRobotPriorSource,RobotPriorBuffer, SshRobotPriorSource, parse_location_csv_line
    except (ImportError, ModuleNotFoundError):
        RobotPriorBuffer = None
        BridgeRobotPriorSource = None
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
        self.assertEqual(prior.theta, 0.0)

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

    def test_ssh_stream_forces_python_unbuffered_output(self):
        with tempfile.TemporaryDirectory() as directory:
            key=Path(directory)/"key"; known=Path(directory)/"known"
            key.write_text("x"); known.write_text("x")
            source=SshRobotPriorSource("172.20.0.47",key,known,np.eye(2),np.zeros(2),host_key_alias="192.168.2.123")
            process=mock.MagicMock(); process.stdout=io.StringIO(""); process.poll.return_value=0
            with mock.patch("subprocess.Popen",return_value=process) as popen:
                source.start(); source.close()
            command=popen.call_args.args[0]
        self.assertIn("python3 -u /opt/ros/humble/bin/ros2 topic echo /location --csv",command[-1])
        self.assertIn("HostKeyAlias=192.168.2.123",command)

    def test_bridge_prior_reuses_control_telemetry_and_transforms_to_tracking_frame(self):
        class Bridge:
            def latest_telemetry(self):
                return SimpleNamespace(location_xy=(1.0,3.0),location_received_at=10.0,location_score=.99,theta=.5)
        source=BridgeRobotPriorSource(Bridge(),np.array(((0.0,-1.0),(1.0,0.0))),np.array((1.0,2.0)))

        prior=source.latest_at(10.02)

        self.assertTrue(np.allclose(prior.tracking_xy,[1.0,0.0]))
        self.assertEqual((prior.timestamp,prior.score,prior.theta),(10.0,.99,.5))
        self.assertIs(source.start(),source)
        self.assertIsNone(source.close())

    def test_bridge_prior_never_uses_future_telemetry_and_keeps_last_eligible_sample(self):
        class Bridge:
            telemetry=SimpleNamespace(location_xy=(0.0,0.0),location_received_at=10.0,location_score=.95,theta=.1)
            def latest_telemetry(self):return self.telemetry
        bridge=Bridge();source=BridgeRobotPriorSource(bridge,np.eye(2),np.zeros(2))
        self.assertEqual(source.latest_at(10.01).timestamp,10.0)
        bridge.telemetry=SimpleNamespace(location_xy=(1.0,0.0),location_received_at=10.04,location_score=.96,theta=.2)

        selected=source.latest_at(10.02)

        self.assertEqual((selected.timestamp,selected.tracking_xy,selected.theta),(10.0,(0.0,0.0),.1))


if __name__ == "__main__":
    unittest.main()
