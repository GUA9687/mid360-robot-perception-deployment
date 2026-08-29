"""Behavior tests for the Stone Soup Kalman robot tracker adapter."""

import unittest

import numpy as np

try:
    from mid360_robot_tracking import (
        RobotCandidate,
        RobotPointWindow,
        RobotTrackingConfig,
        TrackState,
        process_robot_frame,
    )
except ModuleNotFoundError:
    from work.mid360_robot_tracking import (
        RobotCandidate,
        RobotPointWindow,
        RobotTrackingConfig,
        TrackState,
        process_robot_frame,
    )

try:
    from mid360_stonesoup_tracking import StoneSoupRobotTracker, StoneSoupTrackingConfig
    from mid360_identity_association import RobotLocationPrior
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_stonesoup_tracking import (
            StoneSoupRobotTracker,
            StoneSoupTrackingConfig,
        )
        from work.mid360_identity_association import RobotLocationPrior
    except (ImportError, ModuleNotFoundError):
        StoneSoupRobotTracker = None
        StoneSoupTrackingConfig = None
        RobotLocationPrior = None


def candidate(x, y=0.0):
    center = np.array([x, y, 0.8], dtype=np.float64)
    offsets = np.array(
        [
            [-0.10, -0.10, -0.50],
            [0.10, -0.10, 0.50],
            [-0.10, 0.10, 0.50],
            [0.10, 0.10, -0.50],
        ],
        dtype=np.float64,
    )
    points = center + offsets
    return RobotCandidate(
        points_xyz=points,
        center_xyz=center,
        min_xyz=points.min(axis=0),
        max_xyz=points.max(axis=0),
        extent_xyz=points.max(axis=0) - points.min(axis=0),
        point_count=len(points),
    )


class StoneSoupTrackerTests(unittest.TestCase):
    """Tests observable filtering and gating, not Stone Soup internals."""

    def setUp(self):
        self.assertIsNotNone(
            StoneSoupRobotTracker,
            "mid360_stonesoup_tracking is not implemented",
        )

    @staticmethod
    def config(**overrides):
        values = {
            "initial_gate_m": 0.5,
            "mahalanobis_gate": 9.21,
            "confirm_hits": 2,
            "max_missed_frames": 2,
            "process_noise": 0.25,
            "measurement_noise_m": 0.05,
        }
        values.update(overrides)
        return StoneSoupTrackingConfig(**values)

    def test_constant_velocity_track_reports_velocity_and_positive_covariance(self):
        """Catches a backend that smooths positions without estimating uncertainty."""
        tracker = StoneSoupRobotTracker((0.0, 0.0), self.config())

        result = None
        for index in range(12):
            result = tracker.step(index * 0.1, [candidate(index * 0.02)])

        self.assertEqual(result.state, TrackState.TRACKING)
        self.assertAlmostEqual(result.position_xyz[0], 0.22, delta=0.04)
        self.assertAlmostEqual(result.velocity_xy[0], 0.20, delta=0.06)
        covariance = tracker.covariance
        self.assertEqual(covariance.shape, (4, 4))
        self.assertTrue(np.all(np.linalg.eigvalsh(covariance) > 0.0))

    def test_mahalanobis_gate_rejects_statistically_impossible_candidate(self):
        """Catches reverting to a distance-only update that accepts a far outlier."""
        tracker = StoneSoupRobotTracker((0.0, 0.0), self.config())
        tracker.step(0.0, [candidate(0.0)])
        tracker.step(0.1, [candidate(0.02)])

        result = tracker.step(0.2, [candidate(2.0, 2.0)])

        self.assertEqual(result.state, TrackState.COASTING)
        self.assertEqual(result.current_points_xyz.shape, (0, 3))
        self.assertIsNone(result.association_distance_m)

    def test_lost_track_requires_initial_seed_for_reinitialization(self):
        """Catches a lost track attaching to arbitrary foreground elsewhere."""
        tracker = StoneSoupRobotTracker(
            (0.0, 0.0), self.config(max_missed_frames=1)
        )
        tracker.step(0.0, [candidate(0.0)])
        tracker.step(0.1, [candidate(0.02)])
        tracker.step(0.2, [])
        lost = tracker.step(0.3, [])
        distant = tracker.step(0.4, [candidate(2.0)])

        self.assertEqual(lost.state, TrackState.LOST)
        self.assertEqual(distant.state, TrackState.LOST)

    def test_common_frame_pipeline_accepts_stonesoup_tracker_protocol(self):
        """Catches the frame pipeline hard-coding the legacy tracker class."""
        tracker = StoneSoupRobotTracker((0.0, 0.0), self.config())
        config = RobotTrackingConfig(
            z_min_m=0.0,
            z_max_m=2.0,
            min_points=2,
            min_horizontal_extent_m=0.0,
            min_height_m=0.0,
        )
        window = RobotPointWindow(0.5)

        first = process_robot_frame(candidate(0.0).points_xyz, 0.0, tracker, window, config)
        second = process_robot_frame(candidate(0.02).points_xyz, 0.1, tracker, window, config)

        self.assertEqual(first.track.state, TrackState.UNINITIALIZED)
        self.assertEqual(second.track.state, TrackState.TRACKING)

    def test_common_frame_pipeline_forwards_optional_robot_prior(self):
        """Catches synchronized `/location` being dropped before identity association."""
        class PriorRecordingTracker:
            def __init__(self):
                self.prior = None

            def step(self, receive_time, candidates, prior=None):
                self.prior = prior
                base = StoneSoupRobotTracker((0.0, 0.0), self_outer.config(confirm_hits=1))
                return base.step(receive_time, candidates)

        self_outer = self
        tracker = PriorRecordingTracker()
        config = RobotTrackingConfig(
            z_min_m=0.0,
            z_max_m=2.0,
            min_points=2,
            min_horizontal_extent_m=0.0,
            min_height_m=0.0,
        )
        prior = RobotLocationPrior((0.0, 0.0), 0.0, 0.99)

        process_robot_frame(
            candidate(0.0).points_xyz,
            0.0,
            tracker,
            RobotPointWindow(0.5),
            config,
            prior=prior,
        )

        self.assertIs(tracker.prior, prior)


if __name__ == "__main__":
    unittest.main()
