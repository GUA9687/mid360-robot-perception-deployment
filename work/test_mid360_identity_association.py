"""Behavior tests for robot identity conflict detection and reassociation."""

import unittest

import numpy as np

try:
    from mid360_robot_tracking import RobotCandidate, TrackState
except ModuleNotFoundError:
    from work.mid360_robot_tracking import RobotCandidate, TrackState

try:
    from mid360_stonesoup_tracking import StoneSoupTrackingConfig
    from mid360_identity_policy import IdentityAnchor,IdentityAnchorLevel
    from mid360_identity_association import (
        IdentityAwareRobotTracker,
        RobotLocationPrior,
    )
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_stonesoup_tracking import StoneSoupTrackingConfig
        from work.mid360_identity_policy import IdentityAnchor,IdentityAnchorLevel
        from work.mid360_identity_association import (
            IdentityAwareRobotTracker,
            RobotLocationPrior,
        )
    except (ImportError, ModuleNotFoundError):
        StoneSoupTrackingConfig = None
        IdentityAwareRobotTracker = None
        RobotLocationPrior = None


def anchor(level,x=0.0,score=.99):
    return IdentityAnchor(level,(x,0.0),score,0.0,"TEST")


def candidate(x, y=0.0, count=40):
    center = np.array([x, y, 0.8], dtype=np.float64)
    offsets = np.column_stack(
        (
            np.linspace(-0.1, 0.1, count),
            np.tile([-0.1, 0.1], count // 2),
            np.linspace(-0.5, 0.5, count),
        )
    )
    points = center + offsets
    return RobotCandidate(
        points_xyz=points,
        center_xyz=center,
        min_xyz=np.percentile(points, 5.0, axis=0),
        max_xyz=np.percentile(points, 95.0, axis=0),
        extent_xyz=np.percentile(points, 95.0, axis=0)
        - np.percentile(points, 5.0, axis=0),
        point_count=count,
    )


class IdentityAssociationTests(unittest.TestCase):
    """Tests the exact static-lock failure mode observed on QR11→QR18."""

    def setUp(self):
        self.assertIsNotNone(
            IdentityAwareRobotTracker,
            "mid360_identity_association is not implemented",
        )

    @staticmethod
    def tracker():
        return IdentityAwareRobotTracker(
            (0.0, 0.0),
            StoneSoupTrackingConfig(
                initial_gate_m=0.5,
                mahalanobis_gate=9.21,
                confirm_hits=2,
                max_missed_frames=3,
                process_noise=0.25,
                measurement_noise_m=0.05,
            ),
            stationary_window_s=0.8,
            stationary_displacement_m=0.03,
            prior_conflict_displacement_m=0.30,
            reassociation_hits=3,
        )

    def test_location_prior_preserves_optional_map_yaw_and_old_constructor(self):
        old = RobotLocationPrior((0.0, 0.0), 1.0, 0.99)
        current = RobotLocationPrior((0.0, 0.0), 1.0, 0.99, theta=0.5)

        self.assertIsNone(old.theta)
        self.assertEqual(current.theta, 0.5)
        for invalid in (True, np.nan):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                RobotLocationPrior((0.0, 0.0), 1.0, 0.99, theta=invalid)

    def test_stationary_impostor_is_rejected_and_moving_robot_is_reassociated(self):
        """Catches QR11 static foreground remaining the selected robot after departure."""
        tracker = self.tracker()
        saw_uncertain = False
        result = None
        for index in range(15):
            timestamp = index * 0.1
            moving_x = index * 0.08
            result = tracker.step(
                timestamp,
                [candidate(0.0), candidate(moving_x)],
                RobotLocationPrior((moving_x, 0.0), timestamp, 0.99),
            )
            saw_uncertain |= result.state is TrackState.IDENTITY_UNCERTAIN

        self.assertTrue(saw_uncertain)
        self.assertEqual(result.state, TrackState.TRACKING)
        self.assertGreater(result.position_xyz[0], 0.75)
        self.assertEqual(result.identity_conflict_reason, "STATIC_TRACK_CONFLICTS_WITH_PRIOR")

    def test_stale_or_low_score_prior_is_ignored(self):
        """Catches an untrustworthy robot-local estimate overriding lidar association."""
        stale = RobotLocationPrior((1.0, 0.0), 0.0, 0.99)
        low_score = RobotLocationPrior((1.0, 0.0), 1.0, 0.79)

        self.assertFalse(stale.is_valid_for(1.0))
        self.assertFalse(low_score.is_valid_for(1.0))

    def test_prior_cannot_create_a_radar_track_without_candidates(self):
        """Catches `/location` becoming an unauthorized replacement for radar evidence."""
        tracker = self.tracker()
        first = tracker.step(0.0, [], RobotLocationPrior((0.0, 0.0), 0.0, 0.99))
        second = tracker.step(0.1, [], RobotLocationPrior((0.1, 0.0), 0.1, 0.99))

        self.assertEqual(first.state, TrackState.UNINITIALIZED)
        self.assertEqual(second.state, TrackState.UNINITIALIZED)
        self.assertIsNone(second.position_xyz)

    def test_structurally_compatible_prior_from_alias_module_is_normalized(self):
        class AliasPrior:
            tracking_xy=(0.0,0.0); timestamp=0.0; score=0.99
            def is_valid_for(self,receive_time): return receive_time==0.0
        result=self.tracker().step(0.0,[candidate(0.0)],AliasPrior())
        self.assertEqual(result.state,TrackState.UNINITIALIZED)

    def initialized_then_lost(self):
        tracker=self.tracker();strong=anchor(IdentityAnchorLevel.QR_STRONG)
        result=None
        for index in range(3):
            result=tracker.step(index*.1,[candidate(index*.01)],anchor=strong)
        self.assertEqual(result.state,TrackState.TRACKING)
        for timestamp in (.3,.4,.5,.6):
            result=tracker.step(timestamp,[],anchor=strong)
        self.assertEqual(result.state,TrackState.LOST)
        return tracker

    def test_lost_with_no_anchor_never_assigns_person_candidate(self):
        tracker=self.initialized_then_lost();none=anchor(IdentityAnchorLevel.NONE)
        for timestamp in (.7,.8,.9,1.0,1.1):
            result=tracker.step(timestamp,[candidate(.20,count=120)],anchor=none)
        self.assertEqual(result.state,TrackState.LOST)
        self.assertEqual(result.current_points_xyz.shape,(0,3))
        self.assertIsNone(result.position_xyz)

    def test_lost_with_weak_prior_stays_identity_uncertain(self):
        tracker=self.initialized_then_lost();weak=anchor(IdentityAnchorLevel.PRIOR_WEAK,.20,.65)
        for timestamp in (.7,.8,.9,1.0,1.1):
            result=tracker.step(timestamp,[candidate(.20,count=120)],anchor=weak)
        self.assertEqual(result.state,TrackState.IDENTITY_UNCERTAIN)
        self.assertEqual(result.current_points_xyz.shape,(0,3))

    def test_prior_strong_requires_five_hits_to_reassociate(self):
        tracker=self.initialized_then_lost();strong=anchor(IdentityAnchorLevel.PRIOR_STRONG,.20,.85)
        states=[]
        for timestamp in (.7,.8,.9,1.0,1.1):
            states.append(tracker.step(timestamp,[candidate(.20)],anchor=strong).state)
        self.assertEqual(states[:4],[TrackState.IDENTITY_UNCERTAIN]*4)
        self.assertEqual(states[4],TrackState.TRACKING)

    def test_qr_strong_requires_three_hits_to_reassociate(self):
        tracker=self.initialized_then_lost();strong=anchor(IdentityAnchorLevel.QR_STRONG,.20,.95)
        states=[]
        for timestamp in (.7,.8,.9):
            states.append(tracker.step(timestamp,[candidate(.20)],anchor=strong).state)
        self.assertEqual(states[:2],[TrackState.IDENTITY_UNCERTAIN]*2)
        self.assertEqual(states[2],TrackState.TRACKING)


if __name__ == "__main__":
    unittest.main()
