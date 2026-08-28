"""Behavior tests for deterministic Mid-360 robot candidates and tracking."""

import unittest

import numpy as np

try:
    import work.mid360_robot_tracking as tracking
except (ImportError, ModuleNotFoundError):
    tracking = None

if tracking is None:
    RobotCandidate = None
    RobotTrackingConfig = None
    generate_robot_candidates = None
    RobotTracker = None
    RobotTrackResult = None
    TrackState = None
else:
    RobotCandidate = tracking.RobotCandidate
    RobotTrackingConfig = tracking.RobotTrackingConfig
    generate_robot_candidates = tracking.generate_robot_candidates
    RobotTracker = getattr(tracking, "RobotTracker", None)
    RobotTrackResult = getattr(tracking, "RobotTrackResult", None)
    TrackState = getattr(tracking, "TrackState", None)


class RobotCandidateTests(unittest.TestCase):
    """Each test names a concrete candidate-generation regression."""

    def setUp(self):
        self.assertIsNotNone(
            RobotTrackingConfig,
            "mid360_robot_tracking candidate API is not implemented",
        )

    @staticmethod
    def permissive_config(**overrides):
        values = {
            "grid_size_m": 0.15,
            "z_min_m": 0.0,
            "z_max_m": 2.0,
            "min_points": 2,
            "max_points": 1000,
            "min_horizontal_extent_m": 0.0,
            "max_horizontal_extent_m": 2.0,
            "min_height_m": 0.0,
            "max_height_m": 2.0,
        }
        values.update(overrides)
        return RobotTrackingConfig(**values)

    def test_xy_components_merge_vertical_layers_and_split_distant_objects(self):
        """Catches 3D clustering that splits one robot into height layers."""
        robot_a = np.array(
            [
                [0.01, 0.01, 0.20],
                [0.04, 0.02, 1.20],
                [0.16, 0.01, 0.30],
                [0.18, 0.03, 1.30],
            ],
            dtype=np.float64,
        )
        robot_b = np.array(
            [
                [2.00, 0.00, 0.25],
                [2.04, 0.02, 1.25],
                [2.16, 0.01, 0.35],
            ],
            dtype=np.float64,
        )

        candidates = generate_robot_candidates(
            np.vstack((robot_a, robot_b)), self.permissive_config()
        )

        self.assertEqual([candidate.point_count for candidate in candidates], [4, 3])
        self.assertTrue(np.allclose(candidates[0].center_xyz, [0.10, 0.015, 0.75]))
        self.assertTrue(np.allclose(candidates[1].center_xyz, [2.04, 0.01, 0.35]))

    def test_candidate_bounds_use_percentiles_instead_of_single_edge_return(self):
        """Catches one edge return making the robot box implausibly wide."""
        x = np.linspace(0.0, 0.9, 40)
        core = np.column_stack((x, np.zeros_like(x), np.linspace(0.2, 1.2, 40)))
        bridge = np.array([[1.00, 0.0, 0.5], [1.10, 0.0, 0.5], [1.20, 0.0, 0.5]])

        candidates = generate_robot_candidates(
            np.vstack((core, bridge)), self.permissive_config(max_horizontal_extent_m=3.0)
        )

        self.assertEqual(len(candidates), 1)
        self.assertLess(candidates[0].max_xyz[0], 1.15)
        self.assertGreater(candidates[0].max_xyz[0], 0.85)

    def test_candidates_are_copy_owned_and_deterministically_ordered(self):
        """Catches caller mutation and set-order changing candidate identity."""
        left = np.array([[-1.0, 0.0, 0.2], [-0.9, 0.0, 0.8], [-0.8, 0.0, 1.2]])
        right = np.array([[1.0, 0.0, 0.2], [1.1, 0.0, 0.8], [1.2, 0.0, 1.2]])
        points = np.vstack((right, left))

        candidates = generate_robot_candidates(points, self.permissive_config())
        saved = candidates[0].points_xyz.copy()
        points[:] = 99.0

        self.assertEqual(len(candidates), 2)
        self.assertLess(candidates[0].center_xyz[0], candidates[1].center_xyz[0])
        self.assertTrue(np.array_equal(candidates[0].points_xyz, saved))

    def test_geometry_filters_remove_tiny_noise_and_oversized_structure(self):
        """Catches unfiltered noise or a wall becoming the robot candidate."""
        tiny = np.array([[0.0, 0.0, 0.5]])
        robot = np.array(
            [[1.0, 0.0, 0.2], [1.1, 0.0, 0.8], [1.2, 0.0, 1.2]], dtype=float
        )
        wall_x = np.arange(3.0, 5.1, 0.1)
        wall = np.column_stack((wall_x, np.zeros_like(wall_x), np.full_like(wall_x, 0.8)))

        candidates = generate_robot_candidates(
            np.vstack((tiny, robot, wall)),
            self.permissive_config(max_horizontal_extent_m=0.8),
        )

        self.assertEqual(len(candidates), 1)
        self.assertTrue(np.allclose(candidates[0].center_xyz, [1.1, 0.0, 0.8]))

    def test_invalid_points_and_configuration_are_rejected(self):
        """Catches silent malformed arrays, NaNs, bool counts, and inverted limits."""
        config = self.permissive_config()
        invalid_arrays = [
            np.zeros((3, 2)),
            np.array([[0.0, 0.0, np.nan]]),
            np.array(["not", "numeric", "xyz"]),
        ]
        for points in invalid_arrays:
            with self.subTest(points=repr(points)):
                with self.assertRaises(ValueError):
                    generate_robot_candidates(points, config)

        invalid_configs = [
            {"grid_size_m": 0.0},
            {"z_min_m": 2.0, "z_max_m": 1.0},
            {"min_points": True},
            {"min_points": 0},
            {"max_points": 1, "min_points": 2},
            {"min_horizontal_extent_m": -0.1},
            {"alpha": 1.1},
            {"beta": np.inf},
            {"max_missed_frames": -1},
        ]
        for overrides in invalid_configs:
            with self.subTest(overrides=overrides):
                with self.assertRaises(ValueError):
                    self.permissive_config(**overrides)


class RobotTrackerTests(unittest.TestCase):
    """Tests the observable state, association, and filtering contracts."""

    def setUp(self):
        self.assertIsNotNone(RobotTracker, "RobotTracker is not implemented")

    @staticmethod
    def config(**overrides):
        values = {
            "initial_gate_m": 0.5,
            "association_gate_m": 0.4,
            "confirm_hits": 2,
            "max_missed_frames": 2,
            "alpha": 0.6,
            "beta": 0.15,
            "extent_alpha": 0.4,
        }
        values.update(overrides)
        return RobotTrackingConfig(**values)

    @staticmethod
    def candidate_at(x, y=0.0, *, extent=(0.4, 0.6, 1.2), count=30):
        center = np.array([x, y, 0.8], dtype=np.float64)
        extent = np.asarray(extent, dtype=np.float64)
        offsets = np.linspace(-0.5, 0.5, count)[:, None] * extent[None, :]
        points = center + offsets
        return RobotCandidate(
            points_xyz=points,
            center_xyz=center,
            min_xyz=center - extent / 2,
            max_xyz=center + extent / 2,
            extent_xyz=extent,
            point_count=count,
        )

    def establish_track(self, tracker):
        first = tracker.step(0.0, [self.candidate_at(0.02)])
        second = tracker.step(0.1, [self.candidate_at(0.08)])
        self.assertEqual(first.state, TrackState.UNINITIALIZED)
        self.assertEqual(second.state, TrackState.TRACKING)
        return second

    def test_state_codes_and_confirmation_prevent_one_frame_false_track(self):
        """Catches a single foreground flash immediately becoming TRACKING."""
        self.assertEqual(
            [state.value for state in TrackState],
            [0, 1, 2, 3],
        )
        tracker = RobotTracker(np.array([0.0, 0.0]), self.config())

        first = tracker.step(0.0, [self.candidate_at(0.02)])
        second = tracker.step(0.1, [self.candidate_at(0.08)])

        self.assertEqual(first.state, TrackState.UNINITIALIZED)
        self.assertIsNone(first.position_xyz)
        self.assertEqual(first.current_points_xyz.shape, (0, 3))
        self.assertEqual(second.state, TrackState.TRACKING)
        self.assertEqual(second.hit_count, 2)
        self.assertGreater(len(second.current_points_xyz), 0)

    def test_prediction_gate_rejects_large_distant_distractor(self):
        """Catches selecting the largest cluster instead of the predicted robot."""
        tracker = RobotTracker(np.array([0.0, 0.0]), self.config())
        self.establish_track(tracker)

        result = tracker.step(
            0.2,
            [self.candidate_at(3.0, count=300), self.candidate_at(0.15, count=25)],
        )

        self.assertEqual(result.state, TrackState.TRACKING)
        self.assertLess(result.position_xyz[0], 0.3)
        self.assertEqual(result.candidate_count, 2)
        self.assertLess(result.association_distance_m, 0.2)

    def test_geometry_breaks_equal_distance_tie(self):
        """Catches an equal-distance wall fragment winning over robot-like geometry."""
        tracker = RobotTracker(np.array([0.0, 0.0]), self.config())
        self.establish_track(tracker)

        result = tracker.step(
            0.2,
            [
                self.candidate_at(-0.02, extent=(1.1, 1.1, 0.25)),
                self.candidate_at(0.18, extent=(0.4, 0.6, 1.2)),
            ],
        )

        self.assertGreater(result.position_xyz[0], 0.05)

    def test_alpha_beta_filter_converges_on_constant_velocity(self):
        """Catches a tracker that never estimates velocity or lags unboundedly."""
        tracker = RobotTracker(
            np.array([0.0, 0.0]),
            self.config(confirm_hits=1, alpha=0.7, beta=0.25),
        )
        result = None
        for index in range(11):
            result = tracker.step(index * 0.1, [self.candidate_at(index * 0.1)])

        self.assertEqual(result.state, TrackState.TRACKING)
        self.assertAlmostEqual(result.position_xyz[0], 1.0, delta=0.04)
        self.assertAlmostEqual(result.velocity_xy[0], 1.0, delta=0.25)

    def test_coasting_reacquires_then_lost_requires_initial_hint(self):
        """Catches stale points during coasting and unconstrained LOST reattachment."""
        tracker = RobotTracker(np.array([0.0, 0.0]), self.config())
        self.establish_track(tracker)

        coast = tracker.step(0.2, [])
        self.assertEqual(coast.state, TrackState.COASTING)
        self.assertEqual(coast.missed_frames, 1)
        self.assertEqual(coast.current_points_xyz.shape, (0, 3))

        recovered = tracker.step(0.3, [self.candidate_at(0.16)])
        self.assertEqual(recovered.state, TrackState.TRACKING)
        self.assertEqual(recovered.missed_frames, 0)

        tracker.step(0.4, [])
        tracker.step(0.5, [])
        lost = tracker.step(0.6, [])
        self.assertEqual(lost.state, TrackState.LOST)
        self.assertIsNone(lost.position_xyz)

        still_lost = tracker.step(0.7, [self.candidate_at(4.0)])
        pending = tracker.step(0.8, [self.candidate_at(0.1)])
        reinitialized = tracker.step(0.9, [self.candidate_at(0.12)])
        self.assertEqual(still_lost.state, TrackState.LOST)
        self.assertEqual(pending.state, TrackState.LOST)
        self.assertEqual(reinitialized.state, TrackState.TRACKING)

    def test_time_and_candidate_inputs_are_validated_and_results_own_arrays(self):
        """Catches zero dt, NaN time, wrong candidate types, or aliased outputs."""
        tracker = RobotTracker(np.array([0.0, 0.0]), self.config(confirm_hits=1))
        candidate = self.candidate_at(0.05)
        result = tracker.step(1.0, [candidate])
        saved = result.current_points_xyz.copy()
        candidate.points_xyz[:] = 99.0
        self.assertTrue(np.array_equal(result.current_points_xyz, saved))

        with self.assertRaises(ValueError):
            tracker.step(1.0, [self.candidate_at(0.1)])
        with self.assertRaises(ValueError):
            tracker.step(np.nan, [])
        with self.assertRaises(ValueError):
            RobotTracker(np.array([0.0, np.nan]), self.config())
        with self.assertRaises(ValueError):
            RobotTracker(np.array([0.0, 0.0]), self.config()).step(0.0, [object()])


if __name__ == "__main__":
    unittest.main()
