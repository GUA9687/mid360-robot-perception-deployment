"""Behavior tests for multi-view robot sample features and template building."""

import math
import unittest

import numpy as np

try:
    from work.mid360_robot_samples import (
        RobotSampleWindow,
        build_robot_identity_model,
        candidate_feature_vector,
        distance_bin,
        relative_view_angle,
        select_candidate_features,
        view_bin,
    )
except (ImportError, ModuleNotFoundError):
    RobotSampleWindow = None
    build_robot_identity_model = None
    candidate_feature_vector = None
    distance_bin = None
    relative_view_angle = None
    select_candidate_features = None
    view_bin = None


class RobotSampleGeometryTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(build_robot_identity_model, "mid360_robot_samples is missing")

    def test_relative_view_wraps_and_uses_lidar_bearing_not_absolute_yaw(self):
        """Catches absolute yaw being used as the template view index."""
        lidar = (0.0, 0.0)
        east_robot = (2.0, 0.0)
        north_robot = (0.0, 2.0)

        east_view = relative_view_angle(east_robot, math.radians(90), lidar)
        north_view = relative_view_angle(north_robot, math.radians(90), lidar)

        self.assertAlmostEqual(math.degrees(east_view), 90.0)
        self.assertAlmostEqual(math.degrees(north_view), 0.0)
        self.assertEqual(view_bin(math.radians(359)), 0)
        self.assertEqual(view_bin(math.radians(181)), 4)
        self.assertEqual(distance_bin(1.99), "NEAR")
        self.assertEqual(distance_bin(2.0), "MID")
        self.assertEqual(distance_bin(3.0), "FAR")

    def test_candidate_features_are_robust_and_candidate_selection_uses_expected_map_point(self):
        """Catches the largest unrelated candidate replacing the robot near its known point."""
        rng = np.random.default_rng(63)
        robot = rng.normal((1.0, 0.0, .7), (.12, .08, .25), size=(120, 3))
        clutter = rng.normal((4.0, 0.0, .7), (.20, .20, .30), size=(300, 3))
        features = candidate_feature_vector(robot)
        frames = [np.vstack((robot, clutter)) for _ in range(60)]
        selected = select_candidate_features(
            frames,
            (1.0, 0.0),
            {
                "rotation_training_from_ground_rows": np.eye(2).tolist(),
                "translation_training_from_ground_m": [0.0, 0.0],
            },
        )

        self.assertEqual(len(selected), 60)
        self.assertEqual(features["point_count"], 120.0)
        self.assertLess(features["extent_x_m"], .6)
        self.assertGreater(features["extent_z_m"], .6)
        self.assertTrue(all(item["center_x_m"] < 2.0 for item in selected))


class RobotIdentityModelTests(unittest.TestCase):
    @staticmethod
    def features(view_index, frame_index):
        return {
            "extent_x_m": .40 + view_index * .01,
            "extent_y_m": .55 - view_index * .005,
            "extent_z_m": 1.20,
            "center_z_m": .70,
            "point_count": 100.0 + frame_index % 3,
            "log_point_count": math.log(101.0 + frame_index % 3),
            "xy_eigen_major": .04,
            "xy_eigen_minor": .02,
            "xy_axis_ratio": 2.0,
            "voxel_count_10cm": 45.0,
            "point_density": 900.0,
            "center_x_m": 0.0,
            "center_y_m": 0.0,
        }

    def test_complete_four_by_eight_matrix_builds_training_and_holdout_contract(self):
        """Catches an incomplete or self-evaluated matrix being marked production ready."""
        windows = []
        points = (("p0", (1.0, 0.0)), ("p1", (2.5, 0.0)), ("p2", (3.5, 0.0)), ("p3", (0.0, 3.5)))
        for point_id, xy in points:
            bearing = math.atan2(xy[1], xy[0])
            for view_index in range(8):
                yaw = bearing + math.radians(view_index * 45)
                windows.append(
                    RobotSampleWindow(
                        f"{point_id}_v{view_index}", point_id, xy, (0.0, 0.0), yaw,
                        tuple(self.features(view_index, frame) for frame in range(60)),
                    )
                )

        result = build_robot_identity_model(windows)

        self.assertTrue(result["report"]["production_ready"])
        self.assertEqual(result["report"]["window_count"], 32)
        self.assertEqual(result["report"]["training_window_count"], 24)
        self.assertEqual(result["report"]["holdout_window_count"], 8)
        self.assertEqual(result["report"]["missing_windows"], [])
        self.assertEqual(result["model"]["holdout_view_bins"], [2, 6])
        self.assertIn("NEAR", result["model"]["templates"])
        self.assertIn("MID", result["model"]["templates"])
        self.assertIn("FAR", result["model"]["templates"])

    def test_missing_view_or_sparse_window_never_becomes_production_ready(self):
        """Catches template generation hiding missing directions or low candidate recall."""
        windows = []
        for view_index in range(7):
            count = 56 if view_index == 1 else 60
            windows.append(
                RobotSampleWindow(
                    f"p0_v{view_index}", "p0", (1.0, 0.0), (0.0, 0.0),
                    math.radians(view_index * 45),
                    tuple(self.features(view_index, frame) for frame in range(count)),
                )
            )

        result = build_robot_identity_model(windows)

        self.assertFalse(result["report"]["production_ready"])
        self.assertIn("p0:view7", result["report"]["missing_windows"])
        self.assertIn("p0_v1", result["report"]["sparse_windows"])


if __name__ == "__main__":
    unittest.main()
