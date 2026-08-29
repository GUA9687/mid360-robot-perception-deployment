"""Behavior tests for interchangeable robot candidate providers."""

import unittest

import numpy as np

try:
    from mid360_candidate_providers import (
        CandidateProviderStatus,
        GridComponentCandidateProvider,
        Open3DDBSCANCandidateProvider,
    )
    from mid360_robot_tracking import RobotTrackingConfig, generate_robot_candidates
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_candidate_providers import (
            CandidateProviderStatus,
            GridComponentCandidateProvider,
            Open3DDBSCANCandidateProvider,
        )
        from work.mid360_robot_tracking import (
            RobotTrackingConfig,
            generate_robot_candidates,
        )
    except (ImportError, ModuleNotFoundError):
        CandidateProviderStatus = None
        GridComponentCandidateProvider = None
        Open3DDBSCANCandidateProvider = None
        RobotTrackingConfig = None
        generate_robot_candidates = None


class CandidateProviderTests(unittest.TestCase):
    """Each test catches a provider boundary regression visible to callers."""

    @staticmethod
    def config():
        return RobotTrackingConfig(
            grid_size_m=0.15,
            z_min_m=0.0,
            z_max_m=2.0,
            min_points=2,
            max_points=100,
            min_horizontal_extent_m=0.0,
            max_horizontal_extent_m=2.0,
            min_height_m=0.0,
            max_height_m=2.0,
        )

    @staticmethod
    def points():
        return np.array(
            [
                [0.00, 0.00, 0.20],
                [0.08, 0.02, 0.80],
                [0.16, 0.01, 1.20],
                [2.00, 0.00, 0.20],
                [2.08, 0.02, 0.80],
                [2.16, 0.01, 1.20],
            ],
            dtype=np.float64,
        )

    def test_grid_provider_preserves_existing_candidate_behavior(self):
        """Catches a provider adapter that changes baseline centers or point ownership."""
        self.assertIsNotNone(
            GridComponentCandidateProvider,
            "mid360_candidate_providers is not implemented",
        )
        points = self.points()
        expected = generate_robot_candidates(points, self.config())

        provider = GridComponentCandidateProvider(self.config())
        actual = provider.generate(points)

        self.assertEqual(provider.status, CandidateProviderStatus("READY", "grid"))
        self.assertIsInstance(actual, tuple)
        self.assertEqual(len(actual), len(expected))
        for observed, baseline in zip(actual, expected):
            self.assertEqual(observed.point_count, baseline.point_count)
            self.assertTrue(np.array_equal(observed.points_xyz, baseline.points_xyz))
            self.assertTrue(np.array_equal(observed.center_xyz, baseline.center_xyz))

    def test_open3d_unavailable_is_explicit_and_never_falls_back_silently(self):
        """Catches dependency failure silently changing the requested clustering method."""
        self.assertIsNotNone(
            Open3DDBSCANCandidateProvider,
            "mid360_candidate_providers is not implemented",
        )
        provider = Open3DDBSCANCandidateProvider(
            self.config(), module_loader=lambda: None
        )

        self.assertEqual(
            provider.status,
            CandidateProviderStatus("DEPENDENCY_UNAVAILABLE", "open3d-dbscan"),
        )
        with self.assertRaisesRegex(RuntimeError, "Open3D"):
            provider.generate(self.points())


if __name__ == "__main__":
    unittest.main()
