"""Behavior tests for deterministic Mid-360 ground calibration."""

import unittest

import numpy as np

try:
    from mid360_ground_calibration import calibrate_ground, transform_points
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_ground_calibration import calibrate_ground, transform_points
    except (ImportError, ModuleNotFoundError):
        calibrate_ground = None
        transform_points = None


def plane_basis(normal):
    normal = np.asarray(normal, dtype=np.float64)
    normal /= np.linalg.norm(normal)
    seed = np.array([1.0, 0.0, 0.0])
    first = seed - np.dot(seed, normal) * normal
    first /= np.linalg.norm(first)
    second = np.cross(normal, first)
    return normal, first, second


def synthetic_floor(*, seed=4):
    rng = np.random.default_rng(seed)
    normal, first, second = plane_basis((0.12, -0.08, -0.99))
    height = 1.55
    center = -height * normal
    uv = rng.uniform((-4.0, -3.0), (4.0, 3.0), size=(3500, 2))
    floor = center + uv[:, :1] * first + uv[:, 1:] * second
    floor += rng.normal(0.0, 0.004, size=(len(floor), 1)) * normal
    wall_u = rng.uniform(-3.0, 3.0, size=900)
    wall_z = rng.uniform(0.0, 2.5, size=900)
    wall = center + wall_u[:, None] * first + wall_z[:, None] * normal + 2.5 * second
    clutter = rng.uniform(-4.0, 4.0, size=(500, 3))
    background = np.vstack((floor[::3], wall[::3], clutter[:150]))
    raw = np.vstack((floor, wall, clutter))
    return normal, height, background, raw


class GroundCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(calibrate_ground, "mid360_ground_calibration is missing")

    def test_recovers_tilted_floor_height_and_right_handed_transform(self):
        """Catches fitting native Z=constant instead of the actual tilted floor."""
        expected_normal, expected_height, background, raw = synthetic_floor()

        result = calibrate_ground(background, raw, iterations=1200, seed=20260830)

        self.assertGreater(np.dot(result.normal_up, expected_normal), 0.995)
        self.assertAlmostEqual(result.radar_height_m, expected_height, delta=0.03)
        self.assertAlmostEqual(np.linalg.det(result.rotation_ground_from_lidar), 1.0, places=6)
        self.assertLess(result.metrics["median_abs_error_m"], 0.01)
        self.assertLess(result.metrics["p95_abs_error_m"], 0.03)

    def test_wall_and_clutter_do_not_replace_the_one_sided_floor(self):
        """Catches the largest visible wall being selected as ground."""
        expected_normal, _height, background, raw = synthetic_floor(seed=9)

        result = calibrate_ground(background, raw, iterations=1200, seed=20260830)

        self.assertGreater(np.dot(result.normal_up, expected_normal), 0.99)
        ground = transform_points(raw[:500], result)
        self.assertLess(float(np.percentile(np.abs(ground[:, 2]), 95)), 0.03)

    def test_is_deterministic_and_transform_dictionary_keeps_runtime_keys(self):
        """Catches random deployments or a transform unreadable by the live pipeline."""
        _normal, _height, background, raw = synthetic_floor(seed=12)
        first = calibrate_ground(background, raw, iterations=800, seed=123)
        second = calibrate_ground(background, raw, iterations=800, seed=123)

        np.testing.assert_allclose(first.normal_up, second.normal_up)
        np.testing.assert_allclose(first.rotation_ground_from_lidar, second.rotation_ground_from_lidar)
        payload = first.to_transform_dict()
        self.assertIn("ground_origin_in_lidar", payload)
        self.assertIn("rotation_world_from_lidar_rows", payload)

    def test_rejects_insufficient_or_nonfinite_points(self):
        """Catches producing a plausible-looking transform from invalid input."""
        for background, raw in (
            (np.zeros((2, 3)), np.zeros((20, 3))),
            (np.full((20, 3), np.nan), np.zeros((20, 3))),
        ):
            with self.subTest(), self.assertRaises(ValueError):
                calibrate_ground(background, raw, iterations=20)


if __name__ == "__main__":
    unittest.main()
