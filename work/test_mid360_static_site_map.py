"""Behavior tests for deterministic fixed-background site-map projection."""

import unittest

import numpy as np

try:
    from mid360_static_site_map import (
        StaticSiteMapConfig,
        build_static_site_map,
        classify_and_quantize,
    )
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_static_site_map import (
            StaticSiteMapConfig,
            build_static_site_map,
            classify_and_quantize,
        )
    except (ImportError, ModuleNotFoundError):
        StaticSiteMapConfig = None
        build_static_site_map = None
        classify_and_quantize = None


class StaticSiteMapTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(StaticSiteMapConfig, "mid360_static_site_map is not implemented")
        self.config = StaticSiteMapConfig()

    def test_height_filters_and_classes_use_exact_boundaries(self):
        """Catches floor/ceiling leakage or off-by-one height classification."""
        points = np.array(
            [
                [-1.0, 0.0, 0.149],
                [0.0, 0.0, 0.150],
                [1.0, 0.0, 0.500],
                [2.0, 0.0, 1.200],
                [3.0, 0.0, 2.199],
                [4.0, 0.0, 2.200],
            ],
            dtype=np.float64,
        )

        cells = classify_and_quantize(points, np.eye(2), np.zeros(2), self.config)

        self.assertEqual([cell["class"] for cell in cells], ["LOW", "MEDIUM", "HIGH", "HIGH"])
        self.assertEqual([cell["xy"][0] for cell in cells], [0.05, 1.05, 2.05, 3.05])

    def test_same_xy_cell_retains_highest_class(self):
        """Catches low structure hiding a wall/column in the same top-view cell."""
        points = np.array(
            [[0.01, 0.01, 0.20], [0.04, 0.03, 0.80], [0.02, 0.04, 1.50]],
            dtype=np.float64,
        )

        cells = classify_and_quantize(points, np.eye(2), np.zeros(2), self.config)

        self.assertEqual(cells, [{"xy": [0.05, 0.05], "class": "HIGH"}])

    def test_rotation_translation_quantization_and_sorting_are_deterministic(self):
        """Catches row/column transform errors or unordered set output flicker."""
        points = np.array([[0.0, 1.0, 0.3], [1.0, 0.0, 0.3]], dtype=np.float64)
        rotation = np.array([[0.0, -1.0], [1.0, 0.0]], dtype=np.float64)
        translation = np.array([2.0, -1.0], dtype=np.float64)

        first = classify_and_quantize(points, rotation, translation, self.config)
        second = classify_and_quantize(points[::-1], rotation, translation, self.config)

        self.assertEqual(first, second)
        self.assertEqual(first, [
            {"xy": [1.05, -0.95], "class": "LOW"},
            {"xy": [2.05, 0.05], "class": "LOW"},
        ])

    def test_radar_position_bounds_and_version_depend_on_sources(self):
        """Catches a hard-coded radar marker or stale map after artifact changes."""
        points = np.array([[0.0, 0.0, 0.3], [1.0, 2.0, 1.4]], dtype=np.float64)
        translation = np.array([1.5, -1.0], dtype=np.float64)

        first = build_static_site_map(
            points,
            np.eye(2),
            translation,
            source_bytes=[b"background-a", b"ground-a", b"map-a"],
            config=self.config,
        )
        same = build_static_site_map(
            points[::-1],
            np.eye(2),
            translation,
            source_bytes=[b"background-a", b"ground-a", b"map-a"],
            config=self.config,
        )
        changed = build_static_site_map(
            points,
            np.eye(2),
            translation,
            source_bytes=[b"background-b", b"ground-a", b"map-a"],
            config=self.config,
        )

        self.assertEqual(first, same)
        self.assertNotEqual(first["version"], changed["version"])
        self.assertEqual(first["sensor"], {"display_name": "雷达", "training_xy": [1.5, -1.0]})
        self.assertEqual(first["bounds"], {"min_xy": [1.55, -0.95], "max_xy": [2.55, 1.05]})
        self.assertEqual(len(first["version"]), 64)

    def test_invalid_configuration_transform_and_empty_result_are_rejected(self):
        """Catches silently publishing an empty or physically invalid scene layer."""
        with self.assertRaises(ValueError):
            StaticSiteMapConfig(resolution_m=0.0)
        with self.assertRaises(ValueError):
            StaticSiteMapConfig(z_min_m=2.0, z_max_m=1.0)
        with self.assertRaisesRegex(ValueError, "rotation"):
            classify_and_quantize(np.array([[0, 0, 0.3]]), np.ones((2, 2)), np.zeros(2), self.config)
        with self.assertRaisesRegex(ValueError, "no occupied cells"):
            build_static_site_map(
                np.array([[0, 0, 0.0]]),
                np.eye(2),
                np.zeros(2),
                source_bytes=[b"a"],
                config=self.config,
            )


if __name__ == "__main__":
    unittest.main()
