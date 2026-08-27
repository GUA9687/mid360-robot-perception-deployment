import importlib.util
from pathlib import Path
import unittest

import numpy as np


MODULE_PATH = Path(__file__).with_name("mid360_matplotlib_viewer.py")


class ViewerDataTests(unittest.TestCase):
    def load_module(self):
        self.assertTrue(MODULE_PATH.exists(), "viewer module is missing")
        spec = importlib.util.spec_from_file_location("mid360_viewer", MODULE_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def make_points(self):
        dtype = np.dtype(
            [
                ("x", "<f4"),
                ("y", "<f4"),
                ("z", "<f4"),
                ("intensity", "<f4"),
                ("tag", "u1"),
                ("line", "u1"),
                ("timestamp", "<f8"),
            ]
        )
        return np.array(
            [
                (3.0, 4.0, 0.0, 10.0, 0, 0, 100.0),
                (0.0, 0.0, 2.0, 20.0, 0, 0, 101.5),
            ],
            dtype=dtype,
        )

    def test_range_mode_uses_xyz_euclidean_distance(self):
        """Catches coloring by planar distance or a single coordinate."""
        module = self.load_module()
        xyz, colors, label = module.prepare_plot_arrays(self.make_points(), "range")

        np.testing.assert_allclose(xyz, [[3.0, 4.0, 0.0], [0.0, 0.0, 2.0]])
        np.testing.assert_allclose(colors, [5.0, 2.0])
        self.assertEqual(label, "distance (m)")

    def test_timestamp_mode_starts_at_zero(self):
        """Catches unreadable absolute nanosecond/epoch coloring."""
        module = self.load_module()
        _, colors, label = module.prepare_plot_arrays(self.make_points(), "timestamp")

        np.testing.assert_allclose(colors, [0.0, 1.5])
        self.assertEqual(label, "point age from first point")

    def test_resolves_frame_id_from_flat_metadata(self):
        module = self.load_module()

        self.assertEqual(
            module.resolve_frame_id({"frame_id": "livox_frame"}),
            "livox_frame",
        )

    def test_resolves_frame_id_from_derived_source_metadata(self):
        module = self.load_module()

        self.assertEqual(
            module.resolve_frame_id(
                {"source_metadata": {"frame_id": "livox_frame"}}
            ),
            "livox_frame",
        )

    def test_prefers_valid_flat_frame_id_over_valid_nested_frame_id(self):
        module = self.load_module()

        self.assertEqual(
            module.resolve_frame_id(
                {
                    "frame_id": "flat_frame",
                    "source_metadata": {"frame_id": "nested_frame"},
                }
            ),
            "flat_frame",
        )

    def test_uses_unknown_for_missing_frame_id(self):
        module = self.load_module()

        self.assertEqual(module.resolve_frame_id({}), "unknown")

    def test_uses_unknown_for_empty_frame_ids(self):
        module = self.load_module()

        self.assertEqual(
            module.resolve_frame_id(
                {"frame_id": "", "source_metadata": {"frame_id": "  "}}
            ),
            "unknown",
        )

    def test_uses_unknown_for_non_string_frame_ids(self):
        module = self.load_module()

        self.assertEqual(
            module.resolve_frame_id(
                {"frame_id": 123, "source_metadata": {"frame_id": None}}
            ),
            "unknown",
        )


if __name__ == "__main__":
    unittest.main()
