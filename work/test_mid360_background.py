import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np


MODULE_PATH = Path(__file__).with_name("mid360_background.py")
SPEC = importlib.util.spec_from_file_location("mid360_background", MODULE_PATH)
BACKGROUND = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(BACKGROUND)


POINT_DTYPE = np.dtype(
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


def points(rows):
    return np.array(rows, dtype=POINT_DTYPE)


class VoxelBackgroundTests(unittest.TestCase):
    def test_excludes_transient_voxel_but_keeps_voxels_present_in_two_of_three_frames(self):
        """Catches frame-presence thresholding that retains one-frame transient clutter."""
        build = getattr(BACKGROUND, "build_voxel_background", None)
        self.assertIsNotNone(build, "build_voxel_background is missing")
        frames = [
            points([(0.11, 0, 0, 1, 1, 1, 1), (0, 0.11, 0, 1, 1, 1, 2), (0, 0, 0.31, 1, 1, 1, 3)]),
            points([(0.11, 0, 0, 1, 1, 1, 4), (0, 0.11, 0, 1, 1, 1, 5)]),
            points([(0.11, 0, 0, 1, 1, 1, 6)]),
        ]

        model = build(frames, voxel_size=0.1, min_presence_ratio=2 / 3, min_range=0.05)

        np.testing.assert_array_equal(model["voxel_keys"], np.array([[0, 1, 0], [1, 0, 0]], dtype=np.int32))
        np.testing.assert_array_equal(model["presence_counts"], np.array([2, 3], dtype=np.int32))
        self.assertEqual(model["frame_count"], 3)
        self.assertEqual(model["threshold_count"], 2)

    def test_counts_repeated_points_in_one_frame_as_one_voxel_presence(self):
        """Catches point-count accumulation that overstates a voxel's frame presence."""
        build = getattr(BACKGROUND, "build_voxel_background", None)
        self.assertIsNotNone(build, "build_voxel_background is missing")
        frames = [
            points([(0.11, 0, 0, 1, 1, 1, 1), (0.19, 0, 0, 1, 1, 1, 2)]),
            points([(0.11, 0, 0, 1, 1, 1, 3)]),
        ]

        model = build(frames, voxel_size=0.1, min_presence_ratio=1.0)

        np.testing.assert_array_equal(model["voxel_keys"], np.array([[1, 0, 0]], dtype=np.int32))
        np.testing.assert_array_equal(model["presence_counts"], np.array([2], dtype=np.int32))

    def test_filters_nonfinite_and_near_zero_points_before_quantization(self):
        """Catches NaN, Inf, and near-origin returns entering the static background."""
        build = getattr(BACKGROUND, "build_voxel_background", None)
        self.assertIsNotNone(build, "build_voxel_background is missing")
        frames = [points([(np.nan, 1, 1, 1, 1, 1, 1), (np.inf, 1, 1, 1, 1, 1, 2), (0.01, 0, 0, 1, 1, 1, 3), (0.11, 0, 0, 1, 1, 1, 4)])]

        model = build(frames, voxel_size=0.1, min_range=0.05)

        np.testing.assert_array_equal(model["voxel_keys"], np.array([[1, 0, 0]], dtype=np.int32))
        np.testing.assert_array_equal(model["presence_counts"], np.array([1], dtype=np.int32))

    def test_rejects_invalid_settings_and_empty_frame_input(self):
        """Catches silently accepted invalid quantization settings or zero-frame models."""
        build = getattr(BACKGROUND, "build_voxel_background", None)
        self.assertIsNotNone(build, "build_voxel_background is missing")
        valid = [points([(0.11, 0, 0, 1, 1, 1, 1)])]
        for keyword, value in (("voxel_size", 0), ("min_presence_ratio", 0), ("min_presence_ratio", 1.1)):
            with self.subTest(keyword=keyword, value=value):
                with self.assertRaises(ValueError):
                    build(valid, **{keyword: value})
        with self.assertRaises(ValueError):
            build([])

    def test_rejects_nonfinite_settings_and_voxel_keys_outside_int32_range(self):
        """Catches NaN/Inf settings or integer-wraparound creating false background voxels."""
        build = getattr(BACKGROUND, "build_voxel_background", None)
        self.assertIsNotNone(build, "build_voxel_background is missing")
        valid = [points([(0.11, 0, 0, 1, 1, 1, 1)])]
        for keyword, value in (
            ("voxel_size", np.nan),
            ("voxel_size", np.inf),
            ("min_range", np.nan),
            ("min_range", np.inf),
        ):
            with self.subTest(keyword=keyword, value=value):
                with self.assertRaises(ValueError):
                    build(valid, **{keyword: value})
        with self.assertRaises(ValueError):
            build([points([(3_000_000_000.0, 0, 0, 1, 1, 1, 1)])], voxel_size=1.0)

    def test_background_npz_round_trip_preserves_keys_counts_and_settings(self):
        """Catches lossy background serialization or mismatched voxel metadata."""
        build = getattr(BACKGROUND, "build_voxel_background", None)
        save = getattr(BACKGROUND, "save_background_npz", None)
        load = getattr(BACKGROUND, "load_background_npz", None)
        self.assertIsNotNone(save, "save_background_npz is missing")
        self.assertIsNotNone(load, "load_background_npz is missing")
        model = build([points([(0.11, 0, 0, 1, 1, 1, 1)])], voxel_size=0.1, min_presence_ratio=1.0, min_range=0.05)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "background.npz"
            save(path, model)
            restored = load(path)

        for key in ("voxel_keys", "presence_counts"):
            np.testing.assert_array_equal(restored[key], model[key])
        for key in ("frame_count", "threshold_count", "voxel_size", "min_presence_ratio", "min_range"):
            self.assertEqual(restored[key], model[key])


if __name__ == "__main__":
    unittest.main()
