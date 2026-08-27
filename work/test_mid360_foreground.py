import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np


MODULE_PATH = Path(__file__).with_name("mid360_foreground.py")
SPEC = importlib.util.spec_from_file_location("mid360_foreground", MODULE_PATH)
FOREGROUND = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(FOREGROUND)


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


def model(keys=((0, 0, 0),), voxel_size=1.0):
    return {"voxel_keys": np.asarray(keys, dtype=np.int32).reshape(-1, 3), "voxel_size": voxel_size}


class ForegroundDifferenceTests(unittest.TestCase):
    def test_margin_zero_suppresses_exact_background_voxel_and_keeps_distant_voxel(self):
        mask = FOREGROUND.foreground_mask(
            points([(0.2, 0, 0, 1, 1, 1, 1), (2.2, 0, 0, 2, 2, 2, 2)]),
            model(), margin_voxels=0,
        )
        np.testing.assert_array_equal(mask, np.array([False, True]))

    def test_margin_uses_chebyshev_neighborhood_without_overreaching(self):
        mask0 = FOREGROUND.foreground_mask(
            points([(1.2, 0, 0, 1, 1, 1, 1)]), model(), margin_voxels=0
        )
        mask1 = FOREGROUND.foreground_mask(
            points([(1.2, 0, 0, 1, 1, 1, 1), (1.2, 1.2, 1.2, 1, 1, 1, 2), (2.2, 0, 0, 1, 1, 1, 3)]),
            model(), margin_voxels=1,
        )
        np.testing.assert_array_equal(mask0, np.array([True]))
        np.testing.assert_array_equal(mask1, np.array([False, False, True]))

    def test_nonfinite_and_near_zero_points_are_never_foreground(self):
        mask = FOREGROUND.foreground_mask(
            points([(np.nan, 1, 1, 1, 1, 1, 1), (np.inf, 1, 1, 1, 1, 1, 2), (0.01, 0, 0, 1, 1, 1, 3), (2, 0, 0, 1, 1, 1, 4)]),
            model(), min_range=0.05,
        )
        np.testing.assert_array_equal(mask, np.array([False, False, False, True]))

    def test_extract_foreground_preserves_full_structured_dtype_and_values(self):
        input_points = points([(0.2, 0, 0, 12.5, 7, 4, 99.25), (2.2, 0, 0, 44.5, 9, 6, 101.5)])
        foreground = FOREGROUND.extract_foreground(input_points, model(), margin_voxels=0)
        self.assertEqual(foreground.dtype, POINT_DTYPE)
        np.testing.assert_array_equal(foreground, input_points[1:])
        self.assertIsNot(foreground, input_points[1:])

    def test_summary_uses_median_min_max_and_extent_and_empty_uses_null_vectors(self):
        summary = FOREGROUND.summarize_foreground(points([(1, 2, 3, 1, 1, 1, 1), (3, 4, 9, 1, 1, 1, 2), (10, -2, 6, 1, 1, 1, 3)]))
        self.assertEqual(summary, {"point_count": 3, "center_median_xyz": [3.0, 2.0, 6.0], "min_xyz": [1.0, -2.0, 3.0], "max_xyz": [10.0, 4.0, 9.0], "extent_xyz": [9.0, 6.0, 6.0]})
        self.assertEqual(FOREGROUND.summarize_foreground(points([])), {"point_count": 0, "center_median_xyz": None, "min_xyz": None, "max_xyz": None, "extent_xyz": None})

    def test_invalid_input_model_and_settings_raise_value_error(self):
        valid = points([(1, 0, 0, 1, 1, 1, 1)])
        invalid_points = np.array([(1.0, 2.0)], dtype=[("x", "<f4"), ("y", "<f4")])
        invalid_models = [
            {"voxel_keys": np.array([[0, 0, 0]], dtype=np.float32), "voxel_size": 1.0},
            {"voxel_keys": np.array([0, 0, 0], dtype=np.int32), "voxel_size": 1.0},
            {"voxel_keys": np.empty((0, 3), dtype=np.int32), "voxel_size": 0.0},
            {"voxel_keys": np.empty((0, 3), dtype=np.int32), "voxel_size": np.nan},
        ]
        with self.assertRaises(ValueError):
            FOREGROUND.foreground_mask(invalid_points, model())
        for invalid_model in invalid_models:
            with self.subTest(invalid_model=invalid_model):
                with self.assertRaises(ValueError):
                    FOREGROUND.foreground_mask(valid, invalid_model)
        for margin in (-1, 1.5, True):
            with self.subTest(margin=margin):
                with self.assertRaises(ValueError):
                    FOREGROUND.foreground_mask(valid, model(), margin_voxels=margin)
        for min_range in (-0.1, np.nan, np.inf):
            with self.subTest(min_range=min_range):
                with self.assertRaises(ValueError):
                    FOREGROUND.foreground_mask(valid, model(), min_range=min_range)
        with self.assertRaises(ValueError):
            FOREGROUND.summarize_foreground(invalid_points)

    def test_saved_npz_uses_no_pickle_and_preserves_points_and_metadata(self):
        foreground_points = points([(2.2, 0, 0, 44.5, 9, 6, 101.5)])
        summary = FOREGROUND.summarize_foreground(foreground_points)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "foreground.npz"
            FOREGROUND.save_foreground_npz(path, foreground_points, {"frame_id": "livox"}, summary, "background.npz", 1)
            with np.load(path, allow_pickle=False) as loaded:
                np.testing.assert_array_equal(loaded["points"], foreground_points)
                metadata = json.loads(str(loaded["metadata_json"]))
        self.assertEqual(metadata["source_metadata"], {"frame_id": "livox"})
        self.assertEqual(metadata["summary"], summary)
        self.assertEqual(metadata["background_path"], "background.npz")
        self.assertEqual(metadata["margin_voxels"], 1)

    def test_cli_writes_foreground_npz_and_json_summary_from_local_synthetic_files(self):
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            current_path = directory / "current.npz"
            background_path = directory / "background.npz"
            output_path = directory / "foreground.npz"
            summary_path = directory / "summary.json"
            input_points = points([(0.2, 0, 0, 1, 1, 1, 1), (2.2, 0, 0, 2, 2, 2, 2)])
            np.savez_compressed(current_path, points=input_points, metadata_json=np.array('{"frame_id":"livox"}'))
            np.savez_compressed(background_path, voxel_keys=np.array([[0, 0, 0]], dtype=np.int32), presence_counts=np.array([1], dtype=np.int32), frame_count=np.array(1), threshold_count=np.array(1), voxel_size=np.array(1.0), min_presence_ratio=np.array(1.0), min_range=np.array(0.05))

            FOREGROUND.main([str(current_path), str(background_path), str(output_path), str(summary_path), "0"])

            with np.load(output_path, allow_pickle=False) as loaded:
                np.testing.assert_array_equal(loaded["points"], input_points[1:])
            report = json.loads(summary_path.read_text(encoding="utf-8"))
        self.assertEqual(report["input_point_count"], 2)
        self.assertEqual(report["foreground_ratio"], 0.5)
        self.assertEqual(report["margin_voxels"], 0)

    def test_voxel_key_boundaries_are_safe_and_outside_current_keys_are_rejected(self):
        boundary_dtype = np.dtype([("x", "<f8"), ("y", "<f8"), ("z", "<f8")])
        boundary_points = np.array(
            [(float(np.iinfo(np.int32).min), 0.0, 0.0), (float(np.iinfo(np.int32).max), 0.0, 0.0)],
            dtype=boundary_dtype,
        )
        boundary_model = {
            "voxel_keys": np.array([[np.iinfo(np.int32).min, 0, 0], [np.iinfo(np.int32).max, 0, 0]], dtype=np.int32),
            "voxel_size": 1.0,
        }
        np.testing.assert_array_equal(FOREGROUND.foreground_mask(boundary_points, boundary_model, margin_voxels=1), np.array([False, False]))
        for coordinate in (np.iinfo(np.int32).min - 1, np.iinfo(np.int32).max + 1):
            with self.subTest(coordinate=coordinate):
                outside = np.array([(float(coordinate), 0.0, 0.0)], dtype=boundary_dtype)
                with self.assertRaises(ValueError):
                    FOREGROUND.foreground_mask(outside, {"voxel_keys": np.empty((0, 3), dtype=np.int32), "voxel_size": 1.0})

    def test_unsafe_unsigned_background_key_is_rejected_without_wraparound(self):
        unsafe_model = {"voxel_keys": np.array([[np.iinfo(np.uint64).max, 0, 0]], dtype=np.uint64), "voxel_size": 1.0}
        with self.assertRaises(ValueError):
            FOREGROUND.foreground_mask(points([(1, 0, 0, 1, 1, 1, 1)]), unsafe_model)

    def test_summary_ignores_nonfinite_rows_in_count_and_geometry(self):
        mixed = points([(4, 5, 6, 1, 1, 1, 1), (np.nan, 1, 1, 1, 1, 1, 2), (np.inf, 1, 1, 1, 1, 1, 3)])
        self.assertEqual(FOREGROUND.summarize_foreground(mixed), {"point_count": 1, "center_median_xyz": [4.0, 5.0, 6.0], "min_xyz": [4.0, 5.0, 6.0], "max_xyz": [4.0, 5.0, 6.0], "extent_xyz": [0.0, 0.0, 0.0]})
        invalid = points([(np.nan, 1, 1, 1, 1, 1, 1), (np.inf, 1, 1, 1, 1, 1, 2)])
        self.assertEqual(FOREGROUND.summarize_foreground(invalid), {"point_count": 0, "center_median_xyz": None, "min_xyz": None, "max_xyz": None, "extent_xyz": None})

    def test_save_foreground_rejects_structured_object_fields(self):
        object_points = np.array([(1.0, 2.0, 3.0, "unsafe")], dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("payload", object)])
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                FOREGROUND.save_foreground_npz(Path(directory) / "unsafe.npz", object_points, {}, {}, "background.npz", 1)


if __name__ == "__main__":
    unittest.main()
