import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np


WORK_DIRECTORY = Path(__file__).resolve().parent
PIPELINE_PATH = WORK_DIRECTORY / "mid360_rerun_pipeline.py"


class Mid360RerunPipelineTests(unittest.TestCase):
    def load_module(self):
        self.assertTrue(PIPELINE_PATH.exists(), "pipeline module is missing")
        spec = importlib.util.spec_from_file_location("mid360_rerun_pipeline", PIPELINE_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    @staticmethod
    def structured_points(rows):
        dtype = np.dtype([
            ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
            ("intensity", "<f4"), ("tag", "u1"), ("line", "u1"),
            ("timestamp", "<f8"),
        ])
        return np.array(rows, dtype=dtype)

    def test_transform_maps_calibrated_ground_and_sensor_origins(self):
        """Catches row/column rotation or translation-convention mistakes."""
        module = self.load_module()
        transform = {
            "R": np.eye(3),
            "origin": np.array([2.0, -1.0, 0.5]),
            "source_frame": "lidar",
            "target_frame": "world",
        }

        np.testing.assert_allclose(module.transform_xyz([[2.0, -1.0, 0.5]], transform), [[0, 0, 0]])
        np.testing.assert_allclose(module.transform_xyz([[2.0, -1.0, 2.5]], transform), [[0, 0, 2]])
        np.testing.assert_allclose(module.transform_xyz([[8.0, 3.0, 0.5]], transform)[:, 2], [0])

    def test_structured_transform_preserves_non_xyz_fields_and_filters_invalid_rows(self):
        """Catches dtype loss, accidental non-XYZ mutation, and invalid-point leakage."""
        module = self.load_module()
        points = self.structured_points([
            (1.0, 2.0, 3.0, 7.0, 4, 5, 100.0),
            (np.nan, 0.0, 0.0, 8.0, 6, 7, 101.0),
            (0.01, 0.0, 0.0, 9.0, 8, 9, 102.0),
        ])
        transform = {"R": np.eye(3), "origin": np.array([1.0, 0.0, 0.0])}

        actual = module.transform_structured_points(points, transform, min_range=0.05)

        self.assertEqual(actual.dtype, points.dtype)
        self.assertEqual(actual.dtype.names, points.dtype.names)
        self.assertEqual(len(actual), 1)
        np.testing.assert_allclose(
            [actual["x"][0], actual["y"][0], actual["z"][0]], [0.0, 2.0, 3.0]
        )
        self.assertEqual(actual["intensity"][0], points["intensity"][0])
        self.assertEqual(actual["tag"][0], points["tag"][0])
        self.assertEqual(actual["line"][0], points["line"][0])
        self.assertEqual(actual["timestamp"][0], points["timestamp"][0])

    def test_transform_validation_rejects_malformed_non_orthogonal_reflected_and_nonfinite_inputs(self):
        """Catches accepting an unsafe or physically invalid calibration transform."""
        module = self.load_module()
        base = {"ground_origin_in_lidar": [0, 0, 0], "rotation_world_from_lidar_rows": np.eye(3).tolist()}
        cases = [
            {},
            {**base, "rotation_world_from_lidar_rows": [[1, 0], [0, 1]]},
            {**base, "rotation_world_from_lidar_rows": [[2, 0, 0], [0, 1, 0], [0, 0, 1]]},
            {**base, "rotation_world_from_lidar_rows": [[-1, 0, 0], [0, 1, 0], [0, 0, 1]]},
            {**base, "ground_origin_in_lidar": [0, 0, float("nan")]},
        ]
        with tempfile.TemporaryDirectory() as directory:
            for index, contents in enumerate(cases):
                path = Path(directory) / f"bad-{index}.json"
                path.write_text(json.dumps(contents), encoding="utf-8")
                with self.subTest(index=index):
                    with self.assertRaises(ValueError):
                        module.load_ground_transform(path)

    def test_sliding_window_uses_timestamp_boundary_and_copies_input(self):
        """Catches hard-coded frame-count retention or caller mutation corrupting the dense cloud."""
        module = self.load_module()
        window = module.SlidingPointWindow(0.5)
        first = np.array([[1.0, 0.0, 0.0]])
        window.add(0.0, first)
        first[0, 0] = 99.0
        window.add(0.5, np.array([[2.0, 0.0, 0.0]]))
        at_boundary = window.add(0.6, np.array([[3.0, 0.0, 0.0]]))
        after_boundary = window.add(1.01, np.array([[4.0, 0.0, 0.0]]))

        np.testing.assert_allclose(at_boundary[:, 0], [2.0, 3.0])
        np.testing.assert_allclose(after_boundary[:, 0], [3.0, 4.0])

    def test_sliding_window_rejects_invalid_duration_time_and_xyz_and_has_empty_shape(self):
        """Catches silent malformed dense-window inputs and wrong empty-cloud shape."""
        module = self.load_module()
        for value in (0, -1, float("nan"), float("inf")):
            with self.subTest(duration=value):
                with self.assertRaises(ValueError):
                    module.SlidingPointWindow(value)
        window = module.SlidingPointWindow(1.0)
        self.assertEqual(window.current().shape, (0, 3))
        window.add(1.0, np.zeros((1, 3)))
        for time_value, xyz in ((float("nan"), np.zeros((1, 3))), (0.9, np.zeros((1, 3))), (2.0, np.zeros((1, 2))), (2.0, np.array([[np.nan, 0, 0]]))):
            with self.subTest(time=time_value, shape=np.asarray(xyz).shape):
                with self.assertRaises(ValueError):
                    window.add(time_value, xyz)

    def test_background_centers_transform_from_voxel_coordinates(self):
        """Catches using voxel keys as corners or skipping the ground transform."""
        module = self.load_module()
        model = {"voxel_keys": np.array([[0, 1, -1], [2, 0, 0]], dtype=np.int32), "voxel_size": 2.0}
        transform = {"R": np.eye(3), "origin": np.array([1.0, 1.0, 1.0])}

        actual = module.background_centers_world(model, transform)

        np.testing.assert_allclose(actual, [[0.0, 2.0, -2.0], [4.0, 0.0, 0.0]])

    def test_prepare_frame_layers_uses_lidar_background_mask_before_transform(self):
        """Catches foreground masking in world coordinates or inconsistent layer semantics."""
        module = self.load_module()
        points = self.structured_points([
            (0.2, 0.2, 0.2, 1, 0, 0, 12345),
            (2.2, 0.2, 0.2, 2, 0, 0, 12346),
            (np.nan, 0.0, 0.0, 3, 0, 0, 12347),
        ])
        model = {"voxel_keys": np.array([[0, 0, 0]], dtype=np.int32), "voxel_size": 1.0}
        transform = {"R": np.eye(3), "origin": np.array([1.0, 0.0, 0.0])}
        dense = module.SlidingPointWindow(1.0)

        raw, dense_xyz, foreground = module.prepare_frame_layers(points, model, transform, dense, 0.0)

        np.testing.assert_allclose(raw, [[-0.8, 0.2, 0.2], [1.2, 0.2, 0.2]])
        np.testing.assert_allclose(dense_xyz, raw)
        np.testing.assert_allclose(foreground, [[1.2, 0.2, 0.2]])
        for layer in (raw, dense_xyz, foreground):
            self.assertEqual(layer.shape[1], 3)
            self.assertTrue(np.issubdtype(layer.dtype, np.floating))
            self.assertTrue(np.isfinite(layer).all())

    def test_offline_iterator_preserves_metadata_and_uses_nominal_frame_times(self):
        """Catches treating unnormalized per-point timestamps as receive-time seconds."""
        module = self.load_module()
        frames = [
            self.structured_points([(1, 0, 0, 1, 0, 0, 987654321.0)]),
            self.structured_points([(2, 0, 0, 2, 0, 0, 987654322.0)]),
        ]
        metadata = [{"frame_id": "a", "stamp": {"sec": 1}}, {"frame_id": "b", "stamp": {"sec": 2}}]
        with tempfile.TemporaryDirectory() as directory:
            archive = Path(directory) / "sequence.npz"
            from ros1_background_capture import save_raw_sequence_npz
            save_raw_sequence_npz(archive, frames, metadata)
            actual = list(module.iter_offline_sequence(archive))

        self.assertEqual([row[0] for row in actual], [0, 1])
        np.testing.assert_allclose([row[1] for row in actual], [0.0, 0.1])
        self.assertEqual([row[3] for row in actual], metadata)
        np.testing.assert_array_equal(actual[0][2], frames[0])


if __name__ == "__main__":
    unittest.main()
