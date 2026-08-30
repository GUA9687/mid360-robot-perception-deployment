"""Behavior tests for training-map fitting and persistent calibration targets."""

import math
import unittest

import numpy as np

try:
    from mid360_map_calibration import (
        MapReference,
        apply_map_transform,
        extract_persistent_target_center,
        extract_position_specific_target_centers,
        fit_map_calibration,
    )
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_map_calibration import (
            MapReference,
            apply_map_transform,
            extract_persistent_target_center,
            extract_position_specific_target_centers,
            fit_map_calibration,
        )
    except (ImportError, ModuleNotFoundError):
        MapReference = None
        apply_map_transform = None
        extract_persistent_target_center = None
        extract_position_specific_target_centers = None
        fit_map_calibration = None


class MapCalibrationTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(fit_map_calibration, "mid360_map_calibration is missing")

    def test_recovers_known_rotation_translation_and_runtime_keys(self):
        """Catches row/column or source/target transform reversal."""
        angle = math.radians(35.0)
        rotation = np.array([[math.cos(angle), -math.sin(angle)], [math.sin(angle), math.cos(angle)]])
        translation = np.array([1.2, -0.7])
        measured = np.array([[0.0, 0.0], [1.5, 0.2], [0.3, 1.4], [-1.0, 0.8]])
        target = measured @ rotation.T + translation
        references = [
            MapReference(f"p{index}", tuple(target[index]), tuple(measured[index]))
            for index in range(len(measured))
        ]

        result = fit_map_calibration(references)

        np.testing.assert_allclose(result.rotation_training_from_ground, rotation, atol=1e-10)
        np.testing.assert_allclose(result.translation_training_from_ground, translation, atol=1e-10)
        np.testing.assert_allclose(apply_map_transform(measured, result), target, atol=1e-10)
        payload = result.to_transform_dict()
        self.assertIn("rotation_training_from_ground_rows", payload)
        self.assertIn("translation_training_from_ground_m", payload)

    def test_small_measurement_noise_passes_and_reports_literal_errors(self):
        """Catches reporting fit quality from training targets instead of predictions."""
        measured = np.array([[0, 0], [1, 0], [0, 1], [1, 1]], dtype=float)
        target = measured + np.array([2.0, -1.0])
        noisy = measured + np.array([[.002, -.001], [-.002, .001], [.001, .002], [-.001, -.002]])
        result = fit_map_calibration(
            [MapReference(str(i), tuple(target[i]), tuple(noisy[i])) for i in range(4)]
        )
        self.assertLess(result.rmse_m, .01)
        self.assertEqual(len(result.per_reference_error_m), 4)

    def test_rejects_duplicate_collinear_and_poor_references(self):
        """Catches underconstrained or misleading map transforms."""
        duplicate = [
            MapReference("same", (0, 0), (0, 0)),
            MapReference("same", (1, 0), (1, 0)),
            MapReference("p2", (0, 1), (0, 1)),
        ]
        collinear = [
            MapReference(str(i), (i, 0), (i, 0)) for i in range(3)
        ]
        poor = [
            MapReference("a", (0, 0), (0, 0)),
            MapReference("b", (1, 0), (1, 0)),
            MapReference("c", (0, 1), (0, 1)),
            MapReference("d", (2, 2), (1, 1)),
        ]
        for values in (duplicate, collinear, poor):
            with self.subTest(), self.assertRaises(ValueError):
                fit_map_calibration(values)


class PersistentTargetTests(unittest.TestCase):
    @staticmethod
    def background_model():
        return {
            "voxel_keys": np.empty((0, 3), dtype=np.int32),
            "presence_counts": np.empty(0, dtype=np.int32),
            "frame_count": 100,
            "threshold_count": 50,
            "voxel_size": .10,
            "min_presence_ratio": .50,
            "min_range": .05,
        }

    @staticmethod
    def frames(two_targets=False):
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        rng = np.random.default_rng(6)
        frames = []
        for _ in range(100):
            first = rng.normal((1.0, 2.0, .7), (.05, .05, .20), size=(80, 3))
            values = [first]
            if two_targets:
                values.append(rng.normal((-1.0, -2.0, .7), (.05, .05, .20), size=(80, 3)))
            xyz = np.vstack(values)
            frame = np.empty(len(xyz), dtype=dtype)
            frame["x"], frame["y"], frame["z"] = xyz.T
            frames.append(frame)
        return frames

    def test_extracts_stable_target_center_in_ground_coordinates(self):
        """Catches choosing a single noisy frame instead of persistent foreground."""
        self.assertIsNotNone(extract_persistent_target_center)
        transform = {"R": np.eye(3), "origin": np.zeros(3)}

        result = extract_persistent_target_center(
            self.frames(), self.background_model(), transform
        )

        np.testing.assert_allclose(result.center_ground_xy, (1.0, 2.0), atol=.04)
        self.assertEqual(result.frame_count, 100)
        self.assertGreater(result.point_count, 5000)

    def test_rejects_empty_or_ambiguous_persistent_foreground(self):
        """Catches guessing a calibration center without one unique target."""
        transform = {"R": np.eye(3), "origin": np.zeros(3)}
        empty = [np.empty(0, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4")]) for _ in range(100)]
        for frames in (empty, self.frames(two_targets=True)):
            with self.subTest(), self.assertRaises(ValueError):
                extract_persistent_target_center(frames, self.background_model(), transform)

    def test_cross_position_extraction_removes_shared_persistent_scene(self):
        """Catches Step 4 selecting scene clutter when the target moves between references."""
        self.assertIsNotNone(extract_position_specific_target_centers)
        rng = np.random.default_rng(831)
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])
        captures = []
        for point_id, center in (("origin", (0, 0)), ("east", (1, 0)), ("north", (0, 1))):
            frames = []
            for _ in range(100):
                shared = rng.normal((6.0, 6.0, .5), (.02, .02, .04), size=(120, 3))
                target = rng.normal((center[0], center[1], .7), (.03, .03, .08), size=(70, 3))
                xyz = np.vstack((shared, target)).astype(np.float32)
                frame = np.empty(len(xyz), dtype=dtype)
                frame["x"], frame["y"], frame["z"] = xyz.T
                frames.append(frame)
            captures.append((point_id, frames))

        observations = extract_position_specific_target_centers(
            captures, {"R": np.eye(3), "origin": np.zeros(3)}
        )

        self.assertEqual(set(observations), {"origin", "east", "north"})
        np.testing.assert_allclose(observations["origin"].center_ground_xy, (0, 0), atol=.04)
        np.testing.assert_allclose(observations["east"].center_ground_xy, (1, 0), atol=.04)
        np.testing.assert_allclose(observations["north"].center_ground_xy, (0, 1), atol=.04)
        self.assertGreater(observations["origin"].point_count, 6000)

    def test_cross_position_extraction_rejects_indistinguishable_captures(self):
        """Catches inventing three centers when all sequences contain the same object."""
        frames = self.frames()
        with self.assertRaises(ValueError):
            extract_position_specific_target_centers(
                (("a", frames), ("b", frames), ("c", frames)),
                {"R": np.eye(3), "origin": np.zeros(3)},
            )


if __name__ == "__main__":
    unittest.main()
