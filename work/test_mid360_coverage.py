"""Behavior tests for multi-position robot coverage verification."""

import unittest

import numpy as np

try:
    from mid360_coverage import CoverageCapture, analyze_robot_coverage
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_coverage import CoverageCapture, analyze_robot_coverage
    except (ImportError, ModuleNotFoundError):
        CoverageCapture = None
        analyze_robot_coverage = None


DTYPE = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4")])


def structured(xyz):
    xyz = np.asarray(xyz, dtype=np.float32)
    frame = np.empty(len(xyz), dtype=DTYPE)
    frame["x"], frame["y"], frame["z"] = xyz.T
    return frame


def sequence(center, *, robot_points=60, visible_frames=100):
    rng = np.random.default_rng(20260831)
    frames = []
    for frame_index in range(100):
        shared_scene = rng.normal((8.0, 8.0, 0.1), (.02, .02, .01), size=(100, 3))
        parts = [shared_scene]
        if frame_index < visible_frames:
            parts.append(
                rng.normal((center[0], center[1], .7), (.025, .025, .08), size=(robot_points, 3))
            )
        frames.append(structured(np.vstack(parts)))
    return frames


class RobotCoverageTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(analyze_robot_coverage, "mid360_coverage is missing")
        self.ground = {"R": np.eye(3), "origin": np.zeros(3)}
        self.map_transform = {
            "rotation_training_from_ground_rows": np.eye(2).tolist(),
            "translation_training_from_ground_m": [0.0, 0.0],
        }

    def test_shared_scene_is_removed_and_moving_components_are_measured_per_frame(self):
        """Catches counting common static scenery as robot coverage."""
        captures = [
            CoverageCapture("origin", (0.0, 0.0), sequence((0.0, 0.0))),
            CoverageCapture("east", (1.0, 0.0), sequence((1.0, 0.0))),
            CoverageCapture("north", (0.0, 1.0), sequence((0.0, 1.0))),
        ]

        report = analyze_robot_coverage(captures, self.ground, self.map_transform)

        self.assertEqual(report["result"], "PASS")
        self.assertEqual(report["point_count"], 3)
        for point_id, expected in (
            ("origin", [0.0, 0.0]),
            ("east", [1.0, 0.0]),
            ("north", [0.0, 1.0]),
        ):
            point = report["points"][point_id]
            self.assertEqual(point["frames_with_robot"], 100)
            self.assertGreaterEqual(point["points_per_frame_median"], 55.0)
            self.assertLessEqual(point["points_per_frame_median"], 60.0)
            self.assertEqual(point["verdict"], "PASS")
            np.testing.assert_allclose(point["measured_training_xy_m"], expected, atol=.04)
            self.assertLess(point["position_error_m"], .04)
            self.assertLess(point["component_voxels"], 30)

    def test_each_public_gate_can_fail_the_overall_verdict(self):
        """Catches accepting intermittent, sparse or wrongly located robot returns."""
        cases = (
            (
                "intermittent",
                CoverageCapture("origin", (0.0, 0.0), sequence((0.0, 0.0), visible_frames=90)),
                "DETECTION_RATE_LOW",
            ),
            (
                "sparse",
                CoverageCapture("origin", (0.0, 0.0), sequence((0.0, 0.0), robot_points=40)),
                "POINT_COUNT_LOW",
            ),
            (
                "wrong_position",
                CoverageCapture("origin", (0.35, 0.0), sequence((0.0, 0.0)),
                ),
                "POSITION_ERROR_HIGH",
            ),
        )
        for _name, first, reason in cases:
            with self.subTest(reason=reason):
                captures = [
                    first,
                    CoverageCapture("east", (1.0, 0.0), sequence((1.0, 0.0))),
                    CoverageCapture("north", (0.0, 1.0), sequence((0.0, 1.0))),
                ]
                report = analyze_robot_coverage(captures, self.ground, self.map_transform)
                self.assertEqual(report["result"], "FAIL")
                self.assertEqual(report["points"]["origin"]["verdict"], "FAIL")
                self.assertIn(reason, report["points"]["origin"]["failure_reasons"])

    def test_rejects_underconstrained_duplicate_or_indistinguishable_positions(self):
        """Catches producing a confident report without three distinct observations."""
        valid = CoverageCapture("origin", (0.0, 0.0), sequence((0.0, 0.0)))
        duplicate = CoverageCapture("origin", (1.0, 0.0), sequence((1.0, 0.0)))
        same_a = CoverageCapture("a", (0.0, 0.0), sequence((0.0, 0.0)))
        same_b = CoverageCapture("b", (1.0, 0.0), sequence((0.0, 0.0)))
        same_c = CoverageCapture("c", (0.0, 1.0), sequence((0.0, 0.0)))

        for captures in ((valid, duplicate), (same_a, same_b, same_c)):
            with self.subTest(), self.assertRaises(ValueError):
                analyze_robot_coverage(captures, self.ground, self.map_transform)


if __name__ == "__main__":
    unittest.main()
