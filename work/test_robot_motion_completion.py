import importlib
import math
import unittest


class NavigationCompletionTests(unittest.TestCase):
    @staticmethod
    def _module():
        try:
            return importlib.import_module("work.robot_motion.motion_completion")
        except ModuleNotFoundError as error:
            raise AssertionError("motion_completion module is missing") from error

    def test_rejects_finish_observed_before_goal_acceptance(self):
        completion = self._module()

        allowed = completion.navigation_completion_allowed(
            state="finish",
            state_seen=9.9,
            goal_accepted_at=10.0,
            current_pose=(0.0, 1.0, 0.0),
            target_pose=(0.0, 1.0, 0.0),
        )

        self.assertFalse(allowed)

    def test_rejects_fresh_finish_when_heading_is_not_at_target(self):
        completion = self._module()

        allowed = completion.navigation_completion_allowed(
            state="finish",
            state_seen=10.1,
            goal_accepted_at=10.0,
            current_pose=(0.01, 1.02, -math.pi / 2),
            target_pose=(0.0, 1.0, 0.0),
        )

        self.assertFalse(allowed)

    def test_accepts_fresh_finish_with_wrapped_heading_in_tolerance(self):
        completion = self._module()

        allowed = completion.navigation_completion_allowed(
            state="finish",
            state_seen=10.1,
            goal_accepted_at=10.0,
            current_pose=(0.01, 1.02, -2 * math.pi + 0.04),
            target_pose=(0.0, 1.0, 0.0),
        )

        self.assertTrue(allowed)


if __name__ == "__main__":
    unittest.main()
