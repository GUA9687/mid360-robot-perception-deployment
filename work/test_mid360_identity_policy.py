from dataclasses import dataclass
import math
import unittest

try:
    from work.mid360_identity_policy import (
        IdentityAnchorLevel,
        classify_identity_anchor,
    )
except (ImportError, ModuleNotFoundError):
    IdentityAnchorLevel = classify_identity_anchor = None


@dataclass(frozen=True)
class Prior:
    tracking_xy: tuple[float, float]
    timestamp: float
    score: float


def prior(score, timestamp=10.0, xy=(0.0, 0.0)):
    return Prior(xy, timestamp, score)


class IdentityPolicyTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(
            classify_identity_anchor, "mid360_identity_policy is not implemented"
        )

    def test_anchor_levels_use_qr_score_and_age(self):
        cases = [
            (prior(.95), True, "QR_STRONG"),
            (prior(.95), False, "PRIOR_STRONG"),
            (prior(.85), True, "PRIOR_STRONG"),
            (prior(.60), False, "PRIOR_WEAK"),
            (prior(.39), False, "NONE"),
            (None, False, "NONE"),
        ]
        for value, qr_fresh, expected in cases:
            with self.subTest(expected=expected, qr_fresh=qr_fresh):
                result = classify_identity_anchor(value, 10.0, qr_fresh)
                self.assertEqual(result.level.value, expected)

    def test_score_boundaries_are_exact(self):
        self.assertEqual(
            classify_identity_anchor(prior(.90), 10.0, True).level,
            IdentityAnchorLevel.QR_STRONG,
        )
        self.assertEqual(
            classify_identity_anchor(prior(.80), 10.0, False).level,
            IdentityAnchorLevel.PRIOR_STRONG,
        )
        self.assertEqual(
            classify_identity_anchor(prior(.40), 10.0, False).level,
            IdentityAnchorLevel.PRIOR_WEAK,
        )

    def test_stale_future_and_invalid_prior_fail_closed(self):
        cases = [
            (prior(.99, 9.49), "STALE_PRIOR"),
            (prior(.99, 10.01), "FUTURE_PRIOR"),
            (prior(math.nan), "INVALID_PRIOR"),
            (prior(.9, xy=(math.nan, 0.0)), "INVALID_PRIOR"),
            (object(), "INVALID_PRIOR"),
        ]
        for value, reason in cases:
            with self.subTest(reason=reason):
                result = classify_identity_anchor(value, 10.0, True)
                self.assertEqual(result.level, IdentityAnchorLevel.NONE)
                self.assertEqual(result.reason, reason)
                self.assertIsNone(result.tracking_xy)

    def test_weak_anchor_keeps_position_only_for_negative_gating(self):
        result = classify_identity_anchor(prior(.65, xy=(1.2, -0.4)), 10.0, False)
        self.assertEqual(result.level, IdentityAnchorLevel.PRIOR_WEAK)
        self.assertEqual(result.tracking_xy, (1.2, -0.4))
        self.assertAlmostEqual(result.score, .65)
        self.assertAlmostEqual(result.age_s, 0.0)

    def test_receive_time_and_qr_flag_are_strict(self):
        for invalid_time in (True, math.nan, math.inf):
            with self.subTest(invalid_time=invalid_time):
                with self.assertRaises(ValueError):
                    classify_identity_anchor(prior(.9), invalid_time, True)
        with self.assertRaises(ValueError):
            classify_identity_anchor(prior(.9), 10.0, 1)


if __name__ == "__main__":
    unittest.main()
