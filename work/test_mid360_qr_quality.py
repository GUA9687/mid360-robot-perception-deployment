import math
import unittest

try:
    from work.mid360_qr_quality import (
        QrQualityConfig,
        QrQualityEvaluator,
        QrQualitySample,
    )
except (ImportError,ModuleNotFoundError):
    QrQualityConfig=QrQualityEvaluator=QrQualitySample=None


def sample(t,score=.96,qr=True,code="00000021",linear=0.0,angular=0.0):
    return QrQualitySample(t,score,qr,code,linear,linear,angular,angular)


class QrQualityTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(QrQualityEvaluator,"mid360_qr_quality is not implemented")
        self.evaluator=QrQualityEvaluator("00000021",QrQualityConfig())

    def feed(self,values):
        result=None
        for value in values:result=self.evaluator.add(value)
        return result

    def test_high_score_fresh_qr_stationary_window_qualifies(self):
        result=self.feed([sample(i*.05) for i in range(11)])
        self.assertEqual(result.state,"QUALIFIED")
        self.assertTrue(result.qualified)
        self.assertEqual(result.sample_count,11)
        self.assertAlmostEqual(result.score_median,.96)
        self.assertEqual((result.score_qualified_ratio,result.qr_fresh_ratio),(1.0,1.0))

    def test_ten_hz_six_samples_cover_half_second(self):
        result=self.feed([sample(i*.1) for i in range(6)])
        self.assertEqual((result.state,result.sample_count),("QUALIFIED",6))

    def test_slightly_slow_ten_hz_does_not_drop_entry_sample(self):
        timestamps=[0.0,.102,.204,.306,.408,.512]
        result=self.feed([sample(value) for value in timestamps])
        self.assertEqual((result.state,result.sample_count),("QUALIFIED",6))

    def test_score_point_nine_boundary_qualifies(self):
        result=self.feed([sample(i*.05,score=.90) for i in range(11)])
        self.assertEqual(result.state,"QUALIFIED")

    def test_low_score_sixty_to_seventy_never_qualifies(self):
        scores=[.60,.61,.62,.63,.64,.65,.66,.67,.68,.69,.70]
        result=self.feed([sample(i*.05,score=value) for i,value in enumerate(scores)])
        self.assertEqual((result.state,result.qualified,result.reason),("FAILED_WINDOW",False,"SCORE_NOT_QUALIFIED"))

    def test_short_window_remains_pending(self):
        result=self.feed([sample(i*.05) for i in range(10)])
        self.assertEqual((result.state,result.sample_count),("PENDING",10))

    def test_less_than_eighty_percent_score_or_qr_ratio_fails(self):
        score_values=[.95]*8+[.70]*3
        score_result=self.feed([sample(i*.05,score=value) for i,value in enumerate(score_values)])
        self.assertEqual(score_result.reason,"SCORE_PASS_RATIO_LOW")
        self.evaluator=QrQualityEvaluator("00000021",QrQualityConfig())
        qr_result=self.feed([sample(i*.05,qr=i<8) for i in range(11)])
        self.assertEqual(qr_result.reason,"QR_FRESH_RATIO_LOW")

    def test_wrong_qr_fails_but_motion_restarts_stationary_window(self):
        wrong=self.evaluator.add(sample(0.0,code="00000018"))
        self.assertEqual((wrong.state,wrong.reason),("FAILED_WINDOW","QR_ID_MISMATCH"))
        self.evaluator=QrQualityEvaluator("00000021",QrQualityConfig())
        moving=self.evaluator.add(sample(0.0,linear=.011))
        self.assertEqual((moving.state,moving.reason,moving.sample_count),("PENDING","CHASSIS_MOVING",0))
        stationary=self.evaluator.add(sample(.1))
        self.assertEqual((stationary.state,stationary.sample_count),("PENDING",1))
        self.evaluator=QrQualityEvaluator("00000021",QrQualityConfig())
        rotating=self.evaluator.add(sample(0.0,angular=.011))
        self.assertEqual((rotating.state,rotating.reason,rotating.sample_count),("PENDING","CHASSIS_MOVING",0))

    def test_invalid_values_and_timestamp_regression_are_rejected(self):
        with self.assertRaises(ValueError):QrQualityEvaluator("",QrQualityConfig())
        for invalid in (True,math.nan,math.inf,-.1,1.1):
            with self.subTest(invalid=invalid):
                with self.assertRaises(ValueError):sample(0.0,score=invalid)
        self.evaluator.add(sample(1.0))
        with self.assertRaises(ValueError):self.evaluator.add(sample(1.0))


if __name__=="__main__":unittest.main()
