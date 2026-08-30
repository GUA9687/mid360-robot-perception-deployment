import math
from pathlib import Path
import unittest

try:
    from work.mid360_qr_search import QrSearchConfig,QrSearchController,QrSearchInput
except (ImportError,ModuleNotFoundError):
    QrSearchConfig=QrSearchController=QrSearchInput=None

try:
    from work.mid360_qr_search import LateralEvidenceSample,evaluate_lateral_evidence
except (ImportError,ModuleNotFoundError):
    LateralEvidenceSample=evaluate_lateral_evidence=None


CONFIG_PATH=Path(__file__).resolve().parent/"config"/"mount_v2_qr_search.json"


def inp(t,xy=(0.0,0.0),yaw=0.0,quality="PENDING",score=.65,qr=True,code="00000021",qr_xy=(0.0,0.0),target=(0.0,0.0),identity=True,inside=True,alarm=False,vcu=True,age=0.0):
    return QrSearchInput(t,xy,yaw,quality,score,qr,code,qr_xy,target,identity,inside,alarm,vcu,age)


class QrSearchTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(QrSearchController,"mid360_qr_search is not implemented")
        self.config=QrSearchConfig.from_json(CONFIG_PATH);self.controller=QrSearchController("00000021",self.config);self.controller.start(0.0,(0.0,0.0),0.0,(0.0,0.0))

    def test_config_has_exact_offsets_and_differential_limits(self):
        self.assertEqual(self.config.longitudinal_offsets_m,(0.0,.03,-.03,.06,-.06,.09,-.09))
        self.assertEqual((self.config.max_linear_mps,self.config.max_angular_radps,self.config.max_radius_m),(.03,.05,.09))

    def test_point_timeout_has_margin_for_largest_longitudinal_transition(self):
        usable_distance=max(self.config.longitudinal_offsets_m)-min(self.config.longitudinal_offsets_m)-2*self.config.xy_tolerance_m
        theoretical_s=usable_distance/self.config.max_linear_mps
        self.assertGreaterEqual(self.config.point_timeout_s,theoretical_s+1.0)

    def test_qualified_entry_arrives_without_motion(self):
        decision=self.controller.step(inp(.1,quality="QUALIFIED",score=.9996))
        self.assertEqual((decision.state,decision.arrived),("ARRIVED",True))
        self.assertEqual((decision.linear_x_mps,decision.linear_y_mps,decision.angular_z_radps),(0.0,0.0,0.0))

    def test_failed_entry_starts_longitudinal_three_centimeter_move(self):
        decision=self.controller.step(inp(.1,quality="FAILED_WINDOW",score=.65))
        self.assertEqual((decision.state,decision.target_offset_m),("QR_LONGITUDINAL_SEARCH",.03))
        self.assertGreater(decision.linear_x_mps,0.0)
        self.assertLessEqual(abs(decision.linear_x_mps),.03)
        self.assertEqual((decision.linear_y_mps,decision.angular_z_radps),(0.0,0.0))

    def test_longitudinal_targets_are_fixed_in_entry_yaw_frame(self):
        controller=QrSearchController("00000021",self.config);controller.start(0.0,(1.0,2.0),math.pi/2,(1.0,2.0));controller.step(inp(.1,xy=(1,2),yaw=math.pi/2,quality="FAILED_WINDOW",qr_xy=(1,2),target=(1,2)))
        decision=controller.step(inp(.2,xy=(1.0,2.01),yaw=math.pi/2,qr_xy=(1,2),target=(1,2)))
        self.assertEqual(decision.state,"QR_LONGITUDINAL_SEARCH")
        self.assertGreater(decision.linear_x_mps,0.0)
        self.assertEqual((decision.linear_y_mps,decision.angular_z_radps),(0.0,0.0))

    def test_reaching_point_enters_zero_velocity_hold_then_advances(self):
        self.controller.step(inp(.1,quality="FAILED_WINDOW"))
        hold=self.controller.step(inp(.2,xy=(.03,0.0),quality="PENDING"))
        self.assertEqual((hold.state,hold.target_offset_m),("QR_SCORE_HOLD",.03))
        self.assertEqual((hold.linear_x_mps,hold.linear_y_mps,hold.angular_z_radps),(0.0,0.0,0.0))
        next_move=self.controller.step(inp(.8,xy=(.03,0.0),quality="FAILED_WINDOW",score=.70))
        self.assertEqual(next_move.target_offset_m,-.03)
        self.assertLess(next_move.linear_x_mps,0.0)

    def test_yaw_drift_stale_and_unsafe_inputs_stop_with_zero(self):
        self.controller.step(inp(.1,quality="FAILED_WINDOW"))
        cases=[(inp(.2,yaw=math.radians(3.1)),"YAW_DRIFT"),(inp(.3,age=.51),"STALE_QR_SEARCH_INPUT"),(inp(.4,identity=False),"IDENTITY_NOT_TRUSTED"),(inp(.5,inside=False),"PREDICTED_GEOFENCE_EXIT"),(inp(.6,alarm=True),"GEOFENCE_ALARM"),(inp(.7,vcu=False),"VCU_UNSAFE")]
        for value,reason in cases:
            controller=QrSearchController("00000021",self.config);controller.start(0.0,(0,0),0.0,(0,0));controller.step(inp(.1,quality="FAILED_WINDOW"));decision=controller.step(value)
            with self.subTest(reason=reason):
                self.assertEqual(decision.stop_reason,reason)
                self.assertEqual((decision.linear_x_mps,decision.linear_y_mps,decision.angular_z_radps),(0.0,0.0,0.0))

    def test_point_and_longitudinal_timeouts_stop(self):
        self.controller.step(inp(.1,quality="FAILED_WINDOW"))
        point_timeout=self.controller.step(inp(self.config.point_timeout_s+.11,xy=(0.0,0.0)))
        self.assertEqual(point_timeout.stop_reason,"QR_SEARCH_POINT_TIMEOUT")
        controller=QrSearchController("00000021",self.config);controller.start(0.0,(0,0),0.0,(0,0));controller.step(inp(.1,quality="FAILED_WINDOW"));long_timeout=controller.step(inp(35.01,xy=(.01,0)))
        self.assertEqual(long_timeout.stop_reason,"QR_LONGITUDINAL_TIMEOUT")

    def test_lateral_evidence_requires_dominant_stable_three_centimeters(self):
        self.assertIsNotNone(evaluate_lateral_evidence,"lateral evidence is not implemented")
        samples=[LateralEvidenceSample(i*.05,.01,.04,True,True) for i in range(11)]
        result=evaluate_lateral_evidence(samples,self.config)
        self.assertTrue(result.accepted)
        self.assertEqual(result.direction_sign,1)
        self.assertAlmostEqual(result.forward_median_m,.01)
        self.assertAlmostEqual(result.lateral_median_m,.04)

    def test_lateral_evidence_rejects_small_nondominant_or_unstable_error(self):
        self.assertIsNotNone(LateralEvidenceSample,"lateral evidence is not implemented")
        cases=[
            ([LateralEvidenceSample(i*.05,.01,.029,True,True) for i in range(11)],"LATERAL_ERROR_TOO_SMALL"),
            ([LateralEvidenceSample(i*.05,.03,.04,True,True) for i in range(11)],"LATERAL_NOT_DOMINANT"),
            ([LateralEvidenceSample(i*.05,.01,.04 if i<8 else -.04,True,True) for i in range(11)],"LATERAL_SIGN_UNSTABLE"),
            ([LateralEvidenceSample(i*.05,.01,.04,i<10,True) for i in range(11)],"QR_NOT_CONTINUOUSLY_FRESH"),
            ([LateralEvidenceSample(i*.05,.01,.04,True,i<10) for i in range(11)],"QR_LIDAR_CONFLICT"),
        ]
        for samples,reason in cases:
            with self.subTest(reason=reason):
                result=evaluate_lateral_evidence(samples,self.config)
                self.assertFalse(result.accepted)
                self.assertEqual(result.reason,reason)

    def exhaust_longitudinal(self):
        t=.1;self.controller.step(inp(t,quality="FAILED_WINDOW",score=.60))
        for index,offset in enumerate(self.config.longitudinal_offsets_m[1:]):
            t+=.1;self.controller.step(inp(t,xy=(offset,0.0),quality="PENDING",score=.60+index*.01))
            t+=.1;decision=self.controller.step(inp(t,xy=(offset,0.0),quality="FAILED_WINDOW",score=.60+index*.01))
        return t,decision

    def test_longitudinal_failure_returns_to_entry_before_lateral_evidence(self):
        t,decision=self.exhaust_longitudinal()
        self.assertEqual(decision.state,"QR_LONGITUDINAL_RETURN")
        self.assertGreater(decision.linear_x_mps,0.0)
        self.assertEqual((decision.linear_y_mps,decision.angular_z_radps),(0.0,0.0))
        centered=self.controller.step(inp(t+.1,xy=(0.0,0.0)))
        self.assertEqual(centered.state,"QR_LATERAL_EVIDENCE")
        self.assertEqual((centered.linear_x_mps,centered.linear_y_mps,centered.angular_z_radps),(0.0,0.0,0.0))

    def enter_lateral_turn(self):
        t,_=self.exhaust_longitudinal();t+=.1;self.controller.step(inp(t,xy=(0.0,0.0)))
        decision=None
        for index in range(11):
            t+=.05;decision=self.controller.step(inp(t,xy=(0,0),qr_xy=(0.0,-.04),target=(0.0,0.0)))
        return t,decision

    def test_proven_lateral_error_uses_only_turn_move_turn_hold_primitives(self):
        t,turn=self.enter_lateral_turn()
        self.assertEqual(turn.state,"QR_LATERAL_TURN_OUT")
        self.assertEqual((turn.linear_x_mps,turn.linear_y_mps),(0.0,0.0));self.assertGreater(turn.angular_z_radps,0.0)
        move=self.controller.step(inp(t+.1,xy=(0,0),yaw=math.pi/2,qr_xy=(0,-.04)))
        self.assertEqual(move.state,"QR_LATERAL_MOVE");self.assertGreater(move.linear_x_mps,0.0);self.assertEqual((move.linear_y_mps,move.angular_z_radps),(0.0,0.0))
        turn_back=self.controller.step(inp(t+.2,xy=(0,.03),yaw=math.pi/2,qr_xy=(0,-.04)))
        self.assertEqual(turn_back.state,"QR_LATERAL_TURN_BACK");self.assertEqual((turn_back.linear_x_mps,turn_back.linear_y_mps),(0.0,0.0));self.assertLess(turn_back.angular_z_radps,0.0)
        hold=self.controller.step(inp(t+.3,xy=(0,.03),yaw=0.0,qr_xy=(0,-.04)))
        self.assertEqual(hold.state,"QR_SCORE_HOLD");self.assertEqual((hold.linear_x_mps,hold.linear_y_mps,hold.angular_z_radps),(0.0,0.0,0.0))
        arrived=self.controller.step(inp(t+.9,xy=(0,.03),yaw=0.0,quality="QUALIFIED",score=.95,qr_xy=(0,-.04)))
        self.assertTrue(arrived.arrived)

    def test_insufficient_lateral_evidence_never_rotates(self):
        t,_=self.exhaust_longitudinal();t+=.1;self.controller.step(inp(t,xy=(0,0)))
        decision=None
        for _ in range(11):
            t+=.05;decision=self.controller.step(inp(t,xy=(0,0),qr_xy=(0,-.02),target=(0,0)))
        self.assertEqual(decision.stop_reason,"LATERAL_EVIDENCE_REQUIRED")
        self.assertEqual((decision.linear_x_mps,decision.linear_y_mps,decision.angular_z_radps),(0.0,0.0,0.0))

    def test_all_failed_points_return_to_best_before_reporting_failure(self):
        t=.1;self.controller.step(inp(t,quality="FAILED_WINDOW",score=.60))
        for offset in self.config.longitudinal_offsets_m[1:]:
            t+=.1;self.controller.step(inp(t,xy=(offset,0),quality="PENDING"))
            t+=.1;score=.88 if offset==.03 else .60;self.controller.step(inp(t,xy=(offset,0),quality="FAILED_WINDOW",score=score))
        t+=.1;self.controller.step(inp(t,xy=(0,0)))
        for _ in range(11):t+=.05;decision=self.controller.step(inp(t,xy=(0,0),qr_xy=(0,-.04)))
        for offset in self.config.lateral_offsets_m:
            t+=.1;self.controller.step(inp(t,xy=(0,0 if offset==.03 else self.config.lateral_offsets_m[self.config.lateral_offsets_m.index(offset)-1]),yaw=math.pi/2,qr_xy=(0,-.04)))
            t+=.1;self.controller.step(inp(t,xy=(0,offset),yaw=math.pi/2,qr_xy=(0,-.04)))
            t+=.1;self.controller.step(inp(t,xy=(0,offset),yaw=0.0,qr_xy=(0,-.04)))
            t+=.6;decision=self.controller.step(inp(t,xy=(0,offset),yaw=0.0,quality="FAILED_WINDOW",score=.70,qr_xy=(0,-.04)))
        self.assertEqual(decision.state,"QR_RETURN_TURN_OUT")
        self.assertLess(decision.angular_z_radps,0.0);self.assertEqual((decision.linear_x_mps,decision.linear_y_mps),(0.0,0.0))
        move_lateral=self.controller.step(inp(t+.1,xy=(0,.09),yaw=-math.pi/2,qr_xy=(0,-.04)))
        self.assertEqual(move_lateral.state,"QR_RETURN_LATERAL_MOVE");self.assertGreater(move_lateral.linear_x_mps,0.0);self.assertEqual((move_lateral.linear_y_mps,move_lateral.angular_z_radps),(0.0,0.0))
        turn_back=self.controller.step(inp(t+.2,xy=(0,0),yaw=-math.pi/2,qr_xy=(0,-.04)))
        self.assertEqual(turn_back.state,"QR_RETURN_TURN_BACK");self.assertGreater(turn_back.angular_z_radps,0.0)
        move_long=self.controller.step(inp(t+.3,xy=(0,0),yaw=0.0,qr_xy=(0,-.04)))
        self.assertEqual(move_long.state,"QR_RETURN_LONGITUDINAL");self.assertGreater(move_long.linear_x_mps,0.0)
        failed=self.controller.step(inp(t+.4,xy=(.03,0),yaw=0.0,qr_xy=(0,-.04)))
        self.assertEqual((failed.state,failed.stop_reason),("STOPPING","QR_SCORE_SEARCH_FAILED"))
        self.assertAlmostEqual(failed.best_score,.88)
        self.assertAlmostEqual(failed.best_offset_m,.03)

    def test_best_point_return_timeout_reports_return_failed(self):
        t,_=self.exhaust_longitudinal();t+=.1;self.controller.step(inp(t,xy=(0,0)))
        for _ in range(11):t+=.05;self.controller.step(inp(t,xy=(0,0),qr_xy=(0,-.04)))
        for offset in self.config.lateral_offsets_m:
            previous=0.0 if offset==.03 else self.config.lateral_offsets_m[self.config.lateral_offsets_m.index(offset)-1]
            t+=.1;self.controller.step(inp(t,xy=(0,previous),yaw=math.pi/2,qr_xy=(0,-.04)))
            t+=.1;self.controller.step(inp(t,xy=(0,offset),yaw=math.pi/2,qr_xy=(0,-.04)))
            t+=.1;self.controller.step(inp(t,xy=(0,offset),yaw=0.0,qr_xy=(0,-.04)))
            t+=.6;decision=self.controller.step(inp(t,xy=(0,offset),yaw=0.0,quality="FAILED_WINDOW",score=.60,qr_xy=(0,-.04)))
        self.assertEqual(decision.state,"QR_RETURN_TURN_OUT")
        failed=self.controller.step(inp(t+241,xy=(0,.09),yaw=0.0,qr_xy=(0,-.04)))
        self.assertEqual(failed.stop_reason,"QR_SCORE_RETURN_FAILED")
        self.assertEqual((failed.linear_x_mps,failed.linear_y_mps,failed.angular_z_radps),(0.0,0.0,0.0))


if __name__=="__main__":unittest.main()
