import math
from pathlib import Path
import unittest

try:
    from mid360_external_guidance import GuidanceConfig, GuidanceInput, ExternalGuidanceController
except (ImportError,ModuleNotFoundError):
    try: from work.mid360_external_guidance import GuidanceConfig, GuidanceInput, ExternalGuidanceController
    except (ImportError,ModuleNotFoundError): GuidanceConfig=GuidanceInput=ExternalGuidanceController=None

CONFIG_PATH=Path(__file__).resolve().parent/"config"/"mount_v2_external_guidance.json"

def inp(t,xy=(0,0),theta=math.pi/2,target=(0,1),target_yaw=0,qr=False,qr_confirmed=False,speed=0,angular_speed=0,age=0,inside=True):
    return GuidanceInput(t,xy,theta,target,target_yaw,qr,qr_confirmed,speed,angular_speed,age,inside)

class GuidanceTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(ExternalGuidanceController,"external guidance is not implemented")
        self.config=GuidanceConfig.from_json(CONFIG_PATH);self.c=ExternalGuidanceController(self.config)

    def test_config_has_approved_limits(self):
        self.assertEqual((self.config.approach_max_mps,self.config.creep_max_mps,self.config.max_angular_radps),(.08,.05,.12))
        self.assertEqual(self.config.qr_acquire_timeout_s,4.0)

    def test_turn_approach_creep_and_align(self):
        turn=self.c.step(inp(0,theta=0));self.assertEqual((turn.state,turn.linear_x_mps),("EXTERNAL_TURN",0.0))
        approach=self.c.step(inp(.1));self.assertEqual(approach.state,"EXTERNAL_APPROACH");self.assertLessEqual(approach.linear_x_mps,.08)
        creep=self.c.step(inp(.2,xy=(0,.7),qr=True));self.assertEqual(creep.state,"QR_CREEP");self.assertLessEqual(creep.linear_x_mps,.05)
        align=self.c.step(inp(.3,xy=(0,.89),theta=.3,qr=True,qr_confirmed=True));self.assertEqual((align.state,align.linear_x_mps),("FINAL_ALIGN",0.0))

    def test_arrival_requires_half_second_hold(self):
        first=self.c.step(inp(1,xy=(0,.9),theta=0,qr=True,qr_confirmed=True,speed=0));second=self.c.step(inp(1.51,xy=(0,.9),theta=0,qr=True,qr_confirmed=True,speed=0))
        self.assertFalse(first.arrived);self.assertTrue(second.arrived);self.assertEqual(second.state,"ARRIVED")

    def test_fresh_qr_arrival_does_not_force_map_yaw(self):
        first=self.c.step(inp(20.0,xy=(-.0559,1.1139),theta=1.4974,target=(0,1),target_yaw=0,qr=True,qr_confirmed=True,speed=0))
        second=self.c.step(inp(20.51,xy=(-.0559,1.1139),theta=1.4974,target=(0,1),target_yaw=0,qr=True,qr_confirmed=True,speed=0))
        self.assertEqual((first.state,first.angular_z_radps),("FINAL_ALIGN",0.0))
        self.assertEqual((second.state,second.angular_z_radps,second.arrived),("ARRIVED",0.0,True))

    def test_fresh_but_unconfirmed_qr_keeps_creeping(self):
        result=self.c.step(inp(2.0,xy=(0,.9),theta=math.pi/2,qr=True,qr_confirmed=False,speed=0))
        self.assertEqual(result.state,"QR_CREEP")
        self.assertGreater(result.linear_x_mps,0.0)

    def test_confirmed_qr_waits_for_chassis_rotation_to_stop(self):
        rotating=self.c.step(inp(3.0,qr=True,qr_confirmed=True,speed=0,angular_speed=.02))
        stopped=self.c.step(inp(3.4,qr=True,qr_confirmed=True,speed=0,angular_speed=0))
        too_soon=self.c.step(inp(3.51,qr=True,qr_confirmed=True,speed=0,angular_speed=0))
        arrived=self.c.step(inp(3.91,qr=True,qr_confirmed=True,speed=0,angular_speed=0))
        self.assertEqual((rotating.state,rotating.arrived),("FINAL_ALIGN",False))
        self.assertEqual((stopped.state,stopped.arrived),("FINAL_ALIGN",False))
        self.assertEqual((too_soon.state,too_soon.arrived),("FINAL_ALIGN",False))
        self.assertEqual((arrived.state,arrived.arrived),("ARRIVED",True))

    def test_stale_predicted_exit_and_nonfinite_fail_closed(self):
        cases=[(inp(0,age=.6),"STALE_GUIDANCE_INPUT"),(inp(0,inside=False),"PREDICTED_GEOFENCE_EXIT"),(inp(0,theta=math.nan),"INVALID_GUIDANCE_INPUT")]
        for value,reason in cases:
            with self.subTest(reason=reason):
                result=self.c.step(value);self.assertEqual((result.linear_x_mps,result.angular_z_radps,result.stop_reason),(0.0,0.0,reason))

    def test_missing_target_qr_creeps_past_final_distance_then_stops_at_search_limit(self):
        search=self.c.step(inp(0,xy=(0,.9),theta=math.pi/2,qr=False));self.assertEqual(search.state,"QR_CREEP");self.assertGreater(search.linear_x_mps,0)
        acquire=self.c.step(inp(.1,xy=(0,.98),theta=math.pi/2,qr=False));self.assertEqual(acquire.state,"QR_ACQUIRE");self.assertGreater(acquire.linear_x_mps,0)
        failed=self.c.step(inp(4.11,xy=(0,1.02),theta=-math.pi/2,qr=False));self.assertEqual(failed.stop_reason,"TARGET_QR_NOT_DETECTED")

    def test_missing_qr_search_with_large_heading_error_turns_without_translation(self):
        result=self.c.step(inp(0,xy=(.04,1.03),theta=1.4,qr=False));self.assertEqual((result.state,result.linear_x_mps),("EXTERNAL_TURN",0.0))

if __name__=="__main__":unittest.main()
