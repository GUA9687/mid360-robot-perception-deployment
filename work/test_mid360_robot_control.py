"""Deterministic tests for robot recovery, handoff, and bottom-stop behavior."""

from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from pathlib import Path
from work.mid360_external_guidance import GuidanceConfig,ExternalGuidanceController
from work.mid360_qr_quality import QrQualityConfig
from work.mid360_qr_search import QrSearchConfig

try:
    from mid360_robot_control import (
        MonitoringObservation, RobotRecoveryCoordinator, RobotTelemetry, StopReason,
    )
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_robot_control import (
            MonitoringObservation, RobotRecoveryCoordinator, RobotTelemetry, StopReason,
        )
    except (ImportError, ModuleNotFoundError):
        MonitoringObservation = RobotRecoveryCoordinator = RobotTelemetry = StopReason = None


class FakeBridge:
    def __init__(self):
        self.commands = []
        self.supervisor_state = "ONLINE"
        self.telemetry = RobotTelemetry.ready(
            timestamp=10.0, xy=(0.0, 0.5), theta=0.0,
            location_score=0.7, chassis_enabled=True,
        ) if RobotTelemetry else None

    def send(self, command, **payload):
        self.commands.append((command, payload))

    def latest_telemetry(self):
        return self.telemetry

    def supervisor_snapshot(self):
        return SimpleNamespace(state=self.supervisor_state,to_dict=lambda:{
            "state":self.supervisor_state,"generation":3,"reconnect_count":2,
            "consecutive_safe_samples":3,"retry_in_s":0.0,
            "last_disconnect_reason":"TELEMETRY_STALE","last_connected_at":12.0,
            "last_telemetry_age_s":.02,
        })


def observation(timestamp=10.0, xy=(0.0, 0.5), tracking="TRACKING", safety="INSIDE", speed=0.0, alarm=False):
    return MonitoringObservation(
        timestamp=timestamp, tracking_state=tracking, training_xy=xy,
        speed_mps=speed, safety_state=safety, lidar_online=True,alarm_active=alarm,
    )


class RobotRecoveryCoordinatorTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(RobotRecoveryCoordinator, "mid360_robot_control is not implemented")
        self.bridge = FakeBridge()
        self.control = RobotRecoveryCoordinator(self.bridge, effective_contains=lambda _xy: True)
        self.control.observe(observation(10.0))
        self.control.observe(observation(10.6))

    def test_goto_uses_server_qr_pose_and_starts_external_guidance(self):
        result = self.control.request_goto("00000021", now=10.6)
        self.assertTrue(result.accepted)
        self.assertEqual(self.control.snapshot().state, "EXTERNAL_GUIDANCE")
        self.assertIn(("goto", {"code_id": "00000021", "pose": [0.0, 1.0, 0.0]}), self.bridge.commands)

    def test_manual_stop_orders_navigation_cancel_before_disable_and_confirms(self):
        self.control.request_goto("00000021", now=10.6)
        self.bridge.commands.clear()
        self.control.request_stop(StopReason.MANUAL, now=10.7)
        self.assertEqual(self.bridge.commands, [("stop_navigation", {}), ("disable", {})])
        self.bridge.telemetry = replace(
            self.bridge.telemetry, timestamp=10.8, chassis_enabled=False,
            chassis_speed_mps=0.0,
        )
        self.control.observe(observation(10.8))
        self.assertEqual(self.control.snapshot().state, "STOPPED_DISABLED")

    def test_bottom_zero_confirms_stop_despite_lidar_velocity_jitter(self):
        self.control.request_goto("00000021",now=10.6);self.control.request_stop(StopReason.MANUAL,now=10.7)
        self.bridge.telemetry=replace(self.bridge.telemetry,timestamp=10.8,chassis_enabled=False,chassis_speed_mps=0.0,cmd_speed_mps=0.0,chassis_angular_speed_radps=0.0,cmd_angular_speed_radps=0.0)

        snapshot=self.control.observe(observation(10.8,speed=.05))

        self.assertEqual(snapshot.state,"STOPPED_DISABLED")

    def test_manual_stop_from_ready_disables_without_blocking_navigation_cancel(self):
        self.bridge.commands.clear();result=self.control.request_stop(StopReason.MANUAL,now=10.7)
        self.assertTrue(result.accepted)
        self.assertEqual(self.bridge.commands,[("disable",{})])
        self.assertEqual(self.control.snapshot().state,"STOPPING")

    def test_alarm_uses_same_idempotent_stop_path(self):
        self.control.request_goto("00000021", now=10.6)
        self.bridge.commands.clear()
        self.control.observe(observation(10.7, safety="ALARM"))
        self.control.observe(observation(10.8, safety="ALARM"))
        self.assertEqual(self.bridge.commands, [("stop_navigation", {}), ("disable", {})])
        self.assertEqual(self.control.snapshot().last_stop_reason, "GEOFENCE_ALARM")

    def test_tracking_loss_stops_after_half_second_without_more_external_pose(self):
        self.control.request_goto("00000021", now=10.6)
        self.bridge.commands.clear()
        self.control.observe(observation(11.0, tracking="COASTING"))
        self.control.observe(observation(11.51, tracking="LOST"))
        self.assertFalse(any(kind == "external_pose" for kind, _ in self.bridge.commands))
        self.assertEqual(self.bridge.commands[-2:], [("stop_navigation", {}), ("disable", {})])

    def test_two_consistent_known_qr_detections_handoff_without_stop(self):
        self.control.request_goto("00000021", now=10.6)
        for when in (10.8, 11.1):
            self.bridge.telemetry = replace(
                self.bridge.telemetry, timestamp=when, detected_qr_id="00000012",
                detected_qr_xy=(0.01, -1.01), qr_detected_at=when,
            )
            self.control.observe(observation(when, xy=(0.0, -1.0)))
        self.assertEqual(self.control.snapshot().state, "QR_FINE_NAV")
        self.assertIn(("stop_external_pose", {}), self.bridge.commands)
        self.assertNotIn(("disable", {}), self.bridge.commands)

    def test_starting_qr_does_not_handoff_before_external_motion(self):
        self.control.request_goto("00000021",now=10.6)
        for when in (10.8,11.1):
            self.bridge.telemetry=replace(self.bridge.telemetry,timestamp=when,detected_qr_id="00000013",detected_qr_xy=(0.0,0.0),qr_detected_at=when,move_state="moving")
            self.control.observe(observation(when,xy=(0.02,0.52)))
        self.assertEqual(self.control.snapshot().state,"EXTERNAL_GUIDANCE")
        self.assertNotIn(("stop_external_pose",{}),self.bridge.commands)

    def test_navigation_failed_during_guidance_stops_immediately(self):
        self.control.request_goto("00000021",now=10.6); self.bridge.commands.clear()
        self.bridge.telemetry=replace(self.bridge.telemetry,timestamp=10.8,move_state="failed")
        self.control.observe(observation(10.8,xy=(0.02,0.06)))
        self.assertEqual(self.control.snapshot().last_stop_reason,"NAVIGATION_FAILED")
        self.assertEqual(self.bridge.commands[-2:],[("stop_navigation",{}),("disable",{})])

    def test_navigation_without_fresh_active_state_stops_after_five_seconds(self):
        self.control.request_goto("00000021",now=10.6);self.bridge.commands.clear()
        self.bridge.telemetry=replace(self.bridge.telemetry,timestamp=15.61,move_state="cancel")
        self.control.observe(observation(15.61,xy=(0.02,0.06)))
        self.assertEqual(self.control.snapshot().last_stop_reason,"NAVIGATION_FAILED")
        self.assertEqual(self.bridge.commands[-2:],[("stop_navigation",{}),("disable",{})])

    def test_qr_lidar_conflict_stops_instead_of_guessing(self):
        self.control.request_goto("00000021", now=10.6)
        for when in (10.8, 11.1):
            self.bridge.telemetry = replace(
                self.bridge.telemetry, timestamp=when, detected_qr_id="00000012",
                detected_qr_xy=(0.8, -1.0), qr_detected_at=when,
            )
            self.control.observe(observation(when, xy=(0.0, -1.0)))
        self.assertEqual(self.control.snapshot().error, "QR_LIDAR_CONFLICT")
        self.assertEqual(self.bridge.commands[-2:], [("stop_navigation", {}), ("disable", {})])

    def test_fresh_finish_near_target_becomes_arrived_without_disable(self):
        self.control.request_goto("00000021", now=10.6)
        for when in (10.8, 11.1):
            self.bridge.telemetry=replace(self.bridge.telemetry,timestamp=when,detected_qr_id="00000021",detected_qr_xy=(0.0,1.0),qr_detected_at=when,move_state="moving")
            self.control.observe(observation(when,xy=(0.0,1.0)))
        self.bridge.commands.clear()
        self.bridge.telemetry=replace(self.bridge.telemetry,timestamp=11.2,move_state="finish",chassis_speed_mps=0.0,detected_qr_id="00000021",detected_qr_xy=(0.0,1.0),qr_detected_at=11.2)
        self.control.observe(observation(11.2,xy=(0.0,1.0),speed=0.0))
        self.control.observe(observation(11.71,xy=(0.0,1.0),speed=0.0))
        self.assertEqual(self.control.snapshot().state,"ARRIVED")
        self.assertNotIn(("disable",{}),self.bridge.commands)

    def test_cold_start_and_unknown_target_never_send_commands(self):
        cold = FakeBridge()
        cold.telemetry = replace(cold.telemetry, qr_initialized=False)
        control = RobotRecoveryCoordinator(cold, effective_contains=lambda _xy: True)
        control.observe(observation(10.0)); control.observe(observation(10.6))
        result = control.request_goto("00000021", now=10.6)
        self.assertFalse(result.accepted)
        self.assertEqual(result.error, "COLD_START_UNSUPPORTED")
        with self.assertRaises(KeyError):
            control.request_goto("00009999", now=10.7)
        self.assertEqual(cold.commands, [])

    def test_direct_controller_emits_velocity_and_never_navigation_goto(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,theta=0.0)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10));control.observe(observation(10.6));control.request_goto("00000021",now=10.6);control.observe(observation(10.7))
        self.assertFalse(any(kind=="goto" for kind,_ in bridge.commands))
        commands=[payload for kind,payload in bridge.commands if kind=="manual_velocity"]
        self.assertTrue(commands);self.assertEqual(commands[-1]["linear_x_mps"],0.0);self.assertLessEqual(abs(commands[-1]["angular_z_radps"]),.12);self.assertEqual(commands[-1]["valid_for_s"],.25)

    def test_direct_heading_uses_bottom_odom_delta_after_map_yaw_anchor(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,theta=0.0,chassis_odom_yaw_rad=0.0)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10,xy=(0,.5)));control.observe(observation(10.6,xy=(0,.5)));control.request_goto("00000021",now=10.6);bridge.commands.clear()
        bridge.telemetry=replace(bridge.telemetry,timestamp=10.7,theta=0.0,chassis_odom_yaw_rad=math.pi/2)

        control.observe(observation(10.7,xy=(0,.55)))

        velocity=[payload for kind,payload in bridge.commands if kind=="manual_velocity"][-1]
        self.assertGreater(velocity["linear_x_mps"],0.0)
        self.assertAlmostEqual(velocity["angular_z_radps"],0.0,places=6)

    def test_direct_control_detects_bridge_disabled_chassis(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"));bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,theta=0.0)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller);control.observe(observation(10));control.observe(observation(10.6));control.request_goto("00000021",now=10.6)
        bridge.telemetry=replace(bridge.telemetry,timestamp=10.7,chassis_enabled=False);control.observe(observation(10.7))
        self.assertEqual((control.snapshot().state,control.snapshot().error),("STOPPED_DISABLED","CHASSIS_DISABLED"))

    def test_direct_control_zeroes_missing_calibrated_position_then_stops(self):
        class CachedVelocityBridge(FakeBridge):
            def __init__(self):super().__init__();self.desired_velocity=(.03,0.0)
            def set_manual_velocity(self,linear_x_mps,angular_z_radps):self.desired_velocity=(linear_x_mps,angular_z_radps)
            def clear_manual_velocity(self):self.desired_velocity=None;self.commands.append(("manual_velocity_stop",{}))
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"));bridge=CachedVelocityBridge();bridge.telemetry=replace(bridge.telemetry,chassis_odom_yaw_rad=0.0)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller);control.observe(observation(10));control.observe(observation(10.6));control.request_goto("00000021",now=10.6);bridge.commands.clear()

        first=control.observe(observation(10.7,xy=None,tracking="TRACKING"))
        bridge.telemetry=replace(bridge.telemetry,timestamp=11.21,location_received_at=11.21)
        stopped=control.observe(observation(11.21,xy=None,tracking="TRACKING"))

        self.assertIsNone(bridge.desired_velocity)
        self.assertNotEqual(first.state,"FAILED")
        self.assertEqual((stopped.state,stopped.last_stop_reason),("STOPPING","TRACKING_LOST"))
        self.assertEqual(bridge.commands[-1],("disable",{}))

    def test_idle_disabled_chassis_is_exposed_as_stopped_disabled(self):
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,timestamp=10.0,chassis_enabled=False)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        snapshot=control.observe(observation(10.0))
        self.assertEqual(snapshot.state,"STOPPED_DISABLED")
        self.assertFalse(snapshot.can_goto)
        self.assertTrue(snapshot.can_enable)

    def test_goto_button_waits_for_chassis_and_vcu_readiness(self):
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        control.observe(observation(10.0));control.observe(observation(10.6))
        bridge.telemetry=replace(bridge.telemetry,chassis_enabled=False)
        self.assertFalse(control.snapshot().can_goto)
        bridge.telemetry=replace(bridge.telemetry,chassis_enabled=True,vcu_safe=False)
        self.assertFalse(control.snapshot().can_goto)
        bridge.telemetry=replace(bridge.telemetry,vcu_safe=True)
        self.assertTrue(control.snapshot().can_goto)

    def test_enable_ignores_stale_disabled_telemetry_during_ack_grace(self):
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,timestamp=10.0,chassis_enabled=False)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        control.observe(observation(10.0))
        result=control.request_enable(now=10.1)
        snapshot=control.observe(observation(10.2))
        self.assertTrue(result.accepted)
        self.assertEqual(snapshot.state,"READY")
        self.assertEqual(bridge.commands,[("enable",{})])

    def test_enable_returns_to_stopped_when_ack_grace_expires(self):
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,timestamp=10.0,chassis_enabled=False)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        control.observe(observation(10.0));control.request_enable(now=10.1)
        snapshot=control.observe(observation(11.2))
        self.assertEqual(snapshot.state,"STOPPED_DISABLED")

    def test_late_enable_ack_from_same_request_recovers_ready_without_second_click(self):
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,timestamp=10.0,chassis_enabled=False)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        control.observe(observation(10.0));control.request_enable(now=10.1);control.observe(observation(11.2))
        bridge.telemetry=replace(bridge.telemetry,timestamp=11.3,chassis_enabled=True)

        snapshot=control.observe(observation(11.3))

        self.assertEqual(snapshot.state,"READY")
        self.assertTrue(snapshot.can_goto)

    def test_stale_bridge_telemetry_is_offline_and_blocks_controls(self):
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        control.observe(observation(10.0));snapshot=control.observe(observation(11.0))
        self.assertEqual(snapshot.connection,"OFFLINE")
        self.assertAlmostEqual(snapshot.location_age_s,1.0)
        self.assertFalse(snapshot.can_goto)
        self.assertFalse(snapshot.can_enable)

    def test_telemetry_up_to_fifty_ms_ahead_of_lidar_is_fresh(self):
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,timestamp=10.03,location_received_at=10.02)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        snapshot=control.observe(observation(10.0))
        self.assertEqual(snapshot.connection,"ONLINE")
        self.assertEqual(snapshot.location_age_s,0.0)

    def test_real_bridge_health_is_authoritative_over_lidar_phase_skew(self):
        bridge=FakeBridge();bridge.healthy=True;bridge.telemetry=replace(bridge.telemetry,timestamp=10.2,location_received_at=10.19)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        snapshot=control.observe(observation(10.0))
        self.assertEqual(snapshot.connection,"ONLINE")

    def test_unhealthy_real_bridge_is_offline_even_with_recent_telemetry(self):
        bridge=FakeBridge();bridge.healthy=False
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        snapshot=control.observe(observation(10.0))
        self.assertEqual(snapshot.connection,"OFFLINE")

    def test_bridge_timeout_during_direct_motion_latches_stop_failed(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10.0));control.observe(observation(10.6));control.request_goto("00000021",now=10.6)
        snapshot=control.observe(observation(11.5))
        self.assertEqual((snapshot.connection,snapshot.state,snapshot.error,snapshot.last_stop_reason),("OFFLINE","STOP_FAILED","BRIDGE_TIMEOUT","BRIDGE_TIMEOUT"))
        self.assertEqual(bridge.commands[-2:],[("manual_velocity_stop",{}),("disable",{})])

    def test_bridge_timeout_recovers_only_after_fresh_disabled_zero(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10.0));control.observe(observation(10.6));control.request_goto("00000021",now=10.6);control.observe(observation(11.5))
        bridge.telemetry=replace(bridge.telemetry,timestamp=11.6,chassis_enabled=False,chassis_speed_mps=0.0,cmd_speed_mps=0.0,chassis_angular_speed_radps=0.0,cmd_angular_speed_radps=0.0)
        snapshot=control.observe(observation(11.6))
        self.assertEqual((snapshot.connection,snapshot.state,snapshot.error),("ONLINE","STOPPED_DISABLED",None))

    def test_bridge_timeout_does_not_recover_before_supervisor_is_safely_online(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10.0));control.observe(observation(10.6));control.request_goto("00000021",now=10.6);control.observe(observation(11.5))
        bridge.telemetry=replace(bridge.telemetry,timestamp=11.6,chassis_enabled=False,chassis_speed_mps=0.0,cmd_speed_mps=0.0,chassis_angular_speed_radps=0.0,cmd_angular_speed_radps=0.0)
        bridge.supervisor_state="WAITING_SAFE_TELEMETRY";waiting=control.observe(observation(11.6))
        self.assertEqual((waiting.state,waiting.error),("STOP_FAILED","BRIDGE_TIMEOUT"))
        bridge.supervisor_state="ONLINE";recovered=control.observe(observation(11.7))
        self.assertEqual((recovered.state,recovered.error),("STOPPED_DISABLED",None))

    def test_active_control_treats_waiting_supervisor_as_bridge_timeout(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10.0));control.observe(observation(10.6));control.request_goto("00000021",now=10.6)
        bridge.telemetry=replace(bridge.telemetry,timestamp=10.7);bridge.supervisor_state="WAITING_SAFE_TELEMETRY"
        snapshot=control.observe(observation(10.7))
        self.assertEqual((snapshot.state,snapshot.error,snapshot.last_stop_reason),("STOP_FAILED","BRIDGE_TIMEOUT","BRIDGE_TIMEOUT"))

    def test_waiting_supervisor_rejects_goto_and_enable_prechecks(self):
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        control.observe(observation(10.0));control.observe(observation(10.6));bridge.supervisor_state="WAITING_SAFE_TELEMETRY"
        goto=control.request_goto("00000021",now=10.6)
        self.assertEqual((goto.accepted,goto.error),(False,"ROBOT_DISCONNECTED"))
        bridge.telemetry=replace(bridge.telemetry,chassis_enabled=False);control.observe(observation(10.7))
        enable=control.request_enable(now=10.7)
        self.assertEqual((enable.accepted,enable.error),(False,"ENABLE_PRECHECK_FAILED"))

    def test_latched_alarm_blocks_enable_during_outside_pending(self):
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,timestamp=10.0,chassis_enabled=False)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        snapshot=control.observe(observation(10.0,safety="OUTSIDE_PENDING",alarm=True))
        result=control.request_enable(now=10.1)
        self.assertFalse(snapshot.can_enable)
        self.assertEqual((result.accepted,result.error),(False,"GEOFENCE_ALARM"))
        self.assertEqual(bridge.commands,[])

    def test_latched_alarm_rejects_goto_during_outside_pending(self):
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        control.observe(observation(10.0,safety="OUTSIDE_PENDING",alarm=True))
        snapshot=control.observe(observation(10.6,safety="OUTSIDE_PENDING",alarm=True))
        result=control.request_goto("00000021",now=10.6)
        self.assertFalse(snapshot.can_goto)
        self.assertEqual((result.accepted,result.error),(False,"GEOFENCE_ALARM"))
        self.assertEqual(bridge.commands,[])

    def test_snapshot_exposes_internal_location_score_yaw_and_qr_freshness(self):
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,timestamp=10.0,location_xy=(-.0023,1.0151),theta=-2.26895,location_score=.99963,location_received_at=9.80,detected_qr_id="00000021",detected_qr_xy=(-.0023,1.0151),detected_qr_yaw=-2.26726,qr_detected_at=9.90,manual_velocity_expiry_count=3,manual_velocity_max_gap_s=.62,manual_velocity_last_expiry_gap_s=.55)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        snapshot=control.snapshot()
        self.assertAlmostEqual(snapshot.location_x_m,-.0023)
        self.assertAlmostEqual(snapshot.location_y_m,1.0151)
        self.assertAlmostEqual(snapshot.location_yaw_deg,-129.999,places=2)
        self.assertAlmostEqual(snapshot.location_score,.99963)
        self.assertAlmostEqual(snapshot.location_age_s,.20)
        self.assertTrue(snapshot.score_qualified)
        self.assertAlmostEqual(snapshot.qr_age_s,.10)
        self.assertTrue(snapshot.qr_fresh)
        self.assertEqual(snapshot.identity_anchor_level,"NONE")
        self.assertEqual(snapshot.candidate_count,0)
        self.assertEqual(snapshot.manual_velocity_expiry_count,3)
        self.assertAlmostEqual(snapshot.manual_velocity_max_gap_s,.62)
        self.assertAlmostEqual(snapshot.manual_velocity_last_expiry_gap_s,.55)

    def test_snapshot_exposes_bridge_supervisor_and_blocks_controls_until_online(self):
        bridge=FakeBridge();control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True)
        online=control.observe(observation(10.0));self.assertEqual(online.to_dict()["bridge_supervisor"]["generation"],3)
        bridge.supervisor_state="BACKOFF";offline=control.observe(observation(10.1))
        self.assertEqual(offline.connection,"OFFLINE")
        self.assertFalse(offline.can_goto);self.assertFalse(offline.can_enable);self.assertFalse(offline.can_stop)

    def test_direct_controller_completes_synthetic_qr21_without_disable(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,theta=1.4974,chassis_speed_mps=0.0,cmd_speed_mps=0.0)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10,xy=(0,.5)));control.observe(observation(10.6,xy=(0,.5)));control.request_goto("00000021",now=10.6)
        for t,y in ((10.7,.55),(10.8,.7),(10.9,.88)):
            if y>=.7:bridge.telemetry=replace(bridge.telemetry,timestamp=t,detected_qr_id="00000021",detected_qr_xy=(0,y),qr_detected_at=t)
            control.observe(observation(t,xy=(0,y),speed=.04))
        final_start=len(bridge.commands)
        bridge.telemetry=replace(bridge.telemetry,timestamp=11.0,detected_qr_id="00000021",detected_qr_xy=(.002,1.0074),qr_detected_at=11.0)
        control.observe(observation(11.0,xy=(-.0559,1.1139),speed=.022));control.observe(observation(11.51,xy=(-.0559,1.1139),speed=.022))
        self.assertEqual(control.snapshot().state,"ARRIVED")
        self.assertTrue(control.snapshot().chassis_enabled)
        velocities=[p for k,p in bridge.commands if k=="manual_velocity"]
        final_velocities=[p for k,p in bridge.commands[final_start:] if k=="manual_velocity"]
        self.assertTrue(all(abs(p["linear_x_mps"])<=.08 and abs(p["angular_z_radps"])<=.12 for p in velocities))
        self.assertTrue(final_velocities);self.assertTrue(all(p["angular_z_radps"]==0.0 for p in final_velocities))
        self.assertEqual(sum(k=="manual_velocity_stop" for k,_ in bridge.commands),5)
        self.assertFalse(any(k=="disable" for k,_ in bridge.commands))

    def test_direct_controller_stops_on_qr_lidar_conflict(self):
        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,theta=1.4974,chassis_speed_mps=0.0,cmd_speed_mps=0.0)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10,xy=(0,.5)));control.observe(observation(10.6,xy=(0,.5)));control.request_goto("00000021",now=10.6)
        bridge.commands.clear()
        bridge.telemetry=replace(bridge.telemetry,timestamp=10.7,detected_qr_id="00000021",detected_qr_xy=(0,1),qr_detected_at=10.7)
        control.observe(observation(10.7,xy=(.5,1),speed=0.0))
        self.assertEqual((control.snapshot().state,control.snapshot().error),("STOPPING","QR_LIDAR_CONFLICT"))
        self.assertEqual(bridge.commands[-2:],[('manual_velocity_stop',{}),('disable',{})])

    def test_direct_stop_reason_clears_cached_velocity_before_disable(self):
        class CachedVelocityBridge(FakeBridge):
            def __init__(self):
                super().__init__();self.desired_velocity=(0.03,0.0)
            def set_manual_velocity(self,linear_x_mps,angular_z_radps):
                self.desired_velocity=(linear_x_mps,angular_z_radps)
            def clear_manual_velocity(self):
                self.desired_velocity=None;self.commands.append(("manual_velocity_stop",{}))

        controller=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"))
        bridge=CachedVelocityBridge();bridge.telemetry=replace(bridge.telemetry,theta=math.pi/2,chassis_speed_mps=0.0,cmd_speed_mps=0.0)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=controller)
        control.observe(observation(10,xy=(0,.5)));control.observe(observation(10.6,xy=(0,.5)));control.request_goto("00000021",now=10.6)
        bridge.desired_velocity=(0.03,0.0);bridge.commands.clear()

        control.observe(observation(10.7,xy=(0.0,0.99),speed=0.0))
        self.assertEqual(control.snapshot().state,"QR_ACQUIRE")
        bridge.telemetry=replace(bridge.telemetry,timestamp=14.8,location_received_at=14.8)
        control.observe(observation(14.8,xy=(0.0,1.01),speed=0.0))

        self.assertEqual(control.snapshot().error,"TARGET_QR_NOT_DETECTED")
        self.assertIsNone(bridge.desired_velocity)
        self.assertEqual(bridge.commands[-2:],[("manual_velocity_stop",{}),("disable",{})])

    def search_control(self,score):
        guidance=ExternalGuidanceController(GuidanceConfig.from_json(Path(__file__).parent/"config"/"mount_v2_external_guidance.json"));bridge=FakeBridge();bridge.telemetry=replace(bridge.telemetry,theta=0.0,location_score=score,location_received_at=10.6,chassis_speed_mps=0.0,cmd_speed_mps=0.0,chassis_angular_speed_radps=0.0,cmd_angular_speed_radps=0.0)
        control=RobotRecoveryCoordinator(bridge,effective_contains=lambda _xy:True,guidance_controller=guidance,qr_quality_config=QrQualityConfig(),qr_search_config=QrSearchConfig.from_json(Path(__file__).parent/"config"/"mount_v2_qr_search.json"));control.observe(observation(10,xy=(0,.5)));control.observe(observation(10.6,xy=(0,.5)));control.request_goto("00000021",now=10.6);return control,bridge

    def test_high_score_target_qr_arrives_without_nonzero_search_command(self):
        control,bridge=self.search_control(.96);bridge.commands.clear()
        for index in range(11):
            t=10.7+index*.05;bridge.telemetry=replace(bridge.telemetry,timestamp=t,location_xy=(0,1),location_score=.96,location_received_at=t,detected_qr_id="00000021",detected_qr_xy=(0,1),qr_detected_at=t);control.observe(observation(t,xy=(-.05,1.10),speed=.02))
        self.assertEqual(control.snapshot().state,"ARRIVED")
        velocities=[p for k,p in bridge.commands if k=="manual_velocity"]
        self.assertFalse(any(abs(p["linear_x_mps"])>0 or abs(p["angular_z_radps"])>0 for p in velocities))
        self.assertFalse(any(k=="disable" for k,_ in bridge.commands))

    def test_low_score_target_qr_starts_longitudinal_search_only(self):
        control,bridge=self.search_control(.65);bridge.commands.clear()
        for index in range(11):
            t=10.7+index*.05;bridge.telemetry=replace(bridge.telemetry,timestamp=t,location_xy=(0,1),location_score=.65,location_received_at=t,detected_qr_id="00000021",detected_qr_xy=(0,1),qr_detected_at=t);control.observe(observation(t,xy=(0,1),speed=0))
        snapshot=control.snapshot();self.assertEqual(snapshot.state,"QR_LONGITUDINAL_SEARCH")
        velocities=[p for k,p in bridge.commands if k=="manual_velocity"]
        self.assertTrue(velocities);self.assertGreater(velocities[-1]["linear_x_mps"],0.0);self.assertEqual(velocities[-1]["angular_z_radps"],0.0)

    def test_identity_loss_during_score_search_stops_and_disables(self):
        control,bridge=self.search_control(.65)
        for index in range(11):
            t=10.7+index*.05;bridge.telemetry=replace(bridge.telemetry,timestamp=t,location_xy=(0,1),location_score=.65,location_received_at=t,detected_qr_id="00000021",detected_qr_xy=(0,1),qr_detected_at=t);control.observe(observation(t,xy=(0,1),speed=0))
        bridge.commands.clear();t=11.3;bridge.telemetry=replace(bridge.telemetry,timestamp=t,location_received_at=t,qr_detected_at=t)
        control.observe(observation(t,xy=(0,1),tracking="LOST",speed=0))
        self.assertEqual((control.snapshot().state,control.snapshot().last_stop_reason),("STOPPING","IDENTITY_NOT_TRUSTED"))
        self.assertEqual(bridge.commands[-2:],[('manual_velocity_stop',{}),('disable',{})])


if __name__ == "__main__":
    unittest.main()
