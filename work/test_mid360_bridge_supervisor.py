import dataclasses
import unittest

from work.mid360_robot_control import RobotTelemetry

try:
    from work.mid360_bridge_supervisor import (
        BridgeDisconnectReason,
        BridgeSupervisorSnapshot,
        BridgeSupervisorState,
        ReconnectBackoff,
        ReconnectSafetyGate,
    )
except (ImportError, ModuleNotFoundError):
    BridgeDisconnectReason = BridgeSupervisorSnapshot = BridgeSupervisorState = None
    ReconnectBackoff = ReconnectSafetyGate = None


def telemetry(*, connected=True, enabled=False, cmd=0.0, odom=0.0, cmd_w=0.0, odom_w=0.0, vcu=True):
    return RobotTelemetry(
        timestamp=10.0, connected=connected, location_xy=(0.0, 1.0), theta=0.0,
        location_score=0.99, location_received_at=10.0, qr_initialized=True,
        chassis_enabled=enabled, chassis_speed_mps=odom, cmd_speed_mps=cmd,
        chassis_angular_speed_radps=odom_w, cmd_angular_speed_radps=cmd_w,
        vcu_safe=vcu, move_state="finish",
    )


class BridgeSupervisorContractTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(BridgeSupervisorState, "bridge supervisor contracts are not implemented")

    def test_backoff_is_exact_capped_and_resets(self):
        value=ReconnectBackoff((.5,1.0,2.0,5.0))
        self.assertEqual([value.next_delay() for _ in range(6)],[.5,1.0,2.0,5.0,5.0,5.0])
        value.reset();self.assertEqual(value.next_delay(),.5)

    def test_reconnect_gate_requires_three_consecutive_disabled_zero_safe_samples(self):
        gate=ReconnectSafetyGate(required_samples=3,speed_limit=.01)
        self.assertFalse(gate.observe(telemetry()))
        self.assertFalse(gate.observe(telemetry()))
        self.assertTrue(gate.observe(telemetry()))
        self.assertEqual(gate.consecutive_safe_samples,3)

    def test_reconnect_gate_resets_on_every_unsafe_dimension(self):
        unsafe=[
            telemetry(enabled=True),telemetry(cmd=.011),telemetry(odom=.011),
            telemetry(cmd_w=.011),telemetry(odom_w=.011),telemetry(vcu=False),
            telemetry(connected=False),
        ]
        for sample in unsafe:
            with self.subTest(sample=sample):
                gate=ReconnectSafetyGate(3,.01);gate.observe(telemetry());gate.observe(telemetry())
                self.assertFalse(gate.observe(sample));self.assertEqual(gate.consecutive_safe_samples,0)

    def test_snapshot_is_immutable_json_safe_and_uses_exact_enum_values(self):
        snapshot=BridgeSupervisorSnapshot(
            state=BridgeSupervisorState.BACKOFF,generation=2,reconnect_count=1,
            consecutive_safe_samples=0,retry_in_s=1.5,
            last_disconnect_reason=BridgeDisconnectReason.TELEMETRY_STALE,
            last_connected_at=12.0,last_telemetry_age_s=.8,
        )
        self.assertTrue(dataclasses.is_dataclass(snapshot))
        with self.assertRaises(dataclasses.FrozenInstanceError):snapshot.generation=3
        self.assertEqual(snapshot.to_dict(),{
            "state":"BACKOFF","generation":2,"reconnect_count":1,
            "consecutive_safe_samples":0,"retry_in_s":1.5,
            "last_disconnect_reason":"TELEMETRY_STALE","last_connected_at":12.0,
            "last_telemetry_age_s":.8,
        })

    def test_snapshot_and_policy_reject_invalid_values(self):
        with self.assertRaises(ValueError):ReconnectBackoff((.5,1.0,3.0,5.0))
        with self.assertRaises(ValueError):ReconnectSafetyGate(0,.01)
        with self.assertRaises(ValueError):ReconnectSafetyGate(3,-.01)
        with self.assertRaises(ValueError):BridgeSupervisorSnapshot(
            BridgeSupervisorState.ONLINE,-1,0,0,0.0,None,None,None,
        )
        with self.assertRaises(ValueError):BridgeSupervisorSnapshot(
            BridgeSupervisorState.ONLINE,1,0,0,float("nan"),None,None,None,
        )


if __name__ == "__main__":
    unittest.main()
