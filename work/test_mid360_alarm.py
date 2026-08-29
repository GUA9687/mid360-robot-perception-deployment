"""Behavior tests for alarm acknowledgement, mute, sound, and event logging."""

import json
import unittest

try:
    from mid360_alarm import AlarmManager
    from mid360_geofence import SafetySnapshot, SafetyState
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_alarm import AlarmManager
        from work.mid360_geofence import SafetySnapshot, SafetyState
    except (ImportError, ModuleNotFoundError):
        AlarmManager = None
        SafetySnapshot = None
        SafetyState = None


def snapshot(timestamp, state, alarm_active):
    return SafetySnapshot(
        timestamp=timestamp,
        state=state,
        training_xy=(0.5, 0.0),
        signed_clearance_m=-0.35 if alarm_active else 0.4,
        nearest_boundary_xy=(0.15, 0.0),
        alarm_active=alarm_active,
        config_version="test-v1",
    )


class AlarmManagerTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(AlarmManager, "mid360_alarm is not implemented")

    def test_ack_and_mute_do_not_change_geometric_alarm_state(self):
        """Catches operator actions incorrectly clearing an active geometric alarm."""
        events = []
        sounds = []
        manager = AlarmManager(event_writer=events.append, sound_player=sounds.append)
        alarm = manager.consume(snapshot(1.0, SafetyState.ALARM, True))

        manager.acknowledge(alarm.alarm_id, timestamp=1.1)
        manager.set_muted(True, timestamp=1.2)
        current = manager.current

        self.assertEqual(current.safety_state, "ALARM")
        self.assertTrue(current.alarm_active)
        self.assertTrue(current.acknowledged)
        self.assertTrue(current.muted)
        self.assertEqual([event["event"] for event in events], ["triggered", "acknowledged", "muted"])

    def test_sound_occurs_once_per_alarm_transition_and_not_while_muted(self):
        """Catches a 10 Hz alarm producing repeated sounds or muted alarms sounding."""
        sounds = []
        manager = AlarmManager(event_writer=lambda event: None, sound_player=sounds.append)

        first = manager.consume(snapshot(1.0, SafetyState.ALARM, True))
        manager.consume(snapshot(1.1, SafetyState.ALARM, True))
        manager.consume(snapshot(2.2, SafetyState.INSIDE, False))
        manager.set_muted(True, timestamp=2.3)
        second = manager.consume(snapshot(3.0, SafetyState.ALARM, True))

        self.assertNotEqual(first.alarm_id, second.alarm_id)
        self.assertEqual(sounds, [first.alarm_id])

    def test_recovery_event_and_json_snapshot_are_stable(self):
        """Catches missing recovery history or non-JSON web state."""
        events = []
        manager = AlarmManager(event_writer=events.append, sound_player=lambda alarm_id: None)
        alarm = manager.consume(snapshot(1.0, SafetyState.ALARM, True))
        recovered = manager.consume(snapshot(2.0, SafetyState.INSIDE, False))

        encoded = json.dumps(recovered.as_dict(), sort_keys=True)

        self.assertEqual([event["event"] for event in events], ["triggered", "recovered"])
        self.assertIn(alarm.alarm_id, encoded)
        self.assertIn('"safety_state": "INSIDE"', encoded)

    def test_log_writer_failure_is_diagnostic_not_geometry_mutation(self):
        """Catches event I/O failure suppressing the actual alarm state."""
        def fail(_event):
            raise OSError("disk full")

        manager = AlarmManager(event_writer=fail, sound_player=lambda alarm_id: None)
        current = manager.consume(snapshot(1.0, SafetyState.ALARM, True))

        self.assertTrue(current.alarm_active)
        self.assertEqual(current.safety_state, "ALARM")
        self.assertFalse(current.event_log_healthy)
        self.assertIn("disk full", current.event_log_error)


if __name__ == "__main__":
    unittest.main()
