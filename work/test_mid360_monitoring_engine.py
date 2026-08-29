"""Behavior tests for dashboard snapshots and the deterministic demo engine."""

from pathlib import Path
import tempfile
import threading
import time
import unittest

import numpy as np

try:
    from mid360_monitoring_engine import (
        DemoMonitoringEngine,
        SnapshotStore,
        bounded_xy,
    )
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_monitoring_engine import (
            DemoMonitoringEngine,
            SnapshotStore,
            bounded_xy,
        )
    except (ImportError, ModuleNotFoundError):
        DemoMonitoringEngine = None
        SnapshotStore = None
        bounded_xy = None


PRODUCTION_CONFIG = (
    Path(__file__).resolve().parent / "config" / "mount_v2_geofence.json"
)


class SnapshotStoreTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(SnapshotStore, "mid360_monitoring_engine is not implemented")

    def test_store_owns_published_state_and_returns_copy(self):
        """Catches browser/test mutation corrupting the engine's current snapshot."""
        store = SnapshotStore()
        original = {"sequence": 1, "visual": {"points_xy": [[0.0, 0.0]]}}
        store.publish(original)
        original["visual"]["points_xy"][0][0] = 50.0
        received = store.latest()
        received["visual"]["points_xy"][0][1] = 60.0

        self.assertEqual(store.latest()["visual"]["points_xy"], [[0.0, 0.0]])

    def test_wait_returns_only_after_a_newer_sequence_is_published(self):
        """Catches WebSocket waiters spinning or returning stale state."""
        store = SnapshotStore()
        store.publish({"sequence": 3})

        def publish_new():
            time.sleep(0.03)
            store.publish({"sequence": 4})

        thread = threading.Thread(target=publish_new)
        thread.start()
        received = store.wait_for_sequence(3, timeout=0.5)
        thread.join()

        self.assertEqual(received["sequence"], 4)
        self.assertIsNone(store.wait_for_sequence(4, timeout=0.01))

    def test_bounded_xy_is_deterministic_and_enforces_limit(self):
        """Catches unbounded point payloads or random browser flicker between frames."""
        points = np.column_stack((np.arange(20), np.arange(20) * -1, np.zeros(20)))

        first = bounded_xy(points, 5)
        second = bounded_xy(points, 5)

        self.assertEqual(first, second)
        self.assertEqual(len(first), 5)
        self.assertEqual(first[0], [0.0, 0.0])
        self.assertEqual(first[-1], [19.0, -19.0])


class DemoMonitoringEngineTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(
            DemoMonitoringEngine, "mid360_monitoring_engine is not implemented"
        )

    def test_demo_uses_real_safety_states_and_bounded_visual_contract(self):
        """Catches a decorative demo that bypasses the real geofence/alarm code."""
        with tempfile.TemporaryDirectory() as directory:
            engine = DemoMonitoringEngine(
                PRODUCTION_CONFIG, events_path=Path(directory) / "events.jsonl"
            )
            inside = engine.step(0.0)
            pending = engine.step(8.0)
            alarm = engine.step(8.31)

        self.assertEqual(inside["safety"]["state"], "INSIDE")
        self.assertEqual(pending["safety"]["state"], "OUTSIDE_PENDING")
        self.assertEqual(alarm["safety"]["state"], "ALARM")
        self.assertTrue(alarm["safety"]["alarm_active"])
        self.assertLessEqual(len(alarm["visual"]["points_xy"]), 2000)
        self.assertLessEqual(len(alarm["visual"]["foreground_xy"]), 1000)
        self.assertLessEqual(len(alarm["visual"]["trajectory_xy"]), 500)
        self.assertNotIn("robot_command", alarm)
        self.assertEqual(alarm["health"]["lidar"], "DEMO")

    def test_demo_alarm_has_no_sound_side_effect_and_one_trigger_event(self):
        """Catches the web demo using AlarmManager's Windows sound default."""
        with tempfile.TemporaryDirectory() as directory:
            events = Path(directory) / "events.jsonl"
            engine = DemoMonitoringEngine(PRODUCTION_CONFIG, events_path=events)
            engine.step(8.0)
            first = engine.step(8.31)
            second = engine.step(8.60)
            lines = events.read_text(encoding="utf-8").splitlines()

        self.assertEqual(first["safety"]["alarm_id"], "alarm-000001")
        self.assertEqual(second["safety"]["alarm_id"], "alarm-000001")
        self.assertEqual(len(lines), 1)


if __name__ == "__main__":
    unittest.main()
