"""Behavior tests for dashboard snapshots and the deterministic demo engine."""

from pathlib import Path
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace

import numpy as np

try:
    from mid360_identity_association import RobotLocationPrior
except ModuleNotFoundError:
    from work.mid360_identity_association import RobotLocationPrior

try:
    from mid360_robot_reference_calibration import RobotReferenceCalibration
except ModuleNotFoundError:
    from work.mid360_robot_reference_calibration import RobotReferenceCalibration

try:
    from mid360_monitoring_engine import (
        DemoMonitoringEngine,
        LiveMonitoringEngine,
        SnapshotStore,
        bounded_xy,
    )
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_monitoring_engine import (
            DemoMonitoringEngine,
            LiveMonitoringEngine,
            SnapshotStore,
            bounded_xy,
        )
    except (ImportError, ModuleNotFoundError):
        DemoMonitoringEngine = None
        LiveMonitoringEngine = None
        SnapshotStore = None
        bounded_xy = None


TEST_CONFIG = (
    Path(__file__).resolve().parent / "testdata" / "mount_v2_default_geofence.json"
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
                TEST_CONFIG, events_path=Path(directory) / "events.jsonl"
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
        self.assertEqual(alarm["site_map_version"], engine.site_map["version"])
        self.assertNotIn("site_map", alarm)
        self.assertNotIn("display_name", alarm["tracking"])
        self.assertEqual(engine.site_map["schema"], "mid360-static-site-map-v1")
        self.assertGreater(len(engine.site_map["cells"]), 0)

    def test_demo_alarm_has_no_sound_side_effect_and_one_trigger_event(self):
        """Catches the web demo using AlarmManager's Windows sound default."""
        with tempfile.TemporaryDirectory() as directory:
            events = Path(directory) / "events.jsonl"
            engine = DemoMonitoringEngine(TEST_CONFIG, events_path=events)
            engine.step(8.0)
            first = engine.step(8.31)
            second = engine.step(8.60)
            lines = events.read_text(encoding="utf-8").splitlines()

        self.assertEqual(first["safety"]["alarm_id"], "alarm-000001")
        self.assertEqual(second["safety"]["alarm_id"], "alarm-000001")
        self.assertEqual(len(lines), 1)

    def test_demo_alarm_id_continues_after_existing_event_log(self):
        """Catches a server restart reusing an alarm ID already suppressed by browsers."""
        with tempfile.TemporaryDirectory() as directory:
            events = Path(directory) / "events.jsonl"
            events.write_text(
                '{"event":"triggered","alarm_id":"alarm-000005"}\n',
                encoding="utf-8",
            )
            engine = DemoMonitoringEngine(TEST_CONFIG, events_path=events)
            engine.step(8.0)
            alarm = engine.step(8.31)

        self.assertEqual(alarm["safety"]["alarm_id"], "alarm-000006")


class LiveMonitoringEngineTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(LiveMonitoringEngine, "LiveMonitoringEngine is not implemented")

    @staticmethod
    def robot_points(center_x=0.0, center_y=0.0, count=40):
        x = np.linspace(center_x - 0.15, center_x + 0.15, count)
        y = center_y + np.tile([-0.12, 0.12], count // 2)
        z = np.linspace(0.2, 1.3, count)
        return np.column_stack((x, y, z))

    def test_live_engine_auto_seeds_from_fresh_prior_then_tracks_real_candidates(self):
        """Catches live web startup requiring a manually copied lidar seed."""
        with tempfile.TemporaryDirectory() as directory:
            engine = LiveMonitoringEngine.for_observation_tests(
                TEST_CONFIG,
                events_path=Path(directory) / "events.jsonl",
                rotation_training_from_ground=np.eye(2),
                translation_training_from_ground=np.zeros(2),
            )
            points = self.robot_points()
            first = engine.process_observation(
                10.0, points, points, RobotLocationPrior((0.0, 0.0), 10.0, 0.99)
            )
            second = engine.process_observation(
                10.1, points, points, RobotLocationPrior((0.0, 0.0), 10.1, 0.99)
            )

        self.assertEqual(first["tracking"]["state"], "UNINITIALIZED")
        self.assertEqual(second["tracking"]["state"], "TRACKING")
        self.assertEqual(second["health"]["robot_prior"], "FRESH")
        self.assertEqual(second["tracking"]["identity_anchor_level"],"PRIOR_STRONG")
        self.assertEqual(second["tracking"]["candidate_count"],1)
        self.assertTrue(np.allclose(second["tracking"]["training_xy"], [0.0, 0.0], atol=0.08))
        self.assertLessEqual(len(second["visual"]["foreground_xy"]), 1000)
        self.assertEqual(second["site_map_version"], engine.site_map["version"])
        self.assertNotIn("site_map", second)
        self.assertNotIn("display_name", second["tracking"])

    def test_live_engine_without_prior_publishes_uncertain_instead_of_guessing_identity(self):
        """Catches arbitrary foreground auto-initializing without the approved weak prior."""
        with tempfile.TemporaryDirectory() as directory:
            engine = LiveMonitoringEngine.for_observation_tests(
                TEST_CONFIG,
                events_path=Path(directory) / "events.jsonl",
                rotation_training_from_ground=np.eye(2),
                translation_training_from_ground=np.zeros(2),
            )
            snapshot = engine.process_observation(
                5.0, self.robot_points(), self.robot_points(), prior=None
            )

        self.assertEqual(snapshot["tracking"]["state"], "UNINITIALIZED")
        self.assertEqual(snapshot["safety"]["state"], "TRACK_UNCERTAIN")
        self.assertEqual(snapshot["tracking"]["identity_anchor_level"],"NONE")
        self.assertIsNone(snapshot["tracking"]["training_xy"])

    @staticmethod
    def reference_calibration():
        return RobotReferenceCalibration(
            version="test-reference-v1",
            rotation_rows=((1.0, 0.0), (0.0, 1.0)),
            translation_m=(0.0, 0.0),
            body_centroid_offset_m=(0.10, 0.0),
            fit={},
        )

    def test_live_engine_uses_calibrated_base_for_tracking_safety_and_control(self):
        class Bridge:
            def latest_telemetry(self):
                return SimpleNamespace(detected_qr_id=None, qr_detected_at=None)

        class Control:
            bridge = Bridge()
            observations = []

            def observe(self, value):
                self.observations.append(value)

            def snapshot(self):
                return SimpleNamespace(to_dict=lambda: {})

        with tempfile.TemporaryDirectory() as directory:
            control = Control()
            engine = LiveMonitoringEngine.for_observation_tests(
                TEST_CONFIG,
                Path(directory) / "events.jsonl",
                np.eye(2),
                np.zeros(2),
                robot_reference_calibration=self.reference_calibration(),
                robot_control=control,
            )
            points = self.robot_points()
            prior = RobotLocationPrior((0.0, 0.0), 10.0, 0.99, theta=0.0)
            engine.process_observation(10.0, points, points, prior)
            prior = RobotLocationPrior((0.0, 0.0), 10.1, 0.99, theta=0.0)
            snapshot = engine.process_observation(10.1, points, points, prior)

        self.assertTrue(np.allclose(snapshot["tracking"]["raw_centroid_training_xy"], [0.0, 0.0], atol=0.02))
        self.assertTrue(np.allclose(snapshot["tracking"]["training_xy"], [-0.10, 0.0], atol=0.02))
        self.assertEqual(snapshot["tracking"]["reference_mode"], "CALIBRATED_BASE")
        self.assertEqual(snapshot["tracking"]["reference_calibration_version"], "test-reference-v1")
        self.assertTrue(np.allclose(control.observations[-1].training_xy, [-0.10, 0.0], atol=0.02))
        self.assertNotEqual(snapshot["safety"]["state"], "TRACK_UNCERTAIN")

    def test_configured_calibration_with_missing_yaw_never_claims_base_position(self):
        with tempfile.TemporaryDirectory() as directory:
            engine = LiveMonitoringEngine.for_observation_tests(
                TEST_CONFIG,
                Path(directory) / "events.jsonl",
                np.eye(2),
                np.zeros(2),
                robot_reference_calibration=self.reference_calibration(),
            )
            points = self.robot_points()
            engine.process_observation(
                10.0, points, points, RobotLocationPrior((0.0, 0.0), 10.0, 0.99)
            )
            snapshot = engine.process_observation(
                10.1, points, points, RobotLocationPrior((0.0, 0.0), 10.1, 0.99)
            )

        self.assertIsNotNone(snapshot["tracking"]["raw_centroid_training_xy"])
        self.assertIsNone(snapshot["tracking"]["training_xy"])
        self.assertEqual(snapshot["tracking"]["reference_mode"], "YAW_UNAVAILABLE")
        self.assertEqual(snapshot["safety"]["state"], "TRACK_UNCERTAIN")

    def test_calibration_falls_back_to_fresh_owned_bridge_yaw(self):
        class Bridge:
            def latest_telemetry(self):return SimpleNamespace(detected_qr_id=None,qr_detected_at=None,theta=0.0,location_received_at=10.1)
        class Control:
            bridge=Bridge()
            def observe(self,_value):pass
            def snapshot(self):return SimpleNamespace(to_dict=lambda:{})
        with tempfile.TemporaryDirectory() as directory:
            engine=LiveMonitoringEngine.for_observation_tests(TEST_CONFIG,Path(directory)/"events.jsonl",np.eye(2),np.zeros(2),robot_reference_calibration=self.reference_calibration(),robot_control=Control())
            points=self.robot_points();engine.process_observation(10.0,points,points,RobotLocationPrior((0,0),10.0,.99))
            snapshot=engine.process_observation(10.1,points,points,RobotLocationPrior((0,0),10.1,.99))

        self.assertEqual(snapshot["tracking"]["reference_mode"],"CALIBRATED_BASE")
        self.assertTrue(np.allclose(snapshot["tracking"]["training_xy"],[-.10,0.0],atol=.02))

    def test_qr_five_milliseconds_after_lidar_frame_still_forms_strong_anchor(self):
        class Bridge:
            def latest_telemetry(self):return type("T",(),{"detected_qr_id":"00000021","qr_detected_at":10.005})()
        class Control:
            bridge=Bridge()
            def observe(self,_value):return None
            def snapshot(self):return type("S",(),{"to_dict":lambda _self:{}})()
        with tempfile.TemporaryDirectory() as directory:
            engine=LiveMonitoringEngine.for_observation_tests(TEST_CONFIG,Path(directory)/"events.jsonl",np.eye(2),np.zeros(2));engine.robot_control=Control();points=self.robot_points();snapshot=engine.process_observation(10.0,points,points,RobotLocationPrior((0,0),10.0,.99))
        self.assertEqual(snapshot["tracking"]["identity_anchor_level"],"QR_STRONG")


if __name__ == "__main__":
    unittest.main()
