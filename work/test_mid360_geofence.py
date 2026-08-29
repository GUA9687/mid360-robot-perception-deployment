"""Behavior tests for virtual-fence geometry and timestamp hysteresis."""

import json
from pathlib import Path
import tempfile
import unittest

try:
    from mid360_geofence import (
        GeofenceConfig,
        GeofenceMonitor,
        SafetyState,
        load_geofence_config,
    )
    from mid360_robot_tracking import TrackState
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_geofence import (
            GeofenceConfig,
            GeofenceMonitor,
            SafetyState,
            load_geofence_config,
        )
        from work.mid360_robot_tracking import TrackState
    except (ImportError, ModuleNotFoundError):
        GeofenceConfig = None
        GeofenceMonitor = None
        SafetyState = None
        load_geofence_config = None
        TrackState = None


class GeofenceTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(GeofenceMonitor, "mid360_geofence is not implemented")

    @staticmethod
    def config(vertices=None):
        return GeofenceConfig(
            version="mount-v2-default-v1",
            polygon_vertices=(
                vertices
                or ((-2.65, -2.65), (0.65, -2.65), (0.65, 1.65), (-2.65, 1.65))
            ),
            robot_radius_m=0.35,
            calibration_margin_m=0.15,
            warning_distance_m=0.20,
            alarm_delay_s=0.30,
            recovery_delay_s=1.00,
        )

    def test_robot_envelope_and_calibration_margin_make_outer_qr_near_boundary(self):
        """Catches checking only the robot center against the raw polygon."""
        snapshot = GeofenceMonitor(self.config()).update(
            0.0, (-2.0, -2.0), TrackState.TRACKING
        )

        self.assertEqual(snapshot.state, SafetyState.NEAR_BOUNDARY)
        self.assertAlmostEqual(snapshot.signed_clearance_m, 0.15, delta=1e-9)
        self.assertFalse(snapshot.alarm_active)

    def test_alarm_requires_300ms_and_recovery_requires_one_second(self):
        """Catches single-frame alarms or immediate alarm clearing."""
        monitor = GeofenceMonitor(self.config())

        self.assertEqual(
            monitor.update(0.00, (1.0, 0.0), TrackState.TRACKING).state,
            SafetyState.OUTSIDE_PENDING,
        )
        self.assertEqual(
            monitor.update(0.29, (1.0, 0.0), TrackState.TRACKING).state,
            SafetyState.OUTSIDE_PENDING,
        )
        self.assertEqual(
            monitor.update(0.30, (1.0, 0.0), TrackState.TRACKING).state,
            SafetyState.ALARM,
        )
        self.assertEqual(
            monitor.update(0.31, (-1.0, 0.0), TrackState.TRACKING).state,
            SafetyState.ALARM,
        )
        self.assertEqual(
            monitor.update(1.30, (-1.0, 0.0), TrackState.TRACKING).state,
            SafetyState.ALARM,
        )
        recovered = monitor.update(1.31, (-1.0, 0.0), TrackState.TRACKING)
        self.assertEqual(recovered.state, SafetyState.INSIDE)
        self.assertFalse(recovered.alarm_active)

    def test_uncertain_track_neither_asserts_geometry_nor_clears_existing_alarm(self):
        """Catches LOST/uncertain tracking becoming a false inside or outside claim."""
        monitor = GeofenceMonitor(self.config())
        monitor.update(0.0, (1.0, 0.0), TrackState.TRACKING)
        monitor.update(0.3, (1.0, 0.0), TrackState.TRACKING)

        snapshot = monitor.update(0.4, None, TrackState.IDENTITY_UNCERTAIN)

        self.assertEqual(snapshot.state, SafetyState.TRACK_UNCERTAIN)
        self.assertTrue(snapshot.alarm_active)
        self.assertIsNone(snapshot.signed_clearance_m)

    def test_boundary_is_covered_and_concave_polygon_is_supported(self):
        """Catches boundary points being outside or valid concave fences being rejected."""
        vertices = ((0, 0), (4, 0), (4, 4), (2, 2), (0, 4))
        config = GeofenceConfig(
            version="concave-v1",
            polygon_vertices=vertices,
            robot_radius_m=0.0,
            calibration_margin_m=0.0,
            warning_distance_m=0.2,
            alarm_delay_s=0.3,
            recovery_delay_s=1.0,
        )
        monitor = GeofenceMonitor(config)

        boundary = monitor.update(0.0, (0.0, 2.0), TrackState.TRACKING)
        interior = monitor.update(0.1, (1.0, 1.0), TrackState.TRACKING)

        self.assertEqual(boundary.state, SafetyState.NEAR_BOUNDARY)
        self.assertEqual(interior.state, SafetyState.INSIDE)

    def test_self_intersection_and_empty_effective_polygon_are_rejected(self):
        """Catches unsafe fence configurations being accepted at runtime."""
        with self.assertRaisesRegex(ValueError, "invalid polygon"):
            self.config(((0, 0), (2, 2), (0, 2), (2, 0)))
        with self.assertRaisesRegex(ValueError, "effective polygon"):
            GeofenceConfig(
                version="too-small",
                polygon_vertices=((0, 0), (0.5, 0), (0.5, 0.5), (0, 0.5)),
                robot_radius_m=0.35,
                calibration_margin_m=0.15,
                warning_distance_m=0.2,
                alarm_delay_s=0.3,
                recovery_delay_s=1.0,
            )

    def test_json_loader_rejects_schema_drift_and_preserves_version(self):
        """Catches malformed or versionless UI fence files replacing the last valid config."""
        payload = {
            "schema": "mid360-geofence-v1",
            "version": "operator-edit-7",
            "polygon_vertices": [[-1, -1], [1, -1], [1, 1], [-1, 1]],
            "robot_radius_m": 0.1,
            "calibration_margin_m": 0.1,
            "warning_distance_m": 0.2,
            "alarm_delay_s": 0.3,
            "recovery_delay_s": 1.0,
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "fence.json"
            path.write_text(json.dumps(payload), encoding="utf-8")
            loaded = load_geofence_config(path)
            self.assertEqual(loaded.version, "operator-edit-7")
            payload["schema"] = "wrong"
            path.write_text(json.dumps(payload), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "schema"):
                load_geofence_config(path)


if __name__ == "__main__":
    unittest.main()
