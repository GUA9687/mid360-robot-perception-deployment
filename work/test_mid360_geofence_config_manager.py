"""Behavior tests for previewing and atomically saving dashboard fences."""

import json
from pathlib import Path
import tempfile
import unittest

try:
    from mid360_geofence import load_geofence_config
    from mid360_geofence_config_manager import GeofenceConfigManager
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_geofence import load_geofence_config
        from work.mid360_geofence_config_manager import GeofenceConfigManager
    except (ImportError, ModuleNotFoundError):
        load_geofence_config = None
        GeofenceConfigManager = None


SOURCE_CONFIG = Path(__file__).resolve().parent / "testdata" / "mount_v2_default_geofence.json"
VALID_VERTICES = [[-2.7, -2.7], [0.7, -2.7], [0.7, 1.7], [-2.7, 1.7]]


class GeofenceConfigManagerTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(
            GeofenceConfigManager, "mid360_geofence_config_manager is not implemented"
        )
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name) / "geofence.json"
        self.path.write_bytes(SOURCE_CONFIG.read_bytes())

    def tearDown(self):
        self.temp.cleanup()

    def test_preview_returns_effective_polygon_without_modifying_file_or_active_config(self):
        """Catches drag preview silently changing the production fence."""
        activated = []
        manager = GeofenceConfigManager(self.path, on_activate=activated.append)
        original = self.path.read_bytes()
        original_version = manager.active_config.version

        preview = manager.preview(VALID_VERTICES, current_xy=(-1.0, 0.0))

        self.assertEqual(self.path.read_bytes(), original)
        self.assertEqual(manager.active_config.version, original_version)
        self.assertEqual(activated, [])
        self.assertEqual(preview["state"], "INSIDE")
        self.assertEqual(len(preview["raw_polygon"]), 4)
        self.assertEqual(len(preview["effective_polygon"]), 4)

    def test_save_creates_backup_audit_and_activates_reloaded_version(self):
        """Catches unbacked writes or in-memory activation before disk verification."""
        activated = []
        manager = GeofenceConfigManager(self.path, on_activate=activated.append)
        original = self.path.read_bytes()

        result = manager.save(VALID_VERTICES, source_ip="192.168.2.55")

        backup = Path(result["backup_path"])
        self.assertTrue(backup.is_file())
        self.assertEqual(backup.read_bytes(), original)
        self.assertTrue(result["version"].startswith("mount-v2-web-"))
        self.assertEqual(manager.active_config.version, result["version"])
        self.assertEqual(len(activated), 1)
        audit_lines = manager.audit_path.read_text(encoding="utf-8").splitlines()
        audit = json.loads(audit_lines[-1])
        self.assertEqual(audit["source_ip"], "192.168.2.55")
        self.assertEqual(audit["outcome"], "activated")
        self.assertNotEqual(audit["old_polygon_sha256"], audit["new_polygon_sha256"])

    def test_reload_failure_restores_original_file_and_does_not_activate(self):
        """Catches a valid write with failed reload leaving disk and memory divergent."""
        calls = 0

        def fail_second_load(path):
            nonlocal calls
            calls += 1
            if calls == 1:
                return load_geofence_config(path)
            raise ValueError("reload injected failure")

        activated = []
        original = self.path.read_bytes()
        manager = GeofenceConfigManager(
            self.path, loader=fail_second_load, on_activate=activated.append
        )

        with self.assertRaisesRegex(ValueError, "reload"):
            manager.save(VALID_VERTICES, source_ip="127.0.0.1")

        self.assertEqual(self.path.read_bytes(), original)
        self.assertEqual(manager.active_config.version, "mount-v2-default-v1")
        self.assertEqual(activated, [])
        audit = json.loads(manager.audit_path.read_text(encoding="utf-8").splitlines()[-1])
        self.assertEqual(audit["outcome"], "rolled_back")

    def test_invalid_self_intersection_never_creates_backup_or_audit(self):
        """Catches invalid drafts causing filesystem side effects before validation."""
        manager = GeofenceConfigManager(self.path)
        invalid = [[0, 0], [2, 2], [0, 2], [2, 0]]

        with self.assertRaisesRegex(ValueError, "invalid polygon"):
            manager.save(invalid, source_ip="127.0.0.1")

        self.assertFalse(manager.audit_path.exists())
        self.assertEqual(list(self.path.parent.glob("*.backup-*.json")), [])


if __name__ == "__main__":
    unittest.main()
