"""Integration tests for the dashboard HTTP and WebSocket boundary."""

import json
from pathlib import Path
import tempfile
import unittest
import warnings

from starlette.exceptions import StarletteDeprecationWarning

warnings.filterwarnings("ignore", category=StarletteDeprecationWarning)
from fastapi.testclient import TestClient

try:
    from mid360_monitoring_engine import SnapshotStore
    from mid360_web_api import create_app
    from mid360_geofence_config_manager import GeofenceConfigManager
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_monitoring_engine import SnapshotStore
        from work.mid360_web_api import create_app
        from work.mid360_geofence_config_manager import GeofenceConfigManager
    except (ImportError, ModuleNotFoundError):
        SnapshotStore = None
        create_app = None
        GeofenceConfigManager = None


def snapshot(sequence, state="INSIDE"):
    return {
        "schema": "mid360-monitor-snapshot-v1",
        "sequence": sequence,
        "timestamp": float(sequence),
        "source": "test",
        "site_map_version": "site-test-v1",
        "health": {"lidar": "DEMO"},
        "tracking": {"state": "TRACKING"},
        "safety": {"state": state, "alarm_active": False, "alarm_id": None},
        "geofence": {"version": "test-v1", "raw_polygon": [], "effective_polygon": []},
        "visual": {"points_xy": [], "foreground_xy": [], "trajectory_xy": []},
    }


class StaticEngine:
    source = "test"

    def __init__(self, events_path):
        self.events_path = Path(events_path)
        self.store = SnapshotStore()
        self.site_map = {
            "schema": "mid360-static-site-map-v1",
            "version": "site-test-v1",
            "frame": "training_map",
            "resolution_m": 0.1,
            "cells": [{"xy": [0.05, 0.05], "class": "HIGH"}],
            "sensor": {"display_name": "雷达", "training_xy": [1.5, -1.0]},
        }
        self.site_map_version = self.site_map["version"]
        self.store.publish(snapshot(7))
        self.started = 0
        self.stopped = 0

    def start(self):
        self.started += 1
        return self

    def stop(self):
        self.stopped += 1


class FakeRobotControl:
    def __init__(self): self.calls=[]
    def snapshot(self): return type("S",(),{"to_dict":lambda _self:{"connection":"ONLINE","state":"READY"}})()
    def request_goto(self, code_id, *, now):
        self.calls.append(("goto",code_id)); return type("R",(),{"accepted":True,"error":None})()
    def request_stop(self, reason, *, now):
        self.calls.append(("stop",getattr(reason,"value",str(reason)))); return type("R",(),{"accepted":True,"error":None})()
    def request_enable(self, *, now):
        self.calls.append(("enable",)); return type("R",(),{"accepted":True,"error":None})()


class WebApiTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(create_app, "mid360_web_api is not implemented")
        self.temp = tempfile.TemporaryDirectory()
        root = Path(self.temp.name)
        self.web = root / "web"
        self.web.mkdir()
        (self.web / "index.html").write_text("<html>dashboard</html>", encoding="utf-8")
        (self.web / "app.js").write_text("console.log('dashboard')", encoding="utf-8")
        (self.web / "styles.css").write_text("body{}", encoding="utf-8")
        self.events = root / "events.jsonl"
        self.engine = StaticEngine(self.events)
        self.app = create_app(self.engine, self.web)

    def tearDown(self):
        self.temp.cleanup()

    def test_state_health_static_assets_and_no_robot_routes(self):
        """Catches missing core routes or accidental robot-control exposure."""
        with TestClient(self.app) as client:
            state = client.get("/api/state")
            health = client.get("/api/health")
            index = client.get("/")
            script = client.get("/static/app.js")

        self.assertEqual(state.status_code, 200)
        self.assertEqual(state.json()["sequence"], 7)
        self.assertEqual(health.json()["source"], "test")
        self.assertIsNone(health.json()["last_error"])
        self.assertEqual(index.text, "<html>dashboard</html>")
        self.assertIn("dashboard", script.text)
        self.assertIn("no-store", index.headers.get("cache-control", ""))
        self.assertIn("no-store", script.headers.get("cache-control", ""))
        self.assertEqual((self.engine.started, self.engine.stopped), (1, 1))

    def test_qr_points_and_robot_routes_use_id_only_coordinator(self):
        control=FakeRobotControl(); app=create_app(self.engine,self.web,robot_control=control)
        with TestClient(app) as client:
            qrs=client.get("/api/qr-points")
            goto=client.post("/api/robot/goto",json={"code_id":"00000013"})
            stop=client.post("/api/robot/stop",json={"reason":"MANUAL"})
            enable=client.post("/api/robot/enable")
            coords=client.post("/api/robot/goto",json={"x":0,"y":0,"yaw":0})
            unknown=client.post("/api/robot/goto",json={"code_id":"00009999"})
        self.assertEqual(qrs.json()["targets"][0]["code_id"],"00000013")
        self.assertEqual((goto.status_code,stop.status_code,enable.status_code),(202,202,202))
        self.assertIn(coords.status_code,(400,422)); self.assertEqual(unknown.status_code,400)
        self.assertEqual(control.calls,[("goto","00000013"),("stop","MANUAL"),("enable",)])

    def test_robot_routes_return_503_without_control_coordinator(self):
        with TestClient(self.app) as client:
            response=client.post("/api/robot/goto",json={"code_id":"00000013"})
        self.assertEqual(response.status_code,503)

    def test_websocket_sends_current_snapshot_then_newest_sequence(self):
        """Catches clients starting blank or receiving a stale queued snapshot."""
        with TestClient(self.app) as client:
            with client.websocket_connect("/ws/monitor") as websocket:
                first = websocket.receive_json()
                self.engine.store.publish(snapshot(8, state="NEAR_BOUNDARY"))
                second = websocket.receive_json()

        self.assertEqual(first["sequence"], 7)
        self.assertEqual(second["sequence"], 8)
        self.assertEqual(second["safety"]["state"], "NEAR_BOUNDARY")

    def test_site_map_api_returns_cached_cells_separately_from_state(self):
        """Catches 10 Hz WebSocket snapshots repeating an unchanged static map."""
        with TestClient(self.app) as client:
            site_map = client.get("/api/site-map")
            state_response = client.get("/api/state")

        self.assertEqual(site_map.status_code, 200)
        self.assertEqual(site_map.json()["schema"], "mid360-static-site-map-v1")
        self.assertEqual(site_map.json()["cells"], [{"xy": [0.05, 0.05], "class": "HIGH"}])
        self.assertNotIn("site_map", state_response.json())
        self.assertNotIn("cells", state_response.json())

    def test_events_returns_bounded_valid_tail_without_crashing_on_bad_line(self):
        """Catches one partial JSONL line breaking the whole dashboard API."""
        lines = [
            json.dumps({"event": "triggered", "alarm_id": "alarm-1"}),
            "partial-json",
            json.dumps({"event": "recovered", "alarm_id": "alarm-1"}),
        ]
        self.events.write_text("\n".join(lines) + "\n", encoding="utf-8")

        with TestClient(self.app) as client:
            response = client.get("/api/events?limit=1")

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.json()["events"], [{"event": "recovered", "alarm_id": "alarm-1"}])
        self.assertEqual(response.json()["invalid_lines"], 1)

    def test_geofence_preview_and_save_routes_use_manager_and_client_ip(self):
        """Catches API edits bypassing validation, backup, or source-IP audit."""
        config_path = Path(self.temp.name) / "geofence.json"
        source = Path(__file__).resolve().parent / "testdata" / "mount_v2_default_geofence.json"
        config_path.write_bytes(source.read_bytes())
        manager = GeofenceConfigManager(config_path)
        app = create_app(self.engine, self.web, config_manager=manager)
        vertices = [[-2.7, -2.7], [0.7, -2.7], [0.7, 1.7], [-2.7, 1.7]]

        with TestClient(app) as client:
            before = client.get("/api/geofence").json()
            preview = client.post(
                "/api/geofence/preview", json={"polygon_vertices": vertices}
            )
            saved = client.put(
                "/api/geofence", json={"polygon_vertices": vertices}
            )
            after = client.get("/api/geofence").json()

        self.assertEqual(before["version"], "mount-v2-default-v1")
        self.assertEqual(preview.status_code, 200)
        self.assertEqual(preview.json()["state"], "TRACK_UNCERTAIN")
        self.assertEqual(saved.status_code, 200)
        self.assertEqual(after["version"], saved.json()["version"])
        audit = json.loads(manager.audit_path.read_text(encoding="utf-8").splitlines()[-1])
        self.assertEqual(audit["source_ip"], "testclient")


if __name__ == "__main__":
    unittest.main()
