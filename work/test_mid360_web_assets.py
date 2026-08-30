"""Served-page tests for the dashboard's user-visible interaction regions."""

from html.parser import HTMLParser
from pathlib import Path
import tempfile
import unittest
import warnings

from starlette.exceptions import StarletteDeprecationWarning

warnings.filterwarnings("ignore", category=StarletteDeprecationWarning)
from fastapi.testclient import TestClient

try:
    from mid360_monitoring_engine import DemoMonitoringEngine
    from mid360_web_api import create_app
except ModuleNotFoundError:
    from work.mid360_monitoring_engine import DemoMonitoringEngine
    from work.mid360_web_api import create_app


WORK = Path(__file__).resolve().parent


class RegionParser(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids = set()
        self.buttons = set()
        self.headings = []
        self._heading = False

    def handle_starttag(self, tag, attrs):
        attributes = dict(attrs)
        if "id" in attributes:
            self.ids.add(attributes["id"])
        if tag == "button" and "id" in attributes:
            self.buttons.add(attributes["id"])
        if tag in ("h1", "h2", "h3"):
            self._heading = True

    def handle_endtag(self, tag):
        if tag in ("h1", "h2", "h3"):
            self._heading = False

    def handle_data(self, data):
        if self._heading and data.strip():
            self.headings.append(data.strip())


class WebAssetTests(unittest.TestCase):
    def test_served_dashboard_exposes_map_status_editor_and_alarm_regions(self):
        """Catches shipping the placeholder page instead of an operable dashboard."""
        with tempfile.TemporaryDirectory() as directory:
            engine = DemoMonitoringEngine(
                WORK / "config" / "mount_v2_geofence.json",
                Path(directory) / "events.jsonl",
            )
            app = create_app(engine, WORK / "web")
            with TestClient(app) as client:
                page = client.get("/")
                script = client.get("/static/app.js")
                styles = client.get("/static/styles.css")

        parser = RegionParser()
        parser.feed(page.text)
        required = {
            "mapCanvas",
            "statusRail",
            "fenceEditor",
            "alarmNotice",
            "connectionState",
            "saveFence",
            "discardFence",
        }
        self.assertEqual(page.status_code, 200)
        self.assertTrue(required <= parser.ids)
        self.assertEqual(script.status_code, 200)
        self.assertGreater(len(script.content), 2000)
        self.assertEqual(styles.status_code, 200)
        self.assertGreater(len(styles.content), 2000)

    def test_application_exposes_only_approved_robot_routes_and_controls(self):
        """Catches arbitrary motion routes or missing explicit control actions."""
        with tempfile.TemporaryDirectory() as directory:
            engine = DemoMonitoringEngine(
                WORK / "config" / "mount_v2_geofence.json",
                Path(directory) / "events.jsonl",
            )
            app = create_app(engine, WORK / "web")
            paths = {route.path for route in app.routes}
            parser = RegionParser()
            parser.feed((WORK / "web" / "index.html").read_text(encoding="utf-8"))

        robot_paths={path for path in paths if path.startswith("/api/robot/")}
        self.assertEqual(robot_paths,{"/api/robot/status","/api/robot/goto","/api/robot/stop","/api/robot/enable"})
        self.assertIn("/api/qr-points",paths)
        self.assertNotIn("/api/alarm/acknowledge", paths)
        self.assertNotIn("/api/alarm/mute", paths)
        self.assertTrue({"emergencyStop", "gotoRobot", "enableRobot"} <= parser.buttons)
        self.assertFalse({"ackAlarm", "muteAlarm"} & parser.buttons)

    def test_page_has_qr_selection_status_and_id_only_script_contract(self):
        page=(WORK/"web"/"index.html").read_text(encoding="utf-8")
        script=(WORK/"web"/"app.js").read_text(encoding="utf-8")
        parser=RegionParser(); parser.feed(page)
        self.assertTrue({"qrTargetSelect","robotControlState","localizationSource","activeTarget","controlMessage"} <= parser.ids)
        self.assertIn('/api/qr-points',script)
        self.assertIn('/api/robot/goto',script)
        self.assertIn('code_id',script)
        self.assertNotIn('JSON.stringify({x:',script)
        self.assertTrue({"internalX","internalY","internalYaw","locationScore","locationAge","qrFresh","identityAnchor","identityReason","searchStage"}<=parser.ids)
        self.assertTrue({"bridgeSupervisorState","bridgeGeneration","bridgeReconnectCount","bridgeRetryIn","bridgeLastDisconnect"}<=parser.ids)
        for value in ("bridgeSupervisorState","bridgeGeneration","bridgeReconnectCount","bridgeRetryIn","bridgeLastDisconnect"):
            self.assertIn(value,script)
        self.assertIn('$("gotoRobot").disabled=!state.selectedQrId||!c.can_goto',script)

    def test_final_align_state_is_presented_as_qr_confirmation(self):
        script=(WORK/"web"/"app.js").read_text(encoding="utf-8")
        self.assertIn('FINAL_ALIGN:"二维码确认"',script)
        self.assertIn('controlStateLabel(c.state||"DISCONNECTED")',script)

    def test_served_page_names_robot_in_ui_and_exposes_radar_readout_only(self):
        """Catches changing the tracking contract instead of only the requested UI labels."""
        with tempfile.TemporaryDirectory() as directory:
            engine = DemoMonitoringEngine(
                WORK / "config" / "mount_v2_geofence.json",
                Path(directory) / "events.jsonl",
            )
            app = create_app(engine, WORK / "web")
            with TestClient(app) as client:
                page = client.get("/")
                with client.websocket_connect("/ws/monitor") as websocket:
                    snapshot = websocket.receive_json()

        parser = RegionParser()
        parser.feed(page.text)
        self.assertIn("机器人", parser.headings)
        self.assertNotIn("实时读数", parser.headings)
        self.assertTrue({"radarX", "radarY"} <= parser.ids)
        self.assertNotIn("display_name", snapshot["tracking"])


if __name__ == "__main__":
    unittest.main()
