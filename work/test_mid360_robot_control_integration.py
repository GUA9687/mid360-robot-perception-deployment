from pathlib import Path
import tempfile
import unittest

from work.mid360_monitoring_engine import DemoMonitoringEngine


CONFIG=Path(__file__).resolve().parent/"testdata"/"mount_v2_default_geofence.json"


class FakeControl:
    def __init__(self): self.stop_reasons=[]; self.observations=[]
    def observe(self, value): self.observations.append(value)
    def request_stop(self, reason, *, now):
        value=getattr(reason,"value",str(reason))
        if value not in self.stop_reasons: self.stop_reasons.append(value)
    def snapshot(self):
        return type("S",(),{"to_dict":lambda _self:{"connection":"DEMO","state":"READY","can_goto":True,"can_stop":True,"can_enable":False}})()


class MonitoringControlIntegrationTests(unittest.TestCase):
    def test_demo_snapshot_adds_control_contract_without_tracking_schema_change(self):
        with tempfile.TemporaryDirectory() as directory:
            engine=DemoMonitoringEngine(CONFIG,Path(directory)/"events.jsonl",robot_control=FakeControl())
            snapshot=engine.step(0.0)
        self.assertEqual(snapshot["robot_control"]["connection"],"DEMO")
        self.assertNotIn("display_name",snapshot["tracking"])

    def test_sustained_alarm_requests_unified_stop_once(self):
        control=FakeControl()
        with tempfile.TemporaryDirectory() as directory:
            engine=DemoMonitoringEngine(CONFIG,Path(directory)/"events.jsonl",robot_control=control)
            engine.step(8.0); engine.step(8.31); engine.step(8.60)
        self.assertEqual(control.stop_reasons,["GEOFENCE_ALARM"])
        self.assertEqual(control.observations[-1].safety_state,"ALARM")

    def test_demo_start_with_injected_control_never_requires_bridge(self):
        with tempfile.TemporaryDirectory() as directory:
            engine=DemoMonitoringEngine(CONFIG,Path(directory)/"events.jsonl",update_hz=20,robot_control=FakeControl())
            engine.start(); engine.stop()


if __name__ == "__main__": unittest.main()
