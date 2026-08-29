import io
import unittest

try:
    from robot_motion.mid360_ros2_bridge import dispatch, run_bridge
except (ImportError, ModuleNotFoundError):
    try:
        from work.robot_motion.mid360_ros2_bridge import dispatch, run_bridge
    except (ImportError, ModuleNotFoundError):
        dispatch = run_bridge = None


class FakeAdapter:
    def __init__(self, active=False): self.active, self.calls = active, []
    def telemetry(self): return {"connected": True}
    def publish_external_pose(self, x, y, theta, score): self.calls.append(("external_pose", x, y, theta, score))
    def region_reloc(self, x, y, theta): self.calls.append(("region_reloc", x, y, theta))
    def goto(self, x, y, theta): self.active=True; self.calls.append(("goto", x, y, theta)); return 0
    def stop_navigation(self): self.active=False; self.calls.append(("stop_navigation",)); return 0
    def disable(self): self.calls.append(("disable",)); return True
    def enable(self): self.calls.append(("enable",)); return True


class RobotBridgeTests(unittest.TestCase):
    def setUp(self): self.assertIsNotNone(run_bridge, "ROS bridge is not implemented")

    def test_dispatch_uses_move_control_pose_and_bottom_services(self):
        adapter=FakeAdapter()
        dispatch({"kind":"goto","code_id":"00000013","pose":[0.0,0.0,0.0]},adapter)
        dispatch({"kind":"disable"},adapter); dispatch({"kind":"enable"},adapter)
        self.assertEqual(adapter.calls,[("goto",0.0,0.0,0.0),("disable",),("enable",)])

    def test_eof_while_active_stops_navigation_then_disables(self):
        adapter=FakeAdapter(active=True)
        run_bridge(io.BytesIO(b""),io.BytesIO(),adapter)
        self.assertEqual(adapter.calls[-2:],[("stop_navigation",),("disable",)])

    def test_eof_while_idle_has_no_control_side_effect(self):
        adapter=FakeAdapter(active=False)
        run_bridge(io.BytesIO(b""),io.BytesIO(),adapter)
        self.assertEqual(adapter.calls,[])


if __name__ == "__main__": unittest.main()
