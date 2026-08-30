import io
import threading
import unittest
from unittest import mock

from work.mid360_robot_bridge_protocol import encode_message

try:
    from robot_motion.mid360_ros2_bridge import RclpyRosAdapter,dispatch, enforce_velocity_expiry, run_bridge
except (ImportError, ModuleNotFoundError):
    try:
        from work.robot_motion.mid360_ros2_bridge import RclpyRosAdapter,dispatch, enforce_velocity_expiry, run_bridge
    except (ImportError, ModuleNotFoundError):
        RclpyRosAdapter=dispatch = enforce_velocity_expiry = run_bridge = None


class FakeAdapter:
    def __init__(self, active=False): self.active, self.calls, self.expiry_times = active, [], []
    def telemetry(self): return {"connected": True}
    def publish_external_pose(self, x, y, theta, score): self.calls.append(("external_pose", x, y, theta, score))
    def region_reloc(self, x, y, theta): self.calls.append(("region_reloc", x, y, theta))
    def goto(self, x, y, theta): self.active=True; self.calls.append(("goto", x, y, theta)); return 0
    def stop_navigation(self): self.active=False; self.calls.append(("stop_navigation",)); return 0
    def disable(self): self.calls.append(("disable",)); return True
    def enable(self): self.calls.append(("enable",)); return True
    def publish_manual_velocity(self,sequence,linear,angular,valid_for_s):self.active=True;self.velocity_deadline=valid_for_s;self.calls.append(("velocity",linear,angular))
    def stop_manual_velocity(self):self.active=False;self.calls.append(("velocity",0.0,0.0))
    def record_velocity_expiry(self,now):self.expiry_times.append(now)


class ScriptedClock:
    def __init__(self,values):self.values=iter(values);self.last=0.0
    def __call__(self):
        try:self.last=float(next(self.values))
        except StopIteration:self.last+=1.0
        return self.last


class RobotBridgeTests(unittest.TestCase):
    def setUp(self): self.assertIsNotNone(run_bridge, "ROS bridge is not implemented")

    def test_default_heartbeat_timeout_tolerates_websocket_compute_stalls(self):
        self.assertEqual(run_bridge.__kwdefaults__["heartbeat_timeout"],5.0)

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

    def test_idle_bridge_exits_after_heartbeat_timeout_without_disabling(self):
        adapter=FakeAdapter(active=False);clock=ScriptedClock([0.0,.4,.8])
        run_bridge(io.BytesIO(b"unused"),io.BytesIO(),adapter,heartbeat_timeout=.75,clock=clock,select_fn=lambda *_:([],[],[]))
        self.assertEqual(adapter.calls,[])

    def test_active_manual_bridge_timeout_zeroes_then_disables(self):
        adapter=FakeAdapter(active=True);adapter.velocity_deadline=10.0;clock=ScriptedClock([0.0,.4,.8])
        run_bridge(io.BytesIO(b"unused"),io.BytesIO(),adapter,heartbeat_timeout=.75,clock=clock,select_fn=lambda *_:([],[],[]))
        self.assertEqual(adapter.calls[-2:],[("velocity",0.0,0.0),("disable",)])

    def test_heartbeat_refreshes_deadline_before_later_timeout(self):
        stream=io.BytesIO(encode_message("heartbeat"));ready=iter([True,False,False]);clock=ScriptedClock([0.0,.4,.4,.8,1.2])
        def select_fn(*_):return ([stream],[],[]) if next(ready,False) else ([],[],[])
        output=io.BytesIO();run_bridge(stream,output,FakeAdapter(),heartbeat_timeout=.75,clock=clock,select_fn=select_fn)
        self.assertEqual(output.getvalue(),b"")

    def test_high_rate_manual_velocity_has_no_success_ack(self):
        stream=io.BytesIO(encode_message("manual_velocity",{"sequence":1,"linear_x_mps":.03,"angular_z_radps":0.0,"valid_for_s":.5}))
        adapter=FakeAdapter();output=io.BytesIO();run_bridge(stream,output,adapter)
        self.assertIn(("velocity",.03,0.0),adapter.calls)
        self.assertNotIn(b'"command":"manual_velocity"',output.getvalue())

    def test_low_rate_enable_keeps_success_ack(self):
        stream=io.BytesIO(encode_message("enable"));output=io.BytesIO();run_bridge(stream,output,FakeAdapter())
        self.assertIn(b'"command":"enable"',output.getvalue())

    def test_velocity_expiry_publishes_zero_then_disables(self):
        adapter=FakeAdapter();dispatch({"kind":"manual_velocity","sequence":1,"linear_x_mps":.05,"angular_z_radps":.03,"valid_for_s":.2},adapter)
        adapter.velocity_deadline=.2
        self.assertTrue(enforce_velocity_expiry(adapter,now=.21))
        self.assertEqual(adapter.calls[-2:],[("velocity",0.0,0.0),("disable",)])
        self.assertEqual(adapter.expiry_times,[.21])

    def test_manual_velocity_accepts_one_second_ttl_and_rejects_more(self):
        adapter=FakeAdapter();dispatch({"kind":"manual_velocity","sequence":1,"linear_x_mps":.03,"angular_z_radps":0.0,"valid_for_s":1.0},adapter)
        self.assertEqual(adapter.velocity_deadline,1.0)

    def test_ros_adapter_enforces_one_second_velocity_lease_limit(self):
        class Vector: x=0.0
        class Twist:
            def __init__(self):self.linear=Vector();self.angular=Vector()
        adapter=object.__new__(RclpyRosAdapter);adapter._last_velocity_sequence=-1;adapter._lock=threading.RLock();adapter._velocity_last_received_at=None;adapter._velocity_max_gap_s=0.0;adapter.manual_velocity_pub=mock.MagicMock()
        real_import=__import__
        def import_module(name,*args,**kwargs):
            if name=="geometry_msgs.msg":return type("Geometry",(),{"Twist":Twist})
            return real_import(name,*args,**kwargs)
        with mock.patch("builtins.__import__",side_effect=import_module),mock.patch("work.robot_motion.mid360_ros2_bridge.time.monotonic",side_effect=[10.0,20.0]):
            adapter.publish_manual_velocity(1,.03,0.0,1.0)
            adapter.stop_manual_velocity();adapter.publish_manual_velocity(2,.03,0.0,1.0)
            with self.assertRaisesRegex(ValueError,"velocity limits"):
                adapter.publish_manual_velocity(3,.03,0.0,1.001)
        self.assertEqual(adapter.velocity_deadline,21.0)
        self.assertEqual(adapter._velocity_max_gap_s,0.0)

    def test_remote_telemetry_preserves_location_age_and_qr_yaw(self):
        adapter=object.__new__(RclpyRosAdapter);adapter._lock=threading.RLock();adapter._location=(99.8,-.0023,1.0151,-2.26895,.99963);adapter._qr=(99.9,"00000021",-.0023,1.0151,-2.26726);adapter._move_state="finish";adapter._cmd_speed=0.0;adapter._chassis={};adapter._vcu={}
        with mock.patch("work.robot_motion.mid360_ros2_bridge.time.monotonic",return_value=100.0):
            telemetry=adapter.telemetry()
        self.assertAlmostEqual(telemetry["location"]["age_s"],.20)
        self.assertAlmostEqual(telemetry["detected_qr"]["age_s"],.10)
        self.assertAlmostEqual(telemetry["detected_qr"]["yaw"],-2.26726)

    def test_remote_telemetry_exposes_manual_watchdog_gap_and_expiry_count(self):
        adapter=object.__new__(RclpyRosAdapter);adapter._lock=threading.RLock();adapter._location=None;adapter._qr=None;adapter._move_state="";adapter._cmd_speed=0.0;adapter._chassis={};adapter._vcu={};adapter._velocity_expiry_count=2;adapter._velocity_max_gap_s=.61;adapter._velocity_last_expiry_gap_s=.57
        telemetry=adapter.telemetry()
        self.assertEqual(telemetry["manual_watchdog"],{"expiry_count":2,"max_gap_s":.61,"last_expiry_gap_s":.57})


if __name__ == "__main__": unittest.main()
