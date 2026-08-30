import io
import math
from pathlib import Path
import queue
import subprocess
import tempfile
import threading
import time
import unittest

try:
    from mid360_robot_bridge import SshRobotBridgeClient, SshRobotBridgeConfig
    from mid360_robot_bridge_protocol import encode_message
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_robot_bridge import SshRobotBridgeClient, SshRobotBridgeConfig
        from work.mid360_robot_bridge_protocol import encode_message
    except (ImportError, ModuleNotFoundError):
        SshRobotBridgeClient = SshRobotBridgeConfig = encode_message = None


class FakeProcess:
    def __init__(self, stdout=b""):
        self.stdin=io.BytesIO(); self.stdout=io.BytesIO(stdout); self.stderr=io.BytesIO()
        self.wait_calls=[]; self.terminated=0; self.returncode=None
    def poll(self): return self.returncode
    def wait(self, timeout=None): self.wait_calls.append(timeout); self.returncode=0; return 0
    def terminate(self): self.terminated+=1; self.returncode=0


class BlockingOutput:
    def __init__(self):self.values=queue.Queue()
    def readline(self):return self.values.get(timeout=2.0)
    def emit(self,value):self.values.put(value)


class RecordingInput:
    def __init__(self,on_close):self.data=bytearray();self.closed=False;self.on_close=on_close;self.lock=threading.Lock()
    def write(self,value):
        with self.lock:
            if self.closed:raise BrokenPipeError("stdin closed")
            self.data.extend(value);return len(value)
    def flush(self):return None
    def close(self):
        with self.lock:self.closed=True
        self.on_close()
    def bytes(self):
        with self.lock:return bytes(self.data)


class ControllableProcess:
    def __init__(self):
        self.returncode=None;self.stdout=BlockingOutput();self.stderr=io.BytesIO();self.wait_calls=[];self.terminated=0
        self.stdin=RecordingInput(lambda:self.exit(0))
    def poll(self):return self.returncode
    def wait(self,timeout=None):
        self.wait_calls.append(timeout)
        if self.returncode is None:raise subprocess.TimeoutExpired("ssh",timeout)
        return self.returncode
    def terminate(self):self.terminated+=1;self.exit(0)
    def exit(self,code):
        if self.returncode is None:self.returncode=code;self.stdout.emit(b"")
    def emit(self,frame):self.stdout.emit(frame)


class ValueErrorInput:
    def write(self,_value):raise ValueError("I/O operation on closed file")
    def flush(self):return None
    def close(self):return None


class ScriptedFactory:
    def __init__(self,*items):self.items=queue.Queue();self.calls=[];[self.items.put(item) for item in items]
    def __call__(self,args,**kwargs):
        self.calls.append((args,kwargs));item=self.items.get(timeout=2.0)
        if isinstance(item,Exception):raise item
        return item
    def add(self,item):self.items.put(item)


class ControlledBackoffWaiter:
    def __init__(self):self.calls=queue.Queue();self.releases=queue.Queue()
    def __call__(self,stop_event,delay):
        self.calls.put(delay)
        while not stop_event.is_set():
            try:self.releases.get(timeout=.02);return False
            except queue.Empty:pass
        return True
    def next_delay(self):return self.calls.get(timeout=2.0)
    def release(self):self.releases.put(True)


def eventually(predicate,timeout=2.0):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        if predicate():return True
        time.sleep(.01)
    return False


def telemetry_frame(*,enabled=False,connected=True,cmd=0.0,odom=0.0,cmd_w=0.0,odom_w=0.0,vcu=True,score=.99):
    payload={"seq":1,"connected":connected,"location":{"x":0.0,"y":1.0,"theta":0.0,"score":score,"age_s":0.0},"qr_initialized":True,"detected_qr":None,"move_state":"finish","cmd_speed_mps":cmd,"chassis":{"enabled":enabled,"cmd":{"w":cmd_w},"odom":{"vx":odom,"w":odom_w}},"vcu_safety":{} if vcu else {"estop":True}}
    return encode_message("telemetry",payload)


class SshBridgeTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(SshRobotBridgeClient, "SSH bridge client is not implemented")
        self.temp=tempfile.TemporaryDirectory(); root=Path(self.temp.name)
        self.key=root/"key"; self.known=root/"known"; self.script=root/"bridge.py"
        for path in (self.key,self.known,self.script): path.write_text("x",encoding="utf-8")
        self.config=SshRobotBridgeConfig("172.20.0.47","root",self.key,self.known,"192.168.2.123","/opt/tetraelc/applet/mid360_monitor/mid360_ros2_bridge.py")
    def tearDown(self): self.temp.cleanup()

    def test_command_is_key_only_strict_and_uses_host_alias(self):
        calls=[]; process=FakeProcess()
        client=SshRobotBridgeClient(self.config,popen_factory=lambda args,**kw:(calls.append((args,kw)) or process))
        client.start(); client.stop()
        args=calls[0][0]; joined=" ".join(str(v) for v in args)
        for value in ("BatchMode=yes","PasswordAuthentication=no","KbdInteractiveAuthentication=no","StrictHostKeyChecking=yes","HostKeyAlias=192.168.2.123"):
            self.assertIn(value,joined)
        self.assertNotIn("PasswordAuthentication=yes",joined)

    def test_remote_script_is_absolute_robot_path_not_local_file(self):
        self.assertEqual(self.config.remote_script_path,"/opt/tetraelc/applet/mid360_monitor/mid360_ros2_bridge.py")

    def test_reader_returns_copy_of_latest_telemetry(self):
        payload={"seq":1,"monotonic":20.0,"connected":True,"timestamp":20.0,"location":{"x":1.0,"y":2.0,"theta":0.1,"score":0.9,"age_s":0.0},"qr_initialized":True,"detected_qr":None,"move_state":"finish","cmd_speed_mps":0.0,"chassis":{"enabled":True,"cmd":{"w":0.03},"odom":{"vx":0.0,"w":0.02}},"vcu_safety":{}}
        process=FakeProcess(encode_message("telemetry",payload))
        client=SshRobotBridgeClient(self.config,popen_factory=lambda *_a,**_k:process)
        client.start()
        for _ in range(50):
            if client.latest_telemetry() is not None: break
            time.sleep(0.01)
        first=client.latest_telemetry(); second=client.latest_telemetry()
        self.assertIsNot(first,second)
        self.assertEqual(second.location_xy,(1.0,2.0))
        self.assertEqual((second.cmd_angular_speed_radps,second.chassis_angular_speed_radps),(0.03,0.02))
        client.stop()

    def test_remote_monotonic_is_replaced_by_local_receipt_time(self):
        payload={"seq":1,"monotonic":20.0,"connected":True,"timestamp":20.0,"location":{"x":1.0,"y":2.0,"theta":0.1,"score":0.9,"age_s":0.0},"qr_initialized":True,"detected_qr":None,"move_state":"finish","cmd_speed_mps":0.0,"chassis":{"enabled":True,"odom":{"vx":0.0}},"vcu_safety":{}}
        process=FakeProcess(encode_message("telemetry",payload))
        client=SshRobotBridgeClient(self.config,popen_factory=lambda *_a,**_k:process,clock=lambda:100.0)
        client.start()
        for _ in range(50):
            if client.latest_telemetry() is not None: break
            time.sleep(0.01)
        self.assertEqual(client.latest_telemetry().timestamp,100.0)
        client.stop()

    def test_location_quality_and_qr_age_use_local_receipt_clock(self):
        payload={"seq":1,"connected":True,"location":{"x":-.0023,"y":1.0151,"theta":-2.26895,"score":.99963,"age_s":.20},"qr_initialized":True,"detected_qr":{"code_id":"00000021","x":-.0023,"y":1.0151,"yaw":-2.26726,"age_s":.10},"move_state":"finish","cmd_speed_mps":.5,"chassis":{"enabled":False,"cmd":{"vx":.02,"w":0.0},"odom":{"vx":0.0,"w":0.0,"yaw_deg":90.0}},"vcu_safety":{},"manual_watchdog":{"expiry_count":3,"max_gap_s":.62,"last_expiry_gap_s":.55}}
        client=SshRobotBridgeClient(self.config,clock=lambda:100.0)
        telemetry=client._convert_telemetry(payload)
        self.assertEqual(telemetry.location_xy,(-.0023,1.0151))
        self.assertAlmostEqual(telemetry.location_received_at,99.80)
        self.assertAlmostEqual(telemetry.qr_detected_at,99.90)
        self.assertAlmostEqual(telemetry.detected_qr_yaw,-2.26726)
        self.assertAlmostEqual(telemetry.cmd_speed_mps,.02)
        self.assertAlmostEqual(telemetry.chassis_odom_yaw_rad,math.pi/2)
        self.assertEqual(telemetry.manual_velocity_expiry_count,3)
        self.assertAlmostEqual(telemetry.manual_velocity_max_gap_s,.62)
        self.assertAlmostEqual(telemetry.manual_velocity_last_expiry_gap_s,.55)

    def test_invalid_negative_remote_ages_never_become_fresh(self):
        payload={"connected":True,"location":{"x":0.0,"y":0.0,"theta":0.0,"score":.9,"age_s":-.1},"qr_initialized":True,"detected_qr":{"code_id":"00000021","x":0.0,"y":1.0,"yaw":0.0,"age_s":-.2},"chassis":{},"vcu_safety":{}}
        telemetry=SshRobotBridgeClient(self.config,clock=lambda:100.0)._convert_telemetry(payload)
        self.assertIsNone(telemetry.location_received_at)
        self.assertIsNone(telemetry.qr_detected_at)

    def test_send_writes_validated_line_and_stop_waits_owned_process(self):
        process=FakeProcess(); client=SshRobotBridgeClient(self.config,popen_factory=lambda *_a,**_k:process)
        client.start(); client.send("disable"); sent=process.stdin.getvalue(); client.stop()
        self.assertIn(b'"kind":"disable"',sent)
        self.assertEqual(process.wait_calls,[2.0])
        self.assertEqual(process.terminated,0)

    def test_desired_velocity_is_refreshed_by_owned_thread(self):
        process=ControllableProcess();client=SshRobotBridgeClient(self.config,popen_factory=ScriptedFactory(process)).start();process.emit(telemetry_frame())
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));client.set_manual_velocity(.05,.02);time.sleep(.36);sent=process.stdin.bytes()
        client.clear_manual_velocity();client.stop();self.assertGreaterEqual(sent.count(b'"kind":"manual_velocity"'),3);self.assertGreaterEqual(sent.count(b'"kind":"heartbeat"'),3);self.assertIn(b'"valid_for_s":1.0',sent)

    def test_default_refresh_period_has_margin_below_velocity_ttl(self):
        self.assertEqual(self.config.heartbeat_s,.10)
        self.assertLess(self.config.heartbeat_s,.25)

    def test_local_telemetry_timeout_tolerates_lidar_thread_jitter(self):
        self.assertEqual(self.config.telemetry_timeout_s,5.0)
        self.assertGreater(self.config.telemetry_timeout_s,1.5)


class SshBridgeSupervisorLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();root=Path(self.temp.name);self.key=root/"key";self.known=root/"known"
        self.key.write_text("x",encoding="utf-8");self.known.write_text("x",encoding="utf-8")
        self.config=SshRobotBridgeConfig("172.20.0.47","root",self.key,self.known,"192.168.2.123","/opt/tetraelc/applet/mid360_monitor/mid360_ros2_bridge.py")
    def tearDown(self):self.temp.cleanup()

    def test_initial_generation_becomes_online_without_disabling_current_robot(self):
        process=ControllableProcess();factory=ScriptedFactory(process);waiter=ControlledBackoffWaiter()
        client=SshRobotBridgeClient(self.config,popen_factory=factory,backoff_waiter=waiter)
        client.start();client.start()
        self.assertTrue(eventually(lambda:len(factory.calls)==1))
        self.assertEqual(client.supervisor_snapshot().state,"WAITING_TELEMETRY")
        process.emit(telemetry_frame(enabled=True))
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"))
        self.assertEqual(client.supervisor_snapshot().generation,1)
        self.assertNotIn(b'"kind":"disable"',process.stdin.bytes())
        client.stop()

    def test_process_exit_reconnects_once_after_exact_first_backoff(self):
        first=ControllableProcess();second=ControllableProcess();factory=ScriptedFactory(first,second);waiter=ControlledBackoffWaiter()
        client=SshRobotBridgeClient(self.config,popen_factory=factory,backoff_waiter=waiter).start();first.emit(telemetry_frame())
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));first.exit(23)
        self.assertEqual(waiter.next_delay(),.5);self.assertEqual(client.supervisor_snapshot().state,"BACKOFF");waiter.release()
        self.assertTrue(eventually(lambda:len(factory.calls)==2));self.assertEqual(client.supervisor_snapshot().generation,2)
        self.assertEqual(client.supervisor_snapshot().reconnect_count,1);client.stop()

    def test_stop_during_backoff_prevents_any_replacement_process(self):
        first=ControllableProcess();factory=ScriptedFactory(first);waiter=ControlledBackoffWaiter();client=SshRobotBridgeClient(self.config,popen_factory=factory,backoff_waiter=waiter).start();first.emit(telemetry_frame())
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));first.exit(1);self.assertEqual(waiter.next_delay(),.5)
        client.stop();time.sleep(.05)
        self.assertEqual(len(factory.calls),1);self.assertEqual(client.supervisor_snapshot().state,"STOPPED")

    def test_successful_reconnect_resets_next_failure_backoff_to_half_second(self):
        first=ControllableProcess();second=ControllableProcess();third=ControllableProcess();factory=ScriptedFactory(first,second,third);waiter=ControlledBackoffWaiter();client=SshRobotBridgeClient(self.config,popen_factory=factory,backoff_waiter=waiter).start();first.emit(telemetry_frame())
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));first.exit(1);self.assertEqual(waiter.next_delay(),.5);waiter.release();self.assertTrue(eventually(lambda:len(factory.calls)==2));second.emit(telemetry_frame());second.emit(telemetry_frame());second.emit(telemetry_frame())
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));second.exit(1)
        self.assertEqual(waiter.next_delay(),.5);client.stop()

    def test_manual_velocity_is_rejected_and_not_cached_when_not_online(self):
        client=SshRobotBridgeClient(self.config,popen_factory=ScriptedFactory())
        with self.assertRaisesRegex(RuntimeError,"robot bridge is not safely online"):client.set_manual_velocity(.03,0.0)
        self.assertIsNone(client._desired_velocity)

    def test_reconnect_waits_for_three_safe_samples_and_disables_enabled_chassis(self):
        first=ControllableProcess();second=ControllableProcess();factory=ScriptedFactory(first,second);waiter=ControlledBackoffWaiter();client=SshRobotBridgeClient(self.config,popen_factory=factory,backoff_waiter=waiter).start();first.emit(telemetry_frame())
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));first.exit(1);self.assertEqual(waiter.next_delay(),.5);waiter.release();self.assertTrue(eventually(lambda:client.supervisor_snapshot().generation==2))
        second.emit(telemetry_frame(enabled=True));self.assertTrue(eventually(lambda:b'"kind":"disable"' in second.stdin.bytes()))
        self.assertEqual(client.supervisor_snapshot().state,"WAITING_SAFE_TELEMETRY")
        second.emit(telemetry_frame());second.emit(telemetry_frame());self.assertFalse(eventually(lambda:client.supervisor_snapshot().state=="ONLINE",timeout=.1))
        second.emit(telemetry_frame());self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));self.assertEqual(client.supervisor_snapshot().consecutive_safe_samples,3);client.stop()

    def test_reconnect_generation_never_replays_previous_desired_velocity(self):
        first=ControllableProcess();second=ControllableProcess();factory=ScriptedFactory(first,second);waiter=ControlledBackoffWaiter();client=SshRobotBridgeClient(self.config,popen_factory=factory,backoff_waiter=waiter).start();first.emit(telemetry_frame())
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));client.set_manual_velocity(.03,0.0);self.assertTrue(eventually(lambda:b'"linear_x_mps":0.03' in first.stdin.bytes()))
        first.exit(1);self.assertEqual(waiter.next_delay(),.5);self.assertIsNone(client._desired_velocity);waiter.release();self.assertTrue(eventually(lambda:client.supervisor_snapshot().generation==2))
        second.emit(telemetry_frame());second.emit(telemetry_frame());second.emit(telemetry_frame());self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));time.sleep(.3)
        self.assertNotIn(b'"linear_x_mps":0.03',second.stdin.bytes());client.stop()

    def test_closed_stdin_value_error_is_a_controlled_pipe_failure(self):
        first=ControllableProcess();first.stdin=ValueErrorInput();second=ControllableProcess();factory=ScriptedFactory(first,second);waiter=ControlledBackoffWaiter();client=SshRobotBridgeClient(self.config,popen_factory=factory,backoff_waiter=waiter).start();first.emit(telemetry_frame())
        self.assertTrue(eventually(lambda:client.supervisor_snapshot().state=="ONLINE"));self.assertEqual(waiter.next_delay(),.5);self.assertEqual(client.supervisor_snapshot().last_disconnect_reason,"PIPE_BROKEN");waiter.release();self.assertTrue(eventually(lambda:client.supervisor_snapshot().generation==2));client.stop()


if __name__ == "__main__": unittest.main()
