import io
from pathlib import Path
import tempfile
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
        payload={"seq":1,"connected":True,"location":{"x":-.0023,"y":1.0151,"theta":-2.26895,"score":.99963,"age_s":.20},"qr_initialized":True,"detected_qr":{"code_id":"00000021","x":-.0023,"y":1.0151,"yaw":-2.26726,"age_s":.10},"move_state":"finish","cmd_speed_mps":0.0,"chassis":{"enabled":False,"cmd":{"w":0.0},"odom":{"vx":0.0,"w":0.0}},"vcu_safety":{}}
        client=SshRobotBridgeClient(self.config,clock=lambda:100.0)
        telemetry=client._convert_telemetry(payload)
        self.assertEqual(telemetry.location_xy,(-.0023,1.0151))
        self.assertAlmostEqual(telemetry.location_received_at,99.80)
        self.assertAlmostEqual(telemetry.qr_detected_at,99.90)
        self.assertAlmostEqual(telemetry.detected_qr_yaw,-2.26726)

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
        process=FakeProcess();client=SshRobotBridgeClient(self.config,popen_factory=lambda *_a,**_k:process)
        client.start();client.set_manual_velocity(.05,.02);time.sleep(.36);sent=process.stdin.getvalue();client.clear_manual_velocity();client.stop()
        self.assertGreaterEqual(sent.count(b'"kind":"manual_velocity"'),2)


if __name__ == "__main__": unittest.main()
