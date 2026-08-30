#!/usr/bin/env python3
"""Robot-side command adapter; import-safe on hosts without ROS 2."""

import json
import math
import select
import sys
import threading
import time

try:
    from mid360_robot_bridge_protocol import decode_message, encode_message
except ModuleNotFoundError:
    try:
        from work.mid360_robot_bridge_protocol import decode_message, encode_message
    except ModuleNotFoundError:
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        from mid360_robot_bridge_protocol import decode_message, encode_message


def dispatch(message, adapter):
    kind = message["kind"]
    if kind == "heartbeat": return True
    if kind == "external_pose":
        adapter.publish_external_pose(message["x"], message["y"], message["theta"], message["score"]); return True
    if kind == "region_reloc":
        adapter.region_reloc(message["x"], message["y"], message["theta"]); return True
    if kind == "goto": return adapter.goto(*message["pose"])
    if kind == "stop_navigation": return adapter.stop_navigation()
    if kind == "disable": return adapter.disable()
    if kind == "enable": return adapter.enable()
    if kind == "stop_external_pose": return True
    if kind == "manual_velocity":
        adapter.publish_manual_velocity(message["sequence"],message["linear_x_mps"],message["angular_z_radps"],message["valid_for_s"]);return True
    if kind == "manual_velocity_stop": adapter.stop_manual_velocity();return True
    if kind == "shutdown": return False
    raise ValueError(f"unsupported command: {kind}")

def enforce_velocity_expiry(adapter,now=None):
    deadline=getattr(adapter,"velocity_deadline",None);now=time.monotonic() if now is None else float(now)
    if deadline is None or now<=deadline:return False
    recorder=getattr(adapter,"record_velocity_expiry",None)
    if recorder is not None:recorder(now)
    adapter.stop_manual_velocity();adapter.disable();adapter.velocity_deadline=None;return True


def _write(stream, message):
    data = encode_message(message.pop("kind"), message)
    try: stream.write(data)
    except TypeError: stream.write(data.decode("utf-8"))
    stream.flush()


def run_bridge(input_stream, output_stream, adapter, *, heartbeat_timeout=5.0, clock=time.monotonic, select_fn=select.select):
    last_heartbeat = clock()
    try:
        while True:
            try:
                ready, _, _ = select_fn([input_stream], [], [], 0.1)
                if not ready:
                    if clock() - last_heartbeat > heartbeat_timeout:
                        break
                    continue
            except (AttributeError, OSError, TypeError, ValueError):
                pass
            line = input_stream.readline()
            if not line: break
            try:
                message = decode_message(line)
                if message["kind"] == "heartbeat": last_heartbeat = clock()
                keep_running = dispatch(message, adapter)
                if message["kind"] not in {"heartbeat", "manual_velocity"}:
                    _write(output_stream, {"kind":"result","ok":True,"command":message["kind"]})
                if keep_running is False: break
            except Exception as error:
                _write(output_stream, {"kind":"result","ok":False,"error":str(error)})
    finally:
        if bool(getattr(adapter, "active", False)):
            if getattr(adapter,"velocity_deadline",None) is not None:
                try:adapter.stop_manual_velocity()
                finally:adapter.disable()
            else:
                try: adapter.stop_navigation()
                finally: adapter.disable()


class LockedWriter:
    def __init__(self, stream): self.stream, self.lock = stream, threading.Lock()
    def write(self, data):
        with self.lock: return self.stream.write(data)
    def flush(self):
        with self.lock: return self.stream.flush()


class RclpyRosAdapter:
    def __init__(self):
        import rclpy
        from common_msgs.msg import AgvCodeResult, Location, Pose
        from common_msgs.srv import MoveCtrl
        from geometry_msgs.msg import Twist
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        self.rclpy, self.Location, self.Pose, self.MoveCtrl = rclpy, Location, Pose, MoveCtrl
        rclpy.init()
        self.node = rclpy.create_node("mid360_external_robot_bridge")
        self.executor = rclpy.executors.SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self._lock = threading.RLock(); self.active = False
        self._location = None; self._move_state = ""; self._cmd_speed = 0.0
        self._chassis = {}; self._vcu = {}; self._qr = None
        self._last_velocity_sequence=-1;self.velocity_deadline=None
        self._velocity_last_received_at=None;self._velocity_expiry_count=0;self._velocity_max_gap_s=0.0;self._velocity_last_expiry_gap_s=None
        self.node.create_subscription(Location, "/location", self._on_location, 10)
        self.node.create_subscription(AgvCodeResult, "/agv/result", self._on_qr, 10)
        self.node.create_subscription(String, "/move_state", self._on_move_state, 10)
        self.node.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        self.node.create_subscription(String, "/t4b/state", self._on_chassis, 10)
        self.node.create_subscription(String, "/vcu_safety", self._on_vcu, 10)
        self.external_pub = self.node.create_publisher(Location, "/livox_location", 10)
        self.reloc_pub = self.node.create_publisher(Pose, "/region_reloc", 10)
        self.manual_velocity_pub = self.node.create_publisher(Twist, "/middleware/manual_control_cmd_vel", 10)
        self.move_client = self.node.create_client(MoveCtrl, "/slam/move_base/move_control")
        self.disable_client = self.node.create_client(Trigger, "/disable")
        self.enable_client = self.node.create_client(Trigger, "/enable")
        self.thread = threading.Thread(target=self.executor.spin, daemon=True); self.thread.start()

    @staticmethod
    def _json(data):
        try: return json.loads(data)
        except Exception: return {}
    def _on_location(self, msg):
        with self._lock: self._location = (time.monotonic(), msg.pose.x, msg.pose.y, msg.pose.theta, msg.score)
    def _on_qr(self, msg):
        if bool(msg.is_detected):
            with self._lock: self._qr = (time.monotonic(), str(msg.agv_code_id), msg.x, msg.y, msg.yaw)
    def _on_move_state(self, msg):
        with self._lock:
            self._move_state = str(msg.data)
            if self._move_state.strip().lower() in {"finish","finished","arrived","failed"}: self.active = False
    def _on_cmd(self, msg):
        with self._lock: self._cmd_speed = math.hypot(msg.linear.x, msg.linear.y)
    def _on_chassis(self, msg):
        with self._lock: self._chassis = self._json(msg.data)
    def _on_vcu(self, msg):
        with self._lock: self._vcu = self._json(msg.data)

    def telemetry(self):
        with self._lock:
            loc = self._location; qr = self._qr; chassis = dict(self._chassis); vcu = dict(self._vcu)
            return {
                "connected": loc is not None,
                "timestamp": time.monotonic(),
                "location": None if loc is None else {"age_s":time.monotonic()-loc[0],"x":loc[1],"y":loc[2],"theta":loc[3],"score":loc[4]},
                "qr_initialized": loc is not None,
                "detected_qr": None if qr is None else {"age_s":time.monotonic()-qr[0],"code_id":qr[1],"x":qr[2],"y":qr[3],"yaw":qr[4]},
                "move_state": self._move_state,
                "cmd_speed_mps": self._cmd_speed,
                "chassis": chassis,
                "vcu_safety": vcu,
                "manual_watchdog": {
                    "expiry_count": int(getattr(self,"_velocity_expiry_count",0)),
                    "max_gap_s": float(getattr(self,"_velocity_max_gap_s",0.0)),
                    "last_expiry_gap_s": getattr(self,"_velocity_last_expiry_gap_s",None),
                },
            }

    def publish_external_pose(self, x, y, theta, score):
        msg=self.Location(); msg.header.stamp=self.node.get_clock().now().to_msg(); msg.header.frame_id="map"
        msg.pose.x=float(x); msg.pose.y=float(y); msg.pose.theta=float(theta); msg.score=float(score); self.external_pub.publish(msg)
    def region_reloc(self, x, y, theta):
        msg=self.Pose(); msg.x=float(x); msg.y=float(y); msg.theta=float(theta); self.reloc_pub.publish(msg)
    def _call(self, client, request, timeout=3.0):
        if not client.wait_for_service(timeout_sec=timeout): raise RuntimeError("ROS service unavailable")
        future=client.call_async(request); deadline=time.monotonic()+timeout
        while not future.done() and time.monotonic()<deadline: time.sleep(0.01)
        if not future.done() or future.result() is None: raise RuntimeError("ROS service timeout")
        return future.result()
    def goto(self, x, y, theta):
        request=self.MoveCtrl.Request(); request.ctrl_type=1; pose=self.Pose(); pose.x=x; pose.y=y; pose.theta=theta
        request.path_point_poses=[pose]; result=int(self._call(self.move_client,request).result); self.active=result==0; return result
    def stop_navigation(self):
        request=self.MoveCtrl.Request(); request.ctrl_type=0; result=int(self._call(self.move_client,request).result); self.active=False; return result
    def disable(self): return bool(self._call(self.disable_client, __import__("std_srvs.srv",fromlist=["Trigger"]).Trigger.Request()).success)
    def enable(self): return bool(self._call(self.enable_client, __import__("std_srvs.srv",fromlist=["Trigger"]).Trigger.Request()).success)
    def publish_manual_velocity(self,sequence,linear,angular,valid_for_s):
        if sequence<=self._last_velocity_sequence:raise ValueError("velocity sequence replay")
        if abs(linear)>.08 or abs(angular)>.12 or not 0<valid_for_s<=1.0:raise ValueError("velocity limits")
        now=time.monotonic()
        with self._lock:
            if self._velocity_last_received_at is not None:
                self._velocity_max_gap_s=max(self._velocity_max_gap_s,now-self._velocity_last_received_at)
            self._velocity_last_received_at=now
        msg=__import__("geometry_msgs.msg",fromlist=["Twist"]).Twist();msg.linear.x=float(linear);msg.angular.z=float(angular);self.manual_velocity_pub.publish(msg)
        self._last_velocity_sequence=sequence;self.velocity_deadline=now+float(valid_for_s);self.active=True
    def record_velocity_expiry(self,now):
        with self._lock:
            gap=None if self._velocity_last_received_at is None else float(now)-self._velocity_last_received_at
            self._velocity_expiry_count+=1;self._velocity_last_expiry_gap_s=gap
            if gap is not None:self._velocity_max_gap_s=max(self._velocity_max_gap_s,gap)
    def stop_manual_velocity(self):
        msg=__import__("geometry_msgs.msg",fromlist=["Twist"]).Twist();self.manual_velocity_pub.publish(msg);self.active=False;self.velocity_deadline=None
        with self._lock:self._velocity_last_received_at=None
    def close(self):
        self.executor.shutdown(); self.node.destroy_node(); self.rclpy.shutdown(); self.thread.join(timeout=1.0)


def main():
    adapter=RclpyRosAdapter(); writer=LockedWriter(sys.stdout)
    stopped=threading.Event()
    def emit_telemetry():
        seq=0
        while not stopped.wait(0.1):
            enforce_velocity_expiry(adapter);seq+=1; _write(writer,{"kind":"telemetry","seq":seq,"monotonic":time.monotonic(),**adapter.telemetry()})
    thread=threading.Thread(target=emit_telemetry,daemon=True); thread.start()
    try: run_bridge(sys.stdin,writer,adapter)
    finally: stopped.set(); thread.join(timeout=1.0); adapter.close()


if __name__ == "__main__": main()
