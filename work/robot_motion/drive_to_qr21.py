#!/usr/bin/env python3
"""Send one low-speed MoveCtrl goal to QR21 and stop on failure/timeout."""

import json
import math
import sys
import time

import rclpy
from common_msgs.msg import Location, Pose
from common_msgs.srv import MoveCtrl
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from motion_completion import navigation_completion_allowed


TARGET_X = 0.0
TARGET_Y = 1.0
TARGET_THETA = 0.0
TIMEOUT_SECONDS = 60.0


class Qr21Motion(Node):
    def __init__(self) -> None:
        super().__init__("codex_qr21_motion")
        self.location = None
        self.location_seen = 0.0
        self.move_state = None
        self.move_state_seen = 0.0
        self.move_description = None
        self.cmd_vel = None
        self.safety = None
        self.create_subscription(Location, "/location", self.on_location, 10)
        self.create_subscription(String, "/move_state", self.on_move_state, 10)
        self.create_subscription(
            String, "/move_state_description", self.on_move_description, 10
        )
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(String, "/vcu_safety", self.on_safety, 10)
        self.client = self.create_client(MoveCtrl, "/slam/move_base/move_control")

    def on_location(self, msg: Location) -> None:
        self.location = msg
        self.location_seen = time.monotonic()

    def on_move_state(self, msg: String) -> None:
        self.move_state = msg.data
        self.move_state_seen = time.monotonic()

    def on_move_description(self, msg: String) -> None:
        self.move_description = msg.data

    def on_cmd_vel(self, msg: Twist) -> None:
        self.cmd_vel = msg

    def on_safety(self, msg: String) -> None:
        try:
            self.safety = json.loads(msg.data)
        except json.JSONDecodeError:
            self.safety = {"raw": msg.data}

    def call(self, request: MoveCtrl.Request, timeout: float = 8.0) -> int:
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError("MoveCtrl service timed out")
        return int(future.result().result)

    def stop(self) -> int:
        request = MoveCtrl.Request()
        request.ctrl_type = 0
        return self.call(request)

    def start_goal(self) -> int:
        request = MoveCtrl.Request()
        request.ctrl_type = 1
        pose = Pose()
        pose.x = TARGET_X
        pose.y = TARGET_Y
        pose.theta = TARGET_THETA
        request.path_point_poses = [pose]
        request.path_point_ids = []
        request.path_lateral_flags = []
        return self.call(request)


def emit(event: str, node: Qr21Motion, **extra: object) -> None:
    data = {"event": event, "monotonic": round(time.monotonic(), 3)}
    if node.location is not None:
        pose = node.location.pose
        data.update(
            x=round(float(pose.x), 4),
            y=round(float(pose.y), 4),
            theta=round(float(pose.theta), 4),
            score=round(float(node.location.score), 5),
            target_distance=round(math.hypot(pose.x - TARGET_X, pose.y - TARGET_Y), 4),
        )
    if node.cmd_vel is not None:
        data.update(
            vx=round(float(node.cmd_vel.linear.x), 4),
            vy=round(float(node.cmd_vel.linear.y), 4),
            wz=round(float(node.cmd_vel.angular.z), 4),
        )
    data["move_state"] = node.move_state
    data["description"] = node.move_description
    data["safety"] = node.safety
    data.update(extra)
    print(json.dumps(data, ensure_ascii=False), flush=True)


def main() -> int:
    rclpy.init()
    node = Qr21Motion()
    stopped = False
    success = False
    try:
        if not node.client.wait_for_service(timeout_sec=8.0):
            raise RuntimeError("MoveCtrl service unavailable")

        preflight_deadline = time.monotonic() + 6.0
        while time.monotonic() < preflight_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.location is not None and node.safety is not None:
                break
        if node.location is None:
            raise RuntimeError("no fresh /location")
        if time.monotonic() - node.location_seen > 1.0:
            raise RuntimeError("stale /location")
        if float(node.location.score) < 0.8:
            raise RuntimeError(f"location score too low: {node.location.score}")
        if not isinstance(node.safety, dict):
            raise RuntimeError("no parseable /vcu_safety")
        if any(bool(node.safety.get(k)) for k in ("estop", "front_bumper", "rear_bumper")):
            raise RuntimeError(f"safety input active: {node.safety}")

        emit("preflight", node)
        stop_result = node.stop()
        stopped = stop_result == 0
        emit("stop_verified", node, service_result=stop_result)
        if stop_result != 0:
            raise RuntimeError(f"preflight stop returned {stop_result}")

        node.move_state = None
        node.move_state_seen = 0.0
        goal_result = node.start_goal()
        goal_accepted_at = time.monotonic()
        emit("goal_sent", node, service_result=goal_result, target=[TARGET_X, TARGET_Y, TARGET_THETA])
        if goal_result != 0:
            raise RuntimeError(f"goal returned {goal_result}")
        stopped = False

        started = goal_accepted_at
        next_report = started
        failure_states = {"failed", "failure", "cancel", "canceled", "cancelled"}
        while time.monotonic() - started < TIMEOUT_SECONDS:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()

            if node.location is None or now - node.location_seen > 1.0:
                raise RuntimeError("location stream became stale")
            if isinstance(node.safety, dict) and any(
                bool(node.safety.get(k))
                for k in ("estop", "front_bumper", "rear_bumper")
            ):
                raise RuntimeError(f"safety input became active: {node.safety}")

            state = (node.move_state or "").strip().lower()
            pose = node.location.pose
            if navigation_completion_allowed(
                state=state,
                state_seen=node.move_state_seen,
                goal_accepted_at=goal_accepted_at,
                current_pose=(pose.x, pose.y, pose.theta),
                target_pose=(TARGET_X, TARGET_Y, TARGET_THETA),
            ):
                success = True
                emit("goal_success", node)
                break
            if now - started > 1.0 and state in failure_states:
                raise RuntimeError(
                    f"navigation state={node.move_state}, description={node.move_description}"
                )

            if now >= next_report:
                emit("progress", node, elapsed=round(now - started, 2))
                next_report = now + 1.0

        if not success:
            raise RuntimeError(f"navigation timeout after {TIMEOUT_SECONDS:.0f}s")
        return 0
    except Exception as exc:
        emit("error", node, error=str(exc))
        return 2
    finally:
        if not success and not stopped:
            try:
                result = node.stop()
                emit("automatic_stop", node, service_result=result)
            except Exception as stop_exc:
                emit("automatic_stop_failed", node, error=str(stop_exc))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
