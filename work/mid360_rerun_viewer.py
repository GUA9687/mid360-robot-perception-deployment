"""Read-only Mid-360 Rerun playback CLI; Rerun imports only after validation."""

import argparse
from itertools import islice
import json
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time
import xmlrpc.client

import numpy as np


MODULE_DIRECTORY = Path(__file__).resolve().parent
if str(MODULE_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(MODULE_DIRECTORY))

from mid360_background import load_background_npz
from mid360_rerun_pipeline import (
    SlidingPointWindow,
    background_centers_world,
    iter_offline_sequence,
    load_ground_transform,
    prepare_frame_layers,
)
from mid360_robot_tracking import (
    RobotFrameOutput,
    RobotPointWindow,
    RobotTrackResult,
    RobotTracker,
    RobotTrackingConfig,
    RobotTrackingMetrics,
    TrackState,
    process_robot_frame,
)
from mid360_identity_association import IdentityAwareRobotTracker
from mid360_stonesoup_tracking import StoneSoupTrackingConfig
from mid360_alarm import AlarmManager, JsonlEventWriter
from mid360_geofence import GeofenceMonitor, SafetyState, load_geofence_config
from mid360_robot_prior import SshRobotPriorSource
from ros1_topic_probe import POINTCLOUD2_MD5, decode_pointcloud_points, recv_exact, ros_header


WORKSPACE_DIRECTORY = MODULE_DIRECTORY.parent
POINTCLOUD_DIRECTORY = WORKSPACE_DIRECTORY / "outputs" / "pointcloud"
LOOPBACK_BIND = "127.0.0.1"
DEFAULT_RERUN_EXE = MODULE_DIRECTORY / "tools" / "rerun-0.36.3" / "rerun.exe"
DEFAULT_MAP_TRANSFORM = POINTCLOUD_DIRECTORY / "mount_v2_ground_to_training_map_transform.json"


def _positive_float(value):
    try:
        result = float(value)
    except (TypeError, ValueError) as error:
        raise argparse.ArgumentTypeError("must be a number") from error
    if not np.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return result


def _finite_float_argument(value):
    try:
        result = float(value)
    except (TypeError, ValueError) as error:
        raise argparse.ArgumentTypeError("must be a number") from error
    if not np.isfinite(result):
        raise argparse.ArgumentTypeError("must be finite")
    return result


def _positive_int(value):
    try:
        result = int(value)
    except (TypeError, ValueError) as error:
        raise argparse.ArgumentTypeError("must be an integer") from error
    if result <= 0:
        raise argparse.ArgumentTypeError("must be positive")
    return result


def _nonnegative_int(value):
    try:
        result = int(value)
    except (TypeError, ValueError) as error:
        raise argparse.ArgumentTypeError("must be an integer") from error
    if result < 0:
        raise argparse.ArgumentTypeError("must be non-negative")
    return result


def parse_args(argv=None):
    """Parse only local/read-only options without importing or starting Rerun."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--transform", type=Path, default=POINTCLOUD_DIRECTORY / "mid360_ground_frame_transform.json")
    parser.add_argument("--background", type=Path, default=POINTCLOUD_DIRECTORY / "mid360_empty_background_10cm_p50.npz")
    parser.add_argument("--motion-json", type=Path, default=POINTCLOUD_DIRECTORY / "mid360_robot_motion_confirmation_world.json")
    parser.add_argument("--window-ms", type=_positive_float, default=500.0)
    parser.add_argument("--dense-every", type=_positive_int, default=5)
    parser.add_argument("--max-frames", type=_nonnegative_int, default=0)
    parser.add_argument("--sequence", type=Path)
    parser.add_argument("--master-uri", default="http://192.168.61.20:11311/")
    parser.add_argument("--publisher-node", default="/livox_lidar_publisher2")
    parser.add_argument("--topic", default="/livox/lidar")
    parser.add_argument("--mode", choices=("rrd", "native", "web"), required=True)
    parser.add_argument("--output-rrd", type=Path)
    parser.add_argument("--rerun-exe", type=Path, default=DEFAULT_RERUN_EXE)
    parser.add_argument("--grpc-port", type=_positive_int, default=9876)
    parser.add_argument("--web-port", type=_positive_int, default=9090)
    parser.add_argument("--no-open-browser", action="store_true")
    parser.add_argument("--hold-seconds", type=float, default=0.0)
    parser.add_argument("--initial-robot-x", type=_finite_float_argument)
    parser.add_argument("--initial-robot-y", type=_finite_float_argument)
    parser.add_argument("--robot-gate-m", type=_positive_float, default=0.50)
    parser.add_argument("--robot-max-missed", type=_nonnegative_int, default=5)
    parser.add_argument("--robot-grid-m", type=_positive_float, default=0.15)
    parser.add_argument("--disable-robot-tracking", action="store_true")
    parser.add_argument(
        "--tracker",
        choices=("alpha-beta-v1", "stonesoup-v2"),
        default="alpha-beta-v1",
    )
    parser.add_argument("--map-transform", type=Path, default=DEFAULT_MAP_TRANSFORM)
    parser.add_argument("--geofence-config", type=Path)
    parser.add_argument(
        "--alarm-events",
        type=Path,
        default=POINTCLOUD_DIRECTORY / "mount_v2_alarm_events.jsonl",
    )
    parser.add_argument("--disable-geofence", action="store_true")
    parser.add_argument("--robot-prior-ssh-host")
    parser.add_argument("--robot-prior-ssh-key", type=Path)
    parser.add_argument("--robot-prior-known-hosts", type=Path)
    args = parser.parse_args(argv)
    if args.mode == "rrd" and args.output_rrd is None:
        parser.error("--output-rrd is required in rrd mode")
    if args.mode == "rrd" and args.sequence is None and args.max_frames <= 0:
        parser.error("live rrd mode requires an explicit positive --max-frames")
    if args.mode != "rrd" and args.output_rrd is not None:
        parser.error("--output-rrd is only valid in rrd mode")
    if args.mode in ("native", "web") and not args.rerun_exe.is_file():
        parser.error("--rerun-exe must name an existing file for native/web mode")
    if not np.isfinite(args.hold_seconds) or args.hold_seconds < 0:
        parser.error("--hold-seconds must be finite and non-negative")
    if (args.initial_robot_x is None) != (args.initial_robot_y is None):
        parser.error("--initial-robot-x and --initial-robot-y must be provided together")
    if args.geofence_config is not None and args.disable_geofence:
        parser.error("--geofence-config conflicts with --disable-geofence")
    if args.geofence_config is not None and args.tracker != "stonesoup-v2":
        parser.error("geofence requires --tracker stonesoup-v2")
    if args.geofence_config is not None and args.disable_robot_tracking:
        parser.error("geofence cannot run with --disable-robot-tracking")
    if args.geofence_config is not None and not args.geofence_config.is_file():
        parser.error("--geofence-config must name an existing file")
    if args.geofence_config is not None and not args.map_transform.is_file():
        parser.error("--map-transform must name an existing file")
    prior_values = (
        args.robot_prior_ssh_host,
        args.robot_prior_ssh_key,
        args.robot_prior_known_hosts,
    )
    if any(value is not None for value in prior_values) and not all(
        value is not None for value in prior_values
    ):
        parser.error("robot prior SSH host, key, and known_hosts are required together")
    if args.robot_prior_ssh_host is not None and args.tracker != "stonesoup-v2":
        parser.error("robot prior requires --tracker stonesoup-v2")
    if args.robot_prior_ssh_host is not None and args.disable_robot_tracking:
        parser.error("robot prior cannot run with --disable-robot-tracking")
    if args.robot_prior_ssh_key is not None and not args.robot_prior_ssh_key.is_file():
        parser.error("--robot-prior-ssh-key must name an existing file")
    if (
        args.robot_prior_known_hosts is not None
        and not args.robot_prior_known_hosts.is_file()
    ):
        parser.error("--robot-prior-known-hosts must name an existing file")
    return args


def load_training_map_transform(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    rotation = np.asarray(data["rotation_training_from_ground_rows"], dtype=np.float64)
    translation = np.asarray(data["translation_training_from_ground_m"], dtype=np.float64)
    if rotation.shape != (2, 2) or translation.shape != (2,):
        raise ValueError("invalid training-map transform")
    if not np.isfinite(rotation).all() or not np.isfinite(translation).all():
        raise ValueError("training-map transform must be finite")
    return rotation, translation


def resolve_tracking_setup(args):
    """Validate tracking configuration and resolve the explicit world-XY seed."""
    if args.disable_robot_tracking:
        return None, None
    config = RobotTrackingConfig(
        grid_size_m=args.robot_grid_m,
        initial_gate_m=max(0.80, args.robot_gate_m),
        association_gate_m=args.robot_gate_m,
        max_missed_frames=args.robot_max_missed,
        window_seconds=args.window_ms / 1000.0,
    )
    if args.initial_robot_x is not None:
        return config, np.array(
            [args.initial_robot_x, args.initial_robot_y], dtype=np.float64
        )
    try:
        motion = json.loads(Path(args.motion_json).read_text(encoding="utf-8"))
        center = np.asarray(
            motion["after_move"]["center_median_xyz_m"], dtype=np.float64
        )
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        raise ValueError(
            "initial robot XY is unavailable; provide both --initial-robot-x and "
            "--initial-robot-y or a valid --motion-json"
        ) from error
    if center.shape != (3,) or not np.isfinite(center).all():
        raise ValueError("initial robot center in motion JSON must be finite XYZ")
    return config, center[:2].copy()


def tracking_summary(args, metrics, initial_xy):
    """Return explicit JSON-safe tracking enablement and metrics."""
    if args.disable_robot_tracking:
        return {
            "robot_tracking_enabled": False,
            "robot_initial_xy_m": None,
            "robot_tracking": None,
        }
    return {
        "robot_tracking_enabled": True,
        "robot_tracker_backend": getattr(args, "tracker", "alpha-beta-v1"),
        "robot_initial_xy_m": np.asarray(initial_xy, dtype=np.float64).tolist(),
        "robot_tracking": metrics.summary(),
    }


def geofence_summary(monitor, alarm_manager):
    if monitor is None or alarm_manager is None:
        return {"geofence_enabled": False, "geofence": None}
    return {
        "geofence_enabled": True,
        "geofence": (
            None
            if alarm_manager.current is None
            else alarm_manager.current.as_dict()
        ),
    }


def build_robot_tracker(args, initial_xy, config):
    """Create only the explicitly selected tracking backend."""
    if args.tracker == "alpha-beta-v1":
        return RobotTracker(initial_xy, config)
    stone_config = StoneSoupTrackingConfig(
        initial_gate_m=config.initial_gate_m,
        max_missed_frames=config.max_missed_frames,
        extent_alpha=config.extent_alpha,
    )
    return IdentityAwareRobotTracker(initial_xy, stone_config)


def bounded_frames(source, max_frames):
    """Return an iterator that does not advance a source beyond an explicit frame cap."""
    return source if max_frames == 0 else islice(source, max_frames)


def visualization_summary(args, grpc_uri):
    """Return accurately named recording/viewer endpoints for the final JSON summary."""
    if args.mode == "rrd":
        return {
            "rrd": str(args.output_rrd), "bind": None, "rerun_exe": None,
            "grpc_uri": None, "web_url": None, "web_port": None,
        }
    if args.mode == "web":
        return {
            "rrd": None, "bind": LOOPBACK_BIND, "rerun_exe": str(args.rerun_exe),
            "grpc_uri": grpc_uri,
            "web_url": f"http://127.0.0.1:{args.web_port}",
            "web_port": args.web_port,
        }
    return {
        "rrd": None, "bind": LOOPBACK_BIND, "rerun_exe": str(args.rerun_exe),
        "grpc_uri": grpc_uri, "web_url": None, "web_port": None,
    }


def playback_bound_summary(args):
    """Describe whether playback is bounded by an explicit cap or a finite archive."""
    if args.max_frames > 0:
        return {"frame_limit": args.max_frames, "source_bound": "max_frames"}
    if args.sequence is not None:
        return {"frame_limit": None, "source_bound": "all_saved_frames"}
    return {"frame_limit": None, "source_bound": "unlimited_live"}


def grpc_uri_for_port(grpc_port):
    """Return the loopback-only Rerun gRPC endpoint used by this prototype."""
    return f"rerun+http://{LOOPBACK_BIND}:{grpc_port}/proxy"


def build_rerun_command(args):
    """Build an owned loopback-only Rerun CLI command without invoking it."""
    command = [
        str(args.rerun_exe),
        "--bind", LOOPBACK_BIND,
        "--port", str(args.grpc_port),
        "--memory-limit", "75%",
        "--server-memory-limit", "1GiB",
        "--hide-welcome-screen",
        "--expect-data-soon",
    ]
    if args.mode == "web":
        command.extend(["--web-viewer-port", str(args.web_port)])
        command.append("--serve-web" if args.no_open_browser else "--web-viewer")
    return command


def wait_for_tcp_ready(host, port, timeout_seconds=10.0, poll_seconds=0.1,
                       connect=socket.create_connection, monotonic=time.monotonic, sleep=time.sleep):
    """Poll a TCP endpoint until it accepts loopback connections or times out."""
    deadline = monotonic() + timeout_seconds
    last_error = None
    while True:
        try:
            connected = connect((host, port), timeout=min(1.0, max(0.001, poll_seconds)))
        except OSError as error:
            last_error = error
        else:
            connected.close()
            return
        remaining = deadline - monotonic()
        if remaining <= 0:
            raise TimeoutError(f"Rerun TCP endpoint {host}:{port} did not become ready") from last_error
        sleep(min(poll_seconds, remaining))


def stop_owned_process(process):
    """Terminate an owned Rerun child, escalating only if it does not exit promptly."""
    if process is None or process.poll() is not None:
        return
    process.terminate()
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=5)


def cleanup_runtime(source, rr, process):
    """Close the input, flush/disconnect the SDK, then stop the owned CLI process."""
    try:
        close = getattr(source, "close", None)
        if close is not None:
            close()
    finally:
        try:
            rr.disconnect()
        except Exception:
            pass
        finally:
            stop_owned_process(process)


def start_loopback_rerun(args, popen_factory=subprocess.Popen, readiness_waiter=wait_for_tcp_ready):
    """Start and own a local Rerun CLI process, returning only after loopback readiness."""
    process = popen_factory(build_rerun_command(args))
    try:
        readiness_waiter(LOOPBACK_BIND, args.grpc_port)
    except BaseException:
        stop_owned_process(process)
        raise
    return process


def iter_live_sequence(master_uri, publisher_node, topic):
    """Read PointCloud2 messages using only ROS lookupNode/requestTopic TCPROS calls."""
    sock = None
    try:
        master = xmlrpc.client.ServerProxy(master_uri)
        lookup = master.lookupNode("/codex_readonly_rerun_viewer", publisher_node)
        if lookup[0] != 1:
            raise RuntimeError(f"lookupNode failed: {lookup!r}")
        node_uri = lookup[2]
        response = xmlrpc.client.ServerProxy(node_uri).requestTopic(
            "/codex_readonly_rerun_viewer", topic, [["TCPROS"]]
        )
        if response[0] != 1 or response[2][0] != "TCPROS":
            raise RuntimeError(f"requestTopic failed: {response!r}")
        _, host, port = response[2]
        sock = socket.create_connection((host, int(port)), timeout=5)
        sock.settimeout(5)
        sock.sendall(ros_header({
            "callerid": "/codex_readonly_rerun_viewer",
            "md5sum": POINTCLOUD2_MD5,
            "topic": topic,
            "type": "sensor_msgs/PointCloud2",
            "tcp_nodelay": "1",
        }))
        publisher_header_length = struct.unpack("<I", recv_exact(sock, 4))[0]
        recv_exact(sock, publisher_header_length)
        frame_index = 0
        while True:
            payload_size = struct.unpack("<I", recv_exact(sock, 4))[0]
            metadata, points = decode_pointcloud_points(recv_exact(sock, payload_size))
            yield frame_index, time.monotonic(), points, metadata
            frame_index += 1
    finally:
        if sock is not None:
            sock.close()


class RerunLogger:
    """Small lazy-import logging boundary for frame layers and diagnostics."""

    def __init__(
        self,
        rr,
        transform,
        background_model,
        motion_path=None,
        trajectory_limit=500,
    ):
        if (
            isinstance(trajectory_limit, bool)
            or not isinstance(trajectory_limit, int)
            or trajectory_limit <= 0
        ):
            raise ValueError("trajectory_limit must be a positive integer")
        self.rr = rr
        self.transform = transform
        self.background_model = background_model
        self.motion_path = motion_path
        self.trajectory_limit = trajectory_limit
        self._robot_trajectory = []
        self._static_logged = False

    def log_static(self):
        if self._static_logged:
            return
        rr = self.rr
        rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        rr.log("world", rr.TransformAxes3D(1.0), static=True)
        centers = background_centers_world(self.background_model, self.transform)
        rr.log(
            "world/background",
            rr.Points3D(centers, colors=[140, 140, 140, 255], radii=rr.Radius.ui_points(1.0)),
            static=True,
        )
        if self.motion_path is not None and self.motion_path.exists():
            motion = json.loads(self.motion_path.read_text(encoding="utf-8"))
            before = motion["before_move"]
            after = motion["after_move"]
            before_center = before["center_median_xyz_m"]
            after_center = after["center_median_xyz_m"]
            rr.log("world/motion/displacement", rr.LineStrips3D([before_center, after_center], colors=[255, 220, 0, 255], radii=rr.Radius.ui_points(2.0)), static=True)
            rr.log(
                "world/motion/before_after_boxes",
                rr.Boxes3D(
                    centers=[before_center, after_center],
                    sizes=[before["extent_xyz_m"], after["extent_xyz_m"]],
                    colors=[[255, 220, 0, 96], [255, 220, 0, 96]],
                    labels=["before", "after"],
                    show_labels=True,
                ),
                static=True,
            )
        self._static_logged = True

    def _clear(self, path):
        self.rr.log(path, self.rr.Clear(recursive=False))

    def log_geofence_static(self, monitor):
        rr = self.rr
        rr.log("training_map", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        for path, polygon, color in (
            ("training_map/safety/fence", monitor.raw_polygon, [255, 210, 0, 255]),
            ("training_map/safety/effective", monitor.effective_polygon, [0, 220, 255, 255]),
        ):
            coordinates = [[x, y, 0.0] for x, y in polygon.exterior.coords]
            rr.log(
                path,
                rr.LineStrips3D(
                    [coordinates], colors=color, radii=rr.Radius.ui_points(2.0)
                ),
                static=True,
            )

    def log_safety(self, safety, alarm):
        rr = self.rr
        colors = {
            SafetyState.INSIDE: [40, 220, 80, 255],
            SafetyState.NEAR_BOUNDARY: [255, 190, 0, 255],
            SafetyState.OUTSIDE_PENDING: [255, 100, 0, 255],
            SafetyState.ALARM: [255, 0, 0, 255],
            SafetyState.TRACK_UNCERTAIN: [180, 80, 255, 255],
        }
        if safety.training_xy is None:
            self._clear("training_map/safety/robot")
            self._clear("training_map/safety/nearest_boundary")
        else:
            center = [*safety.training_xy, 0.0]
            rr.log(
                "training_map/safety/robot",
                rr.Points3D(
                    [center], colors=colors[safety.state], radii=rr.Radius.ui_points(8.0)
                ),
            )
            if safety.nearest_boundary_xy is not None:
                boundary = [*safety.nearest_boundary_xy, 0.0]
                rr.log(
                    "training_map/safety/nearest_boundary",
                    rr.LineStrips3D(
                        [[center, boundary]],
                        colors=colors[safety.state],
                        radii=rr.Radius.ui_points(3.0),
                    ),
                )
        state_code = list(SafetyState).index(safety.state)
        for path, value in {
            "diagnostics/safety/state_code": state_code,
            "diagnostics/safety/alarm_active": int(alarm.alarm_active),
            "diagnostics/safety/acknowledged": int(alarm.acknowledged),
            "diagnostics/safety/muted": int(alarm.muted),
            "diagnostics/safety/event_log_healthy": int(alarm.event_log_healthy),
        }.items():
            rr.log(path, rr.Scalars(value))
        if safety.signed_clearance_m is None:
            self._clear("diagnostics/safety/signed_clearance_m")
        else:
            rr.log(
                "diagnostics/safety/signed_clearance_m",
                rr.Scalars(safety.signed_clearance_m),
            )

    def _log_robot(self, output):
        rr = self.rr
        track = output.track
        tracking_measurement = (
            track.state is TrackState.TRACKING and len(track.current_points_xyz) > 0
        )
        if tracking_measurement:
            rr.log(
                "world/robot/current_points",
                rr.Points3D(
                    track.current_points_xyz,
                    colors=[255, 110, 20, 255],
                    radii=rr.Radius.ui_points(2.0),
                ),
            )
            rr.log(
                "world/robot/box",
                rr.Boxes3D(
                    centers=[track.position_xyz],
                    sizes=[track.extent_xyz],
                    colors=[[255, 170, 0, 180]],
                    labels=["robot"],
                    show_labels=True,
                ),
            )
            if len(output.compensated_points_xyz):
                rr.log(
                    "world/robot/compensated_500ms",
                    rr.Points3D(
                        output.compensated_points_xyz,
                        colors=[50, 255, 120, 220],
                        radii=rr.Radius.ui_points(2.0),
                    ),
                )
            else:
                self._clear("world/robot/compensated_500ms")
            self._robot_trajectory.append(np.asarray(track.position_xyz).copy())
            self._robot_trajectory = self._robot_trajectory[-self.trajectory_limit :]
            rr.log(
                "world/robot/trajectory",
                rr.LineStrips3D(
                    [self._robot_trajectory],
                    colors=[255, 210, 0, 255],
                    radii=rr.Radius.ui_points(2.0),
                ),
            )
        else:
            self._clear("world/robot/current_points")
            self._clear("world/robot/box")
            self._clear("world/robot/compensated_500ms")

        if track.position_xyz is not None:
            rr.log(
                "world/robot/center",
                rr.Points3D(
                    [track.position_xyz],
                    colors=[255, 230, 0, 255],
                    radii=rr.Radius.ui_points(5.0),
                ),
            )
        else:
            self._clear("world/robot/center")

        diagnostics = {
            "diagnostics/robot_candidate_count": len(output.candidates),
            "diagnostics/robot_point_count": len(track.current_points_xyz),
            "diagnostics/robot_track_state_code": int(track.state),
            "diagnostics/robot_speed_mps": float(np.linalg.norm(track.velocity_xy)),
            "diagnostics/robot_missed_frames": track.missed_frames,
            "diagnostics/robot_compensated_points": len(output.compensated_points_xyz),
        }
        for path, value in diagnostics.items():
            rr.log(path, rr.Scalars(value))
        if track.position_xyz is not None:
            for name, value in zip(("x", "y", "z"), track.position_xyz):
                rr.log(f"diagnostics/robot_center_{name}", rr.Scalars(float(value)))
        else:
            for name in ("x", "y", "z"):
                self._clear(f"diagnostics/robot_center_{name}")
        if track.association_distance_m is None:
            self._clear("diagnostics/robot_association_distance_m")
        else:
            rr.log(
                "diagnostics/robot_association_distance_m",
                rr.Scalars(track.association_distance_m),
            )

    def log_frame(
        self,
        frame_index,
        input_points,
        raw_xyz,
        dense_xyz,
        foreground_xyz,
        processing_ms,
        dense_updated,
        robot_output=None,
    ):
        rr = self.rr
        rr.set_time("frame", sequence=frame_index)
        rr.log("world/lidar/raw_100ms", rr.Points3D(raw_xyz, colors=[255, 255, 255, 255], radii=rr.Radius.ui_points(1.0)))
        if dense_updated:
            rr.log("world/lidar/dense_500ms", rr.Points3D(dense_xyz, colors=[50, 120, 255, 90], radii=rr.Radius.ui_points(1.0)))
        rr.log("world/lidar/foreground", rr.Points3D(foreground_xyz, colors=[255, 30, 30, 255], radii=rr.Radius.ui_points(2.0)))
        for path, value in {
            "diagnostics/input_points": input_points,
            "diagnostics/raw_points": len(raw_xyz),
            "diagnostics/dense_points": len(dense_xyz),
            "diagnostics/foreground_points": len(foreground_xyz),
            "diagnostics/processing_ms": processing_ms,
        }.items():
            rr.log(path, rr.Scalars(value))
        if robot_output is not None:
            self._log_robot(robot_output)


def _configure_rerun(args, rr, popen_factory=subprocess.Popen, readiness_waiter=wait_for_tcp_ready):
    """Configure RRD locally or attach the SDK to an owned loopback Rerun CLI."""
    rr.init("mid360_rerun_viewer", spawn=False)
    grpc_uri = None
    process = None
    if args.mode == "rrd":
        rr.save(args.output_rrd)
    else:
        process = start_loopback_rerun(args, popen_factory, readiness_waiter)
        grpc_uri = grpc_uri_for_port(args.grpc_port)
        try:
            rr.connect_grpc(grpc_uri)
        except BaseException:
            stop_owned_process(process)
            raise
    return process, grpc_uri


def run(args):
    """Execute the selected source and visualization mode after CLI validation."""
    import rerun as rr

    transform = load_ground_transform(args.transform)
    background_model = load_background_npz(args.background)
    tracking_config, initial_xy = resolve_tracking_setup(args)
    geofence_monitor = None
    alarm_manager = None
    map_rotation = None
    map_translation = None
    if args.geofence_config is not None and not args.disable_geofence:
        geofence_monitor = GeofenceMonitor(load_geofence_config(args.geofence_config))
        alarm_manager = AlarmManager(JsonlEventWriter(args.alarm_events))
        map_rotation, map_translation = load_training_map_transform(args.map_transform)
    prior_source = None
    prior_samples_used = 0
    if args.robot_prior_ssh_host is not None:
        if map_rotation is None:
            map_rotation, map_translation = load_training_map_transform(
                args.map_transform
            )
        prior_source = SshRobotPriorSource(
            args.robot_prior_ssh_host,
            args.robot_prior_ssh_key,
            args.robot_prior_known_hosts,
            map_rotation,
            map_translation,
        ).start()
    process = None
    source = None
    try:
        process, grpc_uri = _configure_rerun(args, rr)
        logger = RerunLogger(rr, transform, background_model, args.motion_json)
        logger.log_static()
        if geofence_monitor is not None:
            logger.log_geofence_static(geofence_monitor)
        source_mode = "offline" if args.sequence is not None else "live"
        source = iter_offline_sequence(args.sequence) if args.sequence is not None else iter_live_sequence(args.master_uri, args.publisher_node, args.topic)
        dense_window = SlidingPointWindow(args.window_ms / 1000.0)
        if tracking_config is None:
            robot_tracker = None
            robot_window = None
            robot_metrics = None
        else:
            robot_tracker = build_robot_tracker(args, initial_xy, tracking_config)
            robot_window = RobotPointWindow(tracking_config.window_seconds)
            robot_metrics = RobotTrackingMetrics()
        processed = 0
        first_time = None
        last_time = None
        final_counts = {"raw": 0, "dense": 0, "foreground": 0}
        for frame_index, receive_time, points, _metadata in bounded_frames(source, args.max_frames):
            started = time.perf_counter()
            raw_xyz, dense_xyz, foreground_xyz = prepare_frame_layers(
                points, background_model, transform, dense_window, receive_time
            )
            robot_output = None
            if tracking_config is not None:
                prior = (
                    None
                    if prior_source is None
                    else prior_source.latest_at(receive_time)
                )
                if prior is not None and prior.is_valid_for(receive_time):
                    prior_samples_used += 1
                robot_output = process_robot_frame(
                    foreground_xyz,
                    receive_time,
                    robot_tracker,
                    robot_window,
                    tracking_config,
                    prior=prior,
                )
                robot_metrics.update(robot_output)
            if geofence_monitor is not None:
                track = None if robot_output is None else robot_output.track
                training_xy = None
                track_state = TrackState.UNINITIALIZED if track is None else track.state
                if track is not None and track.position_xyz is not None:
                    training_xy = (
                        map_rotation @ track.position_xyz[:2] + map_translation
                    )
                safety = geofence_monitor.update(
                    receive_time, training_xy, track_state
                )
                alarm = alarm_manager.consume(safety)
                logger.log_safety(safety, alarm)
            processing_ms = (time.perf_counter() - started) * 1000.0
            logger.log_frame(
                frame_index, len(points), raw_xyz, dense_xyz, foreground_xyz, processing_ms,
                dense_updated=(processed % args.dense_every == 0),
                robot_output=robot_output,
            )
            processed += 1
            first_time = receive_time if first_time is None else first_time
            last_time = receive_time
            final_counts = {"raw": len(raw_xyz), "dense": len(dense_xyz), "foreground": len(foreground_xyz)}
        if args.sequence is not None and args.mode == "web" and args.hold_seconds:
            time.sleep(args.hold_seconds)
        observed_rate = None
        if processed > 1 and last_time is not None and first_time is not None and last_time > first_time:
            observed_rate = (processed - 1) / (last_time - first_time)
        summary = {
            "source_mode": source_mode,
            "visualization_mode": args.mode,
            "processed_frames": processed,
            "observed_rate_hz": observed_rate,
            "nominal_rate_hz": 10.0 if source_mode == "offline" else None,
            "raw_final_points": final_counts["raw"],
            "dense_final_points": final_counts["dense"],
            "foreground_final_points": final_counts["foreground"],
            "transform": str(args.transform),
            "background": str(args.background),
            **playback_bound_summary(args),
            **visualization_summary(args, grpc_uri),
            **tracking_summary(args, robot_metrics, initial_xy),
            **geofence_summary(geofence_monitor, alarm_manager),
            "robot_prior_samples_used": prior_samples_used,
            "robot_prior_samples_received": (
                0 if prior_source is None else prior_source.accepted_samples
            ),
            "robot_prior_error": None if prior_source is None else prior_source.last_error,
        }
        print(json.dumps(summary, ensure_ascii=False))
        return summary
    finally:
        if prior_source is not None:
            prior_source.close()
        cleanup_runtime(source, rr, process)


def main(argv=None):
    return run(parse_args(argv))


if __name__ == "__main__":
    main()
