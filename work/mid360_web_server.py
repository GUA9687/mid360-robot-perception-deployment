"""CLI for the LAN-accessible Mid-360 monitoring dashboard."""

import argparse
import importlib.util
import json
from pathlib import Path
import socket

import uvicorn
from shapely.geometry import Point

try:
    from mid360_geofence_config_manager import GeofenceConfigManager
    from mid360_monitoring_engine import DemoMonitoringEngine, LiveMonitoringEngine
    from mid360_web_api import create_app
    from mid360_robot_bridge import SshRobotBridgeClient, SshRobotBridgeConfig
    from mid360_robot_control import RobotRecoveryCoordinator
    from mid360_external_guidance import GuidanceConfig, ExternalGuidanceController
    from mid360_qr_quality import QrQualityConfig
    from mid360_qr_search import QrSearchConfig
    from mid360_robot_prior import BridgeRobotPriorSource
except ModuleNotFoundError:
    from work.mid360_geofence_config_manager import GeofenceConfigManager
    from work.mid360_monitoring_engine import DemoMonitoringEngine, LiveMonitoringEngine
    from work.mid360_web_api import create_app
    from work.mid360_robot_bridge import SshRobotBridgeClient, SshRobotBridgeConfig
    from work.mid360_robot_control import RobotRecoveryCoordinator
    from work.mid360_external_guidance import GuidanceConfig, ExternalGuidanceController
    from work.mid360_qr_quality import QrQualityConfig
    from work.mid360_qr_search import QrSearchConfig
    from work.mid360_robot_prior import BridgeRobotPriorSource


MODULE = Path(__file__).resolve().parent
ROOT = MODULE.parent
POINTCLOUD = ROOT / "outputs" / "pointcloud"


def require_websocket_runtime(finder=importlib.util.find_spec):
    for name in ("websockets", "wsproto"):
        if finder(name) is not None:
            return name
    raise RuntimeError(
        "WebSocket runtime is unavailable; install the locked dashboard requirements"
    )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--demo", action="store_true")
    mode.add_argument("--live", action="store_true")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--geofence-config", type=Path, default=MODULE / "config" / "mount_v2_geofence.json")
    parser.add_argument("--events", type=Path, default=POINTCLOUD / "mount_v2_web_events.jsonl")
    parser.add_argument("--background", type=Path, default=POINTCLOUD / "mount_v2_empty_background_10cm_p50.npz")
    parser.add_argument("--ground-transform", type=Path, default=POINTCLOUD / "mount_v2_ground_frame_transform.json")
    parser.add_argument("--map-transform", type=Path, default=POINTCLOUD / "mount_v2_ground_to_training_map_transform.json")
    parser.add_argument("--master-uri", default="http://192.168.61.20:11311/")
    parser.add_argument("--publisher-node", default="/livox_lidar_publisher2")
    parser.add_argument("--topic", default="/livox/lidar")
    parser.add_argument("--robot-host", default="172.20.0.47")
    parser.add_argument("--robot-key", type=Path, default=Path.home() / ".ssh" / "mid360_t4b_root_ed25519")
    parser.add_argument("--robot-known-hosts", type=Path, default=Path.home() / ".ssh" / "mid360_t4b_known_hosts")
    parser.add_argument("--robot-host-key-alias", default="192.168.2.123")
    parser.add_argument("--robot-bridge-script", default="/opt/tetraelc/applet/mid360_monitor/mid360_ros2_bridge.py")
    parser.add_argument("--guidance-config", type=Path, default=MODULE / "config" / "mount_v2_external_guidance.json")
    parser.add_argument("--qr-search-config", type=Path, default=MODULE / "config" / "mount_v2_qr_search.json")
    parser.add_argument(
        "--robot-reference-calibration",
        type=lambda value: None if str(value).strip().lower() == "none" else Path(value),
        default=MODULE / "config" / "mount_v2_robot_reference_calibration.json",
    )
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    if not args.geofence_config.is_file():
        parser.error("--geofence-config must name an existing file")
    if not args.guidance_config.is_file():
        parser.error("--guidance-config must name an existing file")
    if not args.qr_search_config.is_file():
        parser.error("--qr-search-config must name an existing file")
    if args.live:
        for name in ("background", "ground_transform", "map_transform", "robot_key", "robot_known_hosts"):
            if not getattr(args, name).is_file():
                parser.error(f"--{name.replace('_', '-')} must name an existing file")
        if args.robot_reference_calibration is not None and not args.robot_reference_calibration.is_file():
            parser.error("--robot-reference-calibration must name an existing file or be 'none'")
    return args


def access_urls(host, port, addresses=None):
    if host not in ("0.0.0.0", "::"):
        return [f"http://{host}:{port}"]
    if addresses is None:
        addresses = []
        try:
            addresses.extend(
                info[4][0]
                for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
            )
        except OSError:
            pass
    unique = {address for address in addresses if address and not address.startswith("127.")}
    return [f"http://127.0.0.1:{port}"] + [f"http://{address}:{port}" for address in sorted(unique)]


def build_engine(args):
    if args.demo:
        return DemoMonitoringEngine(args.geofence_config, args.events)
    engine = LiveMonitoringEngine.from_paths(
        config_path=args.geofence_config,
        events_path=args.events,
        background_path=args.background,
        ground_transform_path=args.ground_transform,
        map_transform_path=args.map_transform,
        master_uri=args.master_uri,
        publisher_node=args.publisher_node,
        topic=args.topic,
        robot_host=args.robot_host,
        robot_key=args.robot_key,
        robot_known_hosts=args.robot_known_hosts,
        robot_host_key_alias=args.robot_host_key_alias,
        robot_reference_calibration_path=args.robot_reference_calibration,
    )
    bridge = SshRobotBridgeClient(SshRobotBridgeConfig(
        args.robot_host, "root", args.robot_key, args.robot_known_hosts,
        args.robot_host_key_alias, args.robot_bridge_script,
    ))
    engine.prior_source=BridgeRobotPriorSource(bridge,engine.rotation,engine.translation)
    def effective_contains(xy):
        with engine._config_lock:
            return bool(engine._monitor.effective_polygon.covers(Point(xy)))
    controller=ExternalGuidanceController(GuidanceConfig.from_json(args.guidance_config))
    engine.robot_control = RobotRecoveryCoordinator(bridge,effective_contains,guidance_controller=controller,qr_quality_config=QrQualityConfig(),qr_search_config=QrSearchConfig.from_json(args.qr_search_config))
    return engine


def build_app(args):
    engine = build_engine(args)
    manager = GeofenceConfigManager(args.geofence_config, on_activate=engine.replace_geofence)
    return create_app(
        engine, MODULE / "web", config_manager=manager,
        robot_control=getattr(engine, "robot_control", None),
    )


def main(argv=None):
    args = parse_args(argv)
    require_websocket_runtime()
    urls = access_urls(args.host, args.port)
    print(json.dumps({"mode": "live" if args.live else "demo", "urls": urls}, ensure_ascii=False), flush=True)
    uvicorn.run(build_app(args), host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
