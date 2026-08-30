"""Behavior tests for the dashboard server CLI and access URLs."""

import unittest
from pathlib import Path
import tempfile
from types import SimpleNamespace
from unittest import mock

try:
    from mid360_web_server import access_urls, build_engine, parse_args, require_websocket_runtime
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_web_server import access_urls, build_engine, parse_args, require_websocket_runtime
    except (ImportError, ModuleNotFoundError):
        access_urls = None
        build_engine = None
        parse_args = None
        require_websocket_runtime = None


class WebServerTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(parse_args, "mid360_web_server is not implemented")

    def test_cli_defaults_to_lan_bind_and_requires_exactly_one_mode(self):
        """Catches a localhost-only default or ambiguous engine selection."""
        args = parse_args(["--demo"])

        self.assertEqual((args.host, args.port), ("0.0.0.0", 8766))
        self.assertEqual(args.robot_host_key_alias, "192.168.2.123")
        self.assertEqual(args.robot_bridge_script, "/opt/tetraelc/applet/mid360_monitor/mid360_ros2_bridge.py")
        self.assertTrue(args.guidance_config.name.endswith("external_guidance.json"))
        self.assertTrue(args.qr_search_config.name.endswith("qr_search.json"))
        self.assertTrue(args.robot_reference_calibration.name.endswith("robot_reference_calibration.json"))
        with self.assertRaises(SystemExit):
            parse_args([])
        with self.assertRaises(SystemExit):
            parse_args(["--demo", "--live"])

    def test_access_urls_include_loopback_and_unique_lan_addresses(self):
        """Catches startup output hiding how phones or other PCs reach the service."""
        urls = access_urls("0.0.0.0", 8766, addresses=["192.168.2.125", "10.0.0.4", "192.168.2.125"])

        self.assertEqual(
            urls,
            [
                "http://127.0.0.1:8766",
                "http://10.0.0.4:8766",
                "http://192.168.2.125:8766",
            ],
        )

    def test_demo_factory_builds_engine_without_robot_or_radar_access(self):
        """Catches demo startup accidentally constructing live external sources."""
        args = parse_args(["--demo"])
        engine = build_engine(args)

        self.assertEqual(engine.source, "demo")
        self.assertIsNone(engine.store.latest())

    def test_live_cli_accepts_explicit_uncalibrated_candidate_mode(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            paths = [root / name for name in ("background", "ground", "map", "key", "known")]
            for path in paths:
                path.write_text("x", encoding="utf-8")
            args = parse_args([
                "--live",
                "--background", str(paths[0]),
                "--ground-transform", str(paths[1]),
                "--map-transform", str(paths[2]),
                "--robot-key", str(paths[3]),
                "--robot-known-hosts", str(paths[4]),
                "--robot-reference-calibration", "none",
            ])

        self.assertIsNone(args.robot_reference_calibration)

    def test_live_factory_forwards_host_key_alias_to_prior_source(self):
        args=SimpleNamespace(
            demo=False,geofence_config="fence",events="events",background="background",
            ground_transform="ground",map_transform="map",master_uri="master",
            publisher_node="publisher",topic="topic",robot_host="172.20.0.47",
            robot_key="key",robot_known_hosts="known",robot_host_key_alias="192.168.2.123",
            robot_bridge_script="/remote/bridge.py",guidance_config="guidance",qr_search_config="qr-search",
            robot_reference_calibration="reference",
        )
        engine=mock.MagicMock();engine._config_lock=mock.MagicMock();engine._monitor.effective_polygon=mock.MagicMock();engine.rotation="rotation";engine.translation="translation"
        controller=mock.MagicMock();bridge=mock.MagicMock();prior_source=mock.MagicMock();prior_factory=mock.MagicMock(return_value=prior_source)
        with mock.patch.object(build_engine.__globals__["LiveMonitoringEngine"],"from_paths",return_value=engine) as from_paths, mock.patch.dict(build_engine.__globals__,{"SshRobotBridgeClient":mock.MagicMock(return_value=bridge),"SshRobotBridgeConfig":mock.MagicMock(),"BridgeRobotPriorSource":prior_factory,"ExternalGuidanceController":mock.MagicMock(return_value=controller),"GuidanceConfig":mock.MagicMock(),"QrQualityConfig":mock.MagicMock(),"QrSearchConfig":mock.MagicMock(),"RobotRecoveryCoordinator":mock.MagicMock()}):
            self.assertIs(build_engine(args),engine)
        self.assertEqual(from_paths.call_args.kwargs["robot_host_key_alias"],"192.168.2.123")
        self.assertEqual(from_paths.call_args.kwargs["robot_reference_calibration_path"],"reference")
        prior_factory.assert_called_once_with(bridge,"rotation","translation")
        self.assertIs(engine.prior_source,prior_source)

    def test_server_refuses_to_start_without_a_websocket_runtime(self):
        """Catches HTTP working while every real browser WebSocket receives a 404."""
        with self.assertRaisesRegex(RuntimeError, "WebSocket runtime"):
            require_websocket_runtime(finder=lambda _name: None)

        self.assertEqual(
            require_websocket_runtime(
                finder=lambda name: object() if name == "websockets" else None
            ),
            "websockets",
        )


if __name__ == "__main__":
    unittest.main()
