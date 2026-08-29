"""Behavior tests for the dashboard server CLI and access URLs."""

import unittest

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
