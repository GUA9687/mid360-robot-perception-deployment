"""Behavior tests for the dashboard server CLI and access URLs."""

import unittest

try:
    from mid360_web_server import access_urls, build_engine, parse_args
except (ImportError, ModuleNotFoundError):
    try:
        from work.mid360_web_server import access_urls, build_engine, parse_args
    except (ImportError, ModuleNotFoundError):
        access_urls = None
        build_engine = None
        parse_args = None


class WebServerTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(parse_args, "mid360_web_server is not implemented")

    def test_cli_defaults_to_lan_bind_and_requires_exactly_one_mode(self):
        """Catches a localhost-only default or ambiguous engine selection."""
        args = parse_args(["--demo"])

        self.assertEqual((args.host, args.port), ("0.0.0.0", 8766))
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


if __name__ == "__main__":
    unittest.main()
