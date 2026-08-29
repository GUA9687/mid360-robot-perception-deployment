import importlib.util
import contextlib
import io
import inspect
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np


WORK_DIRECTORY = Path(__file__).resolve().parent
VIEWER_PATH = WORK_DIRECTORY / "mid360_rerun_viewer.py"


class Mid360RerunViewerCliTests(unittest.TestCase):
    def load_module(self):
        self.assertTrue(VIEWER_PATH.exists(), "viewer CLI module is missing")
        spec = importlib.util.spec_from_file_location("mid360_rerun_viewer", VIEWER_PATH)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def test_cli_rejects_rrd_mode_without_output_path_without_importing_rerun(self):
        """Catches attempting RRD logging without a destination or eager Rerun imports."""
        module = self.load_module()
        self.assertNotIn("rerun", sys.modules)
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                module.parse_args(["--sequence", "frames.npz", "--mode", "rrd"])
        self.assertNotIn("rerun", sys.modules)

    def test_cli_rejects_native_output_and_invalid_positive_settings(self):
        """Catches conflicting visualization flags and non-positive window/update settings."""
        module = self.load_module()
        invalid_arguments = [
            ["--sequence", "frames.npz", "--mode", "native", "--output-rrd", "out.rrd"],
            ["--sequence", "frames.npz", "--mode", "rrd", "--output-rrd", "out.rrd", "--window-ms", "0"],
            ["--sequence", "frames.npz", "--mode", "rrd", "--output-rrd", "out.rrd", "--dense-every", "0"],
        ]
        for argv in invalid_arguments:
            with self.subTest(argv=argv):
                with contextlib.redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit):
                        module.parse_args(argv)

    def test_cli_accepts_offline_rrd_and_defaults_to_safe_finite_playback(self):
        """Catches losing required offline inputs or changing documented defaults."""
        module = self.load_module()
        args = module.parse_args(["--sequence", "frames.npz", "--mode", "rrd", "--output-rrd", "out.rrd"])

        self.assertEqual(args.sequence, Path("frames.npz"))
        self.assertEqual(args.mode, "rrd")
        self.assertEqual(args.window_ms, 500.0)
        self.assertEqual(args.dense_every, 5)
        self.assertEqual(args.max_frames, 0)

    def test_cli_rejects_missing_mode_and_unbounded_live_rrd(self):
        """Catches ambiguous visualization selection and unbounded live RRD recording."""
        module = self.load_module()
        invalid_arguments = [
            ["--sequence", "frames.npz"],
            ["--mode", "rrd", "--output-rrd", "out.rrd"],
        ]
        for argv in invalid_arguments:
            with self.subTest(argv=argv):
                with contextlib.redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit):
                        module.parse_args(argv)

    def test_cli_accepts_live_native_and_web_routes(self):
        """Catches accidentally disallowing the documented no-sequence live routes."""
        module = self.load_module()
        for mode in ("native", "web"):
            with self.subTest(mode=mode):
                args = module.parse_args(["--mode", mode])
                self.assertIsNone(args.sequence)
                self.assertEqual(args.mode, mode)

    def test_cli_selects_tracker_backend_explicitly(self):
        """Catches tracker v2 silently replacing or being replaced by the baseline."""
        module = self.load_module()

        baseline = module.parse_args(["--mode", "native"])
        upgraded = module.parse_args(
            ["--mode", "native", "--tracker", "stonesoup-v2"]
        )

        self.assertEqual(baseline.tracker, "alpha-beta-v1")
        self.assertEqual(upgraded.tracker, "stonesoup-v2")

    def test_geofence_requires_explicit_tracker_v2_and_accepts_alarm_paths(self):
        """Catches geofence activation without the identity-aware tracker or output paths."""
        module = self.load_module()
        config = Path("work/config/mount_v2_geofence.json")
        args = module.parse_args(
            [
                "--mode",
                "native",
                "--tracker",
                "stonesoup-v2",
                "--geofence-config",
                str(config),
                "--alarm-events",
                "events.jsonl",
            ]
        )

        self.assertEqual(args.geofence_config, config)
        self.assertEqual(args.alarm_events, Path("events.jsonl"))
        with self.assertRaises(SystemExit):
            module.parse_args(
                ["--mode", "native", "--geofence-config", str(config)]
            )
        with self.assertRaises(SystemExit):
            module.parse_args(
                [
                    "--mode",
                    "native",
                    "--tracker",
                    "stonesoup-v2",
                    "--disable-robot-tracking",
                    "--geofence-config",
                    str(config),
                ]
            )

    def test_geofence_summary_exposes_final_web_snapshot(self):
        """Catches a successful alarm run returning no machine-readable final safety state."""
        module = self.load_module()
        self.assertEqual(
            module.geofence_summary(None, None),
            {"geofence_enabled": False, "geofence": None},
        )
        alarm = SimpleNamespace(
            current=SimpleNamespace(as_dict=lambda: {"safety_state": "NEAR_BOUNDARY"})
        )

        actual = module.geofence_summary(object(), alarm)

        self.assertTrue(actual["geofence_enabled"])
        self.assertEqual(actual["geofence"]["safety_state"], "NEAR_BOUNDARY")

    def test_bounded_frames_does_not_pull_one_item_beyond_max_frames(self):
        """Catches a live limit reading and decoding one unnecessary next TCPROS message."""
        module = self.load_module()
        pulled = []

        def source():
            for index in range(5):
                pulled.append(index)
                yield index

        self.assertTrue(hasattr(module, "bounded_frames"), "bounded_frames is missing")
        actual = list(module.bounded_frames(source(), 2))

        self.assertEqual(actual, [0, 1])
        self.assertEqual(pulled, [0, 1])

    def test_visualization_summary_labels_grpc_web_and_rrd_endpoints_separately(self):
        """Catches publishing a gRPC URI as though it were the local web-viewer URL."""
        module = self.load_module()
        rrd_args = SimpleNamespace(mode="rrd", output_rrd=Path("capture.rrd"), web_port=9090, rerun_exe=None)
        native_args = SimpleNamespace(mode="native", output_rrd=None, web_port=9090, rerun_exe=Path("C:/tools/rerun.exe"))
        web_args = SimpleNamespace(mode="web", output_rrd=None, web_port=9191, rerun_exe=Path("C:/tools/rerun.exe"))

        self.assertTrue(hasattr(module, "visualization_summary"), "visualization_summary is missing")
        self.assertEqual(
            module.visualization_summary(rrd_args, None),
            {
                "rrd": "capture.rrd", "bind": None, "rerun_exe": None,
                "grpc_uri": None, "web_url": None, "web_port": None,
            },
        )
        self.assertEqual(
            module.visualization_summary(native_args, "rerun+http://127.0.0.1:9876/proxy"),
            {
                "rrd": None, "bind": "127.0.0.1", "rerun_exe": "C:\\tools\\rerun.exe",
                "grpc_uri": "rerun+http://127.0.0.1:9876/proxy", "web_url": None, "web_port": None,
            },
        )
        self.assertEqual(
            module.visualization_summary(web_args, "rerun+http://127.0.0.1:9876/proxy"),
            {
                "rrd": None, "bind": "127.0.0.1", "rerun_exe": "C:\\tools\\rerun.exe",
                "grpc_uri": "rerun+http://127.0.0.1:9876/proxy",
                "web_url": "http://127.0.0.1:9191",
                "web_port": 9191,
            },
        )

    def test_playback_bound_summary_distinguishes_archive_limit_and_live_limit(self):
        """Catches summaries hiding whether recording is archive-bounded or explicitly frame-bounded."""
        module = self.load_module()
        self.assertTrue(hasattr(module, "playback_bound_summary"), "playback_bound_summary is missing")

        self.assertEqual(
            module.playback_bound_summary(SimpleNamespace(sequence=Path("frames.npz"), max_frames=0)),
            {"frame_limit": None, "source_bound": "all_saved_frames"},
        )
        self.assertEqual(
            module.playback_bound_summary(SimpleNamespace(sequence=Path("frames.npz"), max_frames=7)),
            {"frame_limit": 7, "source_bound": "max_frames"},
        )
        self.assertEqual(
            module.playback_bound_summary(SimpleNamespace(sequence=None, max_frames=7)),
            {"frame_limit": 7, "source_bound": "max_frames"},
        )

    @staticmethod
    def service_args(mode, no_open_browser=False):
        return SimpleNamespace(
            mode=mode,
            rerun_exe=Path("C:/tools/rerun.exe"),
            grpc_port=9876,
            web_port=9090,
            no_open_browser=no_open_browser,
            output_rrd=None,
        )

    def test_rerun_cli_commands_are_loopback_only_and_have_required_mode_flags(self):
        """Catches a listener bound beyond loopback or missing native/web CLI safety flags."""
        module = self.load_module()
        self.assertTrue(hasattr(module, "build_rerun_command"), "build_rerun_command is missing")

        native = module.build_rerun_command(self.service_args("native"))
        web_open = module.build_rerun_command(self.service_args("web"))
        web_serve = module.build_rerun_command(self.service_args("web", no_open_browser=True))

        required = ["--bind", "127.0.0.1", "--port", "9876", "--memory-limit", "75%", "--server-memory-limit", "1GiB", "--hide-welcome-screen", "--expect-data-soon"]
        self.assertEqual(native[:1], ["C:\\tools\\rerun.exe"])
        for token in required:
            self.assertIn(token, native)
        self.assertNotIn("--web-viewer", native)
        self.assertNotIn("--serve-web", native)
        self.assertIn("--web-viewer", web_open)
        self.assertIn("--web-viewer-port", web_open)
        self.assertIn("9090", web_open)
        self.assertIn("--serve-web", web_serve)
        self.assertNotIn("--web-viewer", web_serve)
        self.assertNotIn("0.0.0.0", native + web_open + web_serve)

    def test_project_rerun_cli_accepts_built_command_flags_in_help_mode(self):
        """Catches mock-only CLI flag tests accepting options rejected by bundled Rerun."""
        module = self.load_module()
        self.assertTrue(hasattr(module, "build_rerun_command"), "build_rerun_command is missing")
        for argv in (("--mode", "native"), ("--mode", "web", "--no-open-browser")):
            args = module.parse_args(list(argv))
            command = module.build_rerun_command(args) + ["--help"]
            completed = subprocess.run(
                command,
                cwd=WORK_DIRECTORY.parent,
                capture_output=True,
                text=True,
                timeout=15,
                check=False,
            )
            with self.subTest(mode=args.mode):
                self.assertEqual(completed.returncode, 0, completed.stderr)
                self.assertNotIn("unexpected argument", completed.stderr.lower())

    def test_parser_restricts_service_to_loopback_and_validates_native_executable(self):
        """Catches an exposed bind option or an unvalidated Rerun executable path."""
        module = self.load_module()
        for argv in (
            ["--mode", "native", "--bind", "0.0.0.0"],
            ["--mode", "native", "--rerun-exe", "does-not-exist.exe"],
        ):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    module.parse_args(argv)
        self.assertIn("--grpc-port", inspect.getsource(module.parse_args), "--grpc-port is missing")
        args = module.parse_args(["--mode", "web", "--grpc-port", "9988"])
        self.assertEqual(args.grpc_port, 9988)
        self.assertEqual(args.rerun_exe, WORK_DIRECTORY / "tools" / "rerun-0.36.3" / "rerun.exe")

    def test_tcp_readiness_times_out_by_condition_without_fixed_sleep(self):
        """Catches continuing before loopback gRPC is ready or waiting with an unconditional sleep."""
        module = self.load_module()
        self.assertTrue(hasattr(module, "wait_for_tcp_ready"), "wait_for_tcp_ready is missing")
        attempts = []
        times = iter([0.0, 0.0, 0.1, 0.2])

        def connect(address, timeout):
            attempts.append((address, timeout))
            raise OSError("not ready")

        with self.assertRaises(TimeoutError):
            module.wait_for_tcp_ready(
                "127.0.0.1", 9876, timeout_seconds=0.2, poll_seconds=0.0,
                connect=connect, monotonic=lambda: next(times), sleep=lambda _: None,
            )
        self.assertGreaterEqual(len(attempts), 2)
        self.assertTrue(all(address == ("127.0.0.1", 9876) for address, _ in attempts))

    def test_configure_uses_external_cli_then_connects_grpc_without_python_server_calls(self):
        """Catches reintroducing Python spawn/serve calls instead of the owned loopback CLI process."""
        module = self.load_module()
        self.assertTrue(hasattr(module, "build_rerun_command"), "external CLI support is missing")
        source = inspect.getsource(module._configure_rerun)
        self.assertNotIn("rr.spawn", source)
        self.assertNotIn("rr.serve_grpc", source)
        self.assertNotIn("rr.serve_web_viewer", source)

    def test_owned_child_cleanup_terminates_a_running_process(self):
        """Catches finite playback or Ctrl+C leaving an owned Rerun listener running."""
        module = self.load_module()
        self.assertTrue(hasattr(module, "stop_owned_process"), "stop_owned_process is missing")

        class Child:
            def __init__(self):
                self.terminated = False
                self.waited = False

            def poll(self):
                return None

            def terminate(self):
                self.terminated = True

            def wait(self, timeout):
                self.waited = True

        child = Child()
        module.stop_owned_process(child)
        self.assertTrue(child.terminated)
        self.assertTrue(child.waited)

    def test_runtime_cleanup_closes_source_then_disconnects_before_child_termination(self):
        """Catches severing the gRPC sink before the SDK can flush, or skipping child cleanup on disconnect error."""
        module = self.load_module()
        self.assertTrue(hasattr(module, "cleanup_runtime"), "cleanup_runtime is missing")

        for disconnect_error in (None, RuntimeError("disconnect failed")):
            events = []

            class Source:
                def close(self):
                    events.append("source.close")

            class Rerun:
                def disconnect(self):
                    events.append("rr.disconnect")
                    if disconnect_error is not None:
                        raise disconnect_error

            class Child:
                def poll(self):
                    return None

                def terminate(self):
                    events.append("child.terminate")

                def wait(self, timeout):
                    events.append("child.wait")

            with self.subTest(disconnect_error=disconnect_error):
                module.cleanup_runtime(Source(), Rerun(), Child())
                self.assertEqual(events, ["source.close", "rr.disconnect", "child.terminate", "child.wait"])

    def test_configure_terminates_owned_child_when_connect_grpc_raises(self):
        """Catches a child listener leak when SDK connection fails before _configure_rerun returns it."""
        module = self.load_module()
        events = []

        class Child:
            def poll(self):
                return None

            def terminate(self):
                events.append("child.terminate")

            def wait(self, timeout):
                events.append("child.wait")

        class Rerun:
            def init(self, *args, **kwargs):
                events.append("rr.init")

            def connect_grpc(self, uri):
                events.append("rr.connect_grpc")
                raise RuntimeError("injected connect failure")

        with self.assertRaisesRegex(RuntimeError, "injected connect failure"):
            module._configure_rerun(
                self.service_args("native"),
                Rerun(),
                popen_factory=lambda command: Child(),
                readiness_waiter=lambda host, port: events.append("ready"),
            )
        self.assertEqual(events, ["rr.init", "ready", "rr.connect_grpc", "child.terminate", "child.wait"])

    def test_tracking_cli_requires_paired_seed_and_valid_parameters(self):
        """Catches half-specified seeds and unsafe tracking thresholds."""
        module = self.load_module()
        base = ["--sequence", "frames.npz", "--mode", "rrd", "--output-rrd", "out.rrd"]
        invalid = [
            base + ["--initial-robot-x", "1.0"],
            base + ["--initial-robot-y", "1.0"],
            base + ["--robot-gate-m", "0"],
            base + ["--robot-grid-m", "nan"],
            base + ["--robot-max-missed", "-1"],
        ]
        for argv in invalid:
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    module.parse_args(argv)

        with contextlib.redirect_stderr(io.StringIO()):
            try:
                args = module.parse_args(
                    base
                    + [
                        "--initial-robot-x",
                        "-1.4",
                        "--initial-robot-y",
                        "-1.6",
                        "--robot-gate-m",
                        "0.6",
                        "--robot-max-missed",
                        "7",
                        "--robot-grid-m",
                        "0.2",
                    ]
                )
            except SystemExit:
                self.fail("tracking CLI options are not implemented")
        self.assertEqual((args.initial_robot_x, args.initial_robot_y), (-1.4, -1.6))
        self.assertEqual(args.robot_gate_m, 0.6)
        self.assertEqual(args.robot_max_missed, 7)
        self.assertEqual(args.robot_grid_m, 0.2)

    def test_tracking_setup_uses_motion_seed_and_disabled_mode_needs_no_file(self):
        """Catches starting Rerun before validating the explicit tracking seed."""
        module = self.load_module()
        self.assertTrue(
            hasattr(module, "resolve_tracking_setup"),
            "resolve_tracking_setup is not implemented",
        )
        with tempfile.TemporaryDirectory() as directory:
            motion_path = Path(directory) / "motion.json"
            motion_path.write_text(
                json.dumps(
                    {"after_move": {"center_median_xyz_m": [-1.4, -1.6, 0.8]}}
                ),
                encoding="utf-8",
            )
            args = module.parse_args(
                [
                    "--sequence",
                    "frames.npz",
                    "--mode",
                    "rrd",
                    "--output-rrd",
                    "out.rrd",
                    "--motion-json",
                    str(motion_path),
                ]
            )
            config, initial_xy = module.resolve_tracking_setup(args)
            self.assertTrue(np.allclose(initial_xy, [-1.4, -1.6]))
            self.assertEqual(config.window_seconds, 0.5)

            missing = Path(directory) / "missing.json"
            args.motion_json = missing
            with self.assertRaisesRegex(ValueError, "initial robot"):
                module.resolve_tracking_setup(args)
            args.disable_robot_tracking = True
            self.assertEqual(module.resolve_tracking_setup(args), (None, None))

    def test_rerun_logger_logs_tracking_layers_and_clears_stale_measurements(self):
        """Catches missing robot layers or carried-forward points during coasting."""
        module = self.load_module()
        for name in ("TrackState", "RobotTrackResult", "RobotFrameOutput"):
            self.assertTrue(hasattr(module, name), f"Viewer tracking import {name} is missing")
        events = []

        class Radius:
            @staticmethod
            def ui_points(value):
                return ("radius", value)

        class FakeRerun:

            def set_time(self, timeline, sequence):
                events.append(("time", timeline, sequence))

            def log(self, path, value, **kwargs):
                events.append(("log", path, value, kwargs))

            @staticmethod
            def Points3D(points, **kwargs):
                return ("Points3D", np.asarray(points).copy(), kwargs)

            @staticmethod
            def Boxes3D(**kwargs):
                return ("Boxes3D", kwargs)

            @staticmethod
            def LineStrips3D(points, **kwargs):
                return ("LineStrips3D", np.asarray(points).copy(), kwargs)

            @staticmethod
            def Scalars(value):
                return ("Scalars", value)

            @staticmethod
            def Clear(recursive=False):
                return ("Clear", recursive)

        FakeRerun.Radius = Radius

        def output(state, points=True):
            has_position = state is not module.TrackState.LOST
            track = module.RobotTrackResult(
                state=state,
                position_xyz=np.array([1.0, 2.0, 0.8]) if has_position else None,
                velocity_xy=np.array([0.3, 0.4]),
                extent_xyz=np.array([0.4, 0.6, 1.2]) if has_position else None,
                current_points_xyz=(
                    np.array([[1.0, 2.0, 0.8]]) if points else np.empty((0, 3))
                ),
                candidate_count=2,
                association_distance_m=0.1 if points else None,
                hit_count=3,
                missed_frames=0 if points else 1,
            )
            return module.RobotFrameOutput(
                track=track,
                candidates=(),
                compensated_points_xyz=(
                    np.array([[1.0, 2.0, 0.8]]) if points else np.empty((0, 3))
                ),
            )

        logger = module.RerunLogger(FakeRerun(), {}, {}, trajectory_limit=3)
        base_args = (
            0,
            10,
            np.zeros((1, 3)),
            np.zeros((2, 3)),
            np.zeros((1, 3)),
            1.0,
            True,
        )
        logger.log_frame(*base_args, robot_output=output(module.TrackState.TRACKING))
        tracked_paths = {event[1] for event in events if event[0] == "log"}
        for path in (
            "world/robot/current_points",
            "world/robot/box",
            "world/robot/center",
            "world/robot/trajectory",
            "world/robot/compensated_500ms",
            "diagnostics/robot_track_state_code",
            "diagnostics/robot_speed_mps",
        ):
            self.assertIn(path, tracked_paths)

        events.clear()
        logger.log_frame(
            *base_args,
            robot_output=output(module.TrackState.COASTING, points=False),
        )
        clear_paths = {
            event[1]
            for event in events
            if event[0] == "log" and event[2][0] == "Clear"
        }
        self.assertIn("world/robot/current_points", clear_paths)
        self.assertIn("world/robot/box", clear_paths)
        self.assertIn("world/robot/compensated_500ms", clear_paths)

    def test_tracking_summary_distinguishes_enabled_and_disabled_runs(self):
        """Catches final JSON omitting whether robot tracking actually ran."""
        module = self.load_module()
        self.assertTrue(
            hasattr(module, "tracking_summary"),
            "tracking_summary is not implemented",
        )
        self.assertTrue(
            hasattr(module, "RobotTrackingMetrics"),
            "tracking metrics are not imported by the Viewer",
        )
        disabled = SimpleNamespace(disable_robot_tracking=True)
        enabled = SimpleNamespace(disable_robot_tracking=False)
        metrics = module.RobotTrackingMetrics()

        self.assertEqual(
            module.tracking_summary(disabled, None, None),
            {
                "robot_tracking_enabled": False,
                "robot_initial_xy_m": None,
                "robot_tracking": None,
            },
        )
        actual = module.tracking_summary(enabled, metrics, np.array([1.0, 2.0]))
        self.assertTrue(actual["robot_tracking_enabled"])
        self.assertEqual(actual["robot_initial_xy_m"], [1.0, 2.0])
        self.assertEqual(actual["robot_tracking"]["total_frames"], 0)


if __name__ == "__main__":
    unittest.main()
