# Mid-360 Robot Stop and QR Guidance Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add bottom-layer robot stop, Mid-360-assisted recovery to known floor QR codes, automatic QR handoff, and map/dropdown `Go to` controls to the existing monitoring dashboard.

**Architecture:** Keep perception, robot control, ROS transport, API, and UI in separate focused modules. A pure recovery coordinator consumes monitoring snapshots and robot telemetry; a long-lived strict-SSH JSONL bridge adapts existing robot ROS 2 topics/services without reimplementing navigation or chassis control. The dashboard selects only server-owned QR IDs, while actual stopping is always navigation cancel followed by the existing chassis `/disable` service.

**Tech Stack:** Python 3.13, NumPy 2.5.2, Shapely, FastAPI 0.141.1, Uvicorn 0.52.4, HTTPX 0.28.1, websockets 17.1, native HTML/CSS/JavaScript Canvas, robot-side Python 3.10 + ROS 2 Humble `rclpy`, `unittest`, Git worktrees.

## Global Constraints

- Work from an isolated `codex/robot-control-guidance` Git worktree; do not edit the dirty main checkout.
- Preserve the user-created `work/config/mount_v2_geofence.json`, audit JSONL, and backup JSON as site data; copy them into the worktree only for live validation and never include them in feature commits unless the user explicitly requests it.
- Do not use robot HTTP 8060/8090, the vendor configuration webpage, or `_backend.exe` for stop or navigation.
- All seven QR targets are server-owned constants in `training_map`; `/api/robot/goto` accepts only `code_id`, never arbitrary coordinates.
- Use `/slam/move_base/move_control` for every target, including QR13 `(0,0,0)`; do not use `/pose_nav` or fabricate a nonzero yaw.
- Bottom stop is `MoveCtrl ctrl_type=0` followed by the global ROS 2 `/disable` service provided by `/juxie_chassis`; recovery requires explicit `/enable`.
- Keep current robot `auto_enable=true`; normal `/disable` does not restart the chassis node.
- First release supports only robots already initialized by a floor QR; return `COLD_START_UNSUPPORTED` instead of moving after a QR-less restart.
- Publish external measurements to `/livox_location` at no more than 5 Hz, only while Mid-360 tracking is stable and the active control state requires it.
- Detect QR handoff from fresh `/agv/result`, not `/location.score` alone.
- Do not add `display_name` to the existing `tracking` snapshot contract.
- Existing demo/live monitoring, geofence editing, site-map API, and one-time page alarm behavior remain compatible.
- Demo mode must never open SSH or access the robot.
- Live movement validation remains low-speed and incremental; no robot motion occurs before offline tests, stationary bridge checks, stationary stop/enable checks, and fresh preflight gates pass.

---

## File Structure

### New files

- `work/mid360_qr_targets.py` — immutable seven-target QR registry and JSON contract.
- `work/test_mid360_qr_targets.py` — registry validation, exact coordinates, and unknown-ID tests.
- `work/mid360_robot_control.py` — pure control states, telemetry/observation dataclasses, recovery coordinator, stop/handoff/arrival logic.
- `work/test_mid360_robot_control.py` — deterministic state-machine and failure-path tests using a fake bridge.
- `work/mid360_robot_bridge_protocol.py` — bounded JSONL command/telemetry schema validation shared by Windows and robot-side bridge.
- `work/test_mid360_robot_bridge_protocol.py` — malformed/bool/nonfinite/oversized protocol tests.
- `work/robot_motion/mid360_ros2_bridge.py` — ROS 2 Humble adapter for telemetry, external pose, `region_reloc`, `MoveCtrl`, `/disable`, and `/enable`.
- `work/test_mid360_ros2_bridge.py` — import-safe pure helper and fake ROS adapter tests without requiring ROS 2 on Windows.
- `work/mid360_robot_bridge.py` — strict-host-key long-lived SSH subprocess, heartbeat, reader/writer lifecycle, and latest telemetry store.
- `work/test_mid360_robot_bridge.py` — fake-process tests for SSH arguments, JSONL flow, EOF, timeout, and clean shutdown.
- `work/test_mid360_robot_control_integration.py` — engine/control/API integration and automatic ALARM stop tests.

### Modified files

- `work/mid360_monitoring_engine.py` — attach a coordinator, pass monitoring observations, trigger automatic ALARM stop, and append `robot_control` snapshots.
- `work/mid360_web_api.py` — QR list, robot status, goto, stop, and enable routes.
- `work/mid360_web_server.py` — CLI paths/host-key alias/remote script options and demo/live coordinator construction.
- `work/test_mid360_monitoring_engine.py` — snapshot compatibility and alarm-to-stop behavior.
- `work/test_mid360_web_api.py` — robot HTTP contract and rejection cases.
- `work/test_mid360_web_server.py` — demo isolation and live option validation.
- `work/test_mid360_web_assets.py` — QR/control regions replace the old “next stage” prohibition.
- `work/web/index.html` — robot-control panel, QR select, Go to, stop, enable, and legend entry.
- `work/web/app.js` — QR fetch/drawing/hit testing, selection synchronization, control requests, and control-state rendering.
- `work/web/styles.css` — QR target/control state visuals and responsive controls.
- `PROJECT_STATUS.md` — final implemented/validated state and limitations.
- `task_plan.md`, `findings.md`, `progress.md` — persistent Phase 13 status and evidence.

---

### Task 1: Immutable QR Target Registry

**Files:**
- Create: `work/mid360_qr_targets.py`
- Create: `work/test_mid360_qr_targets.py`

**Interfaces:**
- Produces: `QrTarget(code_id: str, label: str, x_m: float, y_m: float, yaw_rad: float)`.
- Produces: immutable `QR_TARGETS` tuple of `QrTarget` values in UI order QR13, QR12, QR11, QR14, QR17, QR18, QR21.
- Produces: `get_qr_target(code_id: str) -> QrTarget` and `qr_targets_payload() -> dict`.

- [ ] **Step 1: Write failing exact-registry and validation tests**

```python
class QrTargetTests(unittest.TestCase):
    def test_registry_has_exact_audited_coordinates_and_origin(self):
        targets = {target.code_id: target for target in QR_TARGETS}
        self.assertEqual(len(targets), 7)
        self.assertEqual(
            (targets["00000013"].x_m, targets["00000013"].y_m, targets["00000013"].yaw_rad),
            (0.0, 0.0, 0.0),
        )
        self.assertEqual((targets["00000017"].x_m, targets["00000017"].y_m), (-2.0, -2.0))

    def test_lookup_rejects_unknown_non_string_and_boolean_ids(self):
        for value in ("00009999", 13, True, None):
            with self.assertRaises((KeyError, TypeError, ValueError)):
                get_qr_target(value)

    def test_payload_is_json_safe_and_returns_copies(self):
        first = qr_targets_payload()
        first["targets"][0]["x_m"] = 99.0
        self.assertEqual(qr_targets_payload()["targets"][0]["x_m"], 0.0)
```

- [ ] **Step 2: Run tests to verify RED**

Run: `python -m unittest work.test_mid360_qr_targets -v`

Expected: FAIL because `work.mid360_qr_targets` does not exist.

- [ ] **Step 3: Implement the immutable registry**

```python
@dataclass(frozen=True, slots=True)
class QrTarget:
    code_id: str
    label: str
    x_m: float
    y_m: float
    yaw_rad: float = 0.0

QR_TARGETS = (
    QrTarget("00000013", "QR13 · 原点", 0.0, 0.0),
    QrTarget("00000012", "QR12", 0.0, -1.0),
    QrTarget("00000011", "QR11", 0.0, -2.0),
    QrTarget("00000014", "QR14", -1.0, -2.0),
    QrTarget("00000017", "QR17", -2.0, -2.0),
    QrTarget("00000018", "QR18", -2.0, -1.0),
    QrTarget("00000021", "QR21", 0.0, 1.0),
)
```

Validate finite scalar values at module load, reject duplicate IDs, and return a fresh dict/list payload with schema `mid360-qr-targets-v1` and frame `training_map`.

- [ ] **Step 4: Run target and full baseline tests**

Run: `python -m unittest work.test_mid360_qr_targets -v`

Expected: PASS.

Run: `python -m unittest discover -s work -p "test_*.py"`

Expected: all existing tests plus new QR tests PASS.

- [ ] **Step 5: Commit**

```powershell
git add work/mid360_qr_targets.py work/test_mid360_qr_targets.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: add audited QR target registry"
```

### Task 2: Pure Recovery and Stop State Machine

**Files:**
- Create: `work/mid360_robot_control.py`
- Create: `work/test_mid360_robot_control.py`

**Interfaces:**
- Consumes: `QrTarget` and `get_qr_target()` from Task 1.
- Produces: `RobotControlState`, `LocalizationSource`, `StopReason` string enums.
- Produces: `RobotTelemetry`, `MonitoringObservation`, `RobotControlConfig`, and `RobotControlSnapshot` frozen dataclasses.
- Produces: `RobotRecoveryCoordinator(bridge, effective_contains, config: RobotControlConfig | None = None)` with `request_goto`, `request_stop`, `request_enable`, `observe`, and `snapshot`.

- [ ] **Step 1: Write failing state transition tests with a fake bridge**

```python
class FakeBridge:
    def __init__(self):
        self.commands = []
        self.telemetry = RobotTelemetry.ready(
            timestamp=10.0, xy=(0.0, 0.5), theta=0.0,
            location_score=0.7, chassis_enabled=True,
        )
    def send(self, command, **payload):
        self.commands.append((command, payload))

def tracking_observation(timestamp=10.0, xy=(0.0, 0.5), safety="INSIDE"):
    return MonitoringObservation(
        timestamp=timestamp, tracking_state="TRACKING", training_xy=xy,
        speed_mps=0.0, safety_state=safety, lidar_online=True,
    )

class RobotRecoveryCoordinatorTests(unittest.TestCase):
    def test_goto_precheck_starts_external_guidance_and_uses_move_control_target(self):
        bridge = FakeBridge()
        control = RobotRecoveryCoordinator(bridge, effective_contains=lambda _xy: True)
        control.observe(tracking_observation())
        accepted = control.request_goto("00000021", now=10.6)
        self.assertTrue(accepted.accepted)
        self.assertEqual(control.snapshot().state, "EXTERNAL_GUIDANCE")
        self.assertIn(("goto", {"code_id": "00000021", "pose": [0.0, 1.0, 0.0]}), bridge.commands)

    def test_alarm_and_manual_stop_share_cancel_then_disable_path(self):
        bridge = FakeBridge()
        control = RobotRecoveryCoordinator(bridge, effective_contains=lambda _xy: True)
        control.observe(tracking_observation())
        control.request_goto("00000021", now=10.6)
        bridge.commands.clear()
        control.request_stop(StopReason.MANUAL, now=10.7)
        self.assertEqual(bridge.commands, [("stop_navigation", {}), ("disable", {})])
        bridge.telemetry = dataclasses.replace(
            bridge.telemetry, timestamp=10.8, chassis_enabled=False, chassis_speed_mps=0.0
        )
        control.observe(tracking_observation(timestamp=10.8))
        self.assertEqual(control.snapshot().state, "STOPPED_DISABLED")

    def test_tracking_loss_during_guidance_stops_after_half_second(self):
        bridge = FakeBridge()
        control = RobotRecoveryCoordinator(bridge, effective_contains=lambda _xy: True)
        control.observe(tracking_observation())
        control.request_goto("00000021", now=10.6)
        bridge.commands.clear()
        control.observe(dataclasses.replace(
            tracking_observation(timestamp=11.0), tracking_state="COASTING"
        ))
        self.assertFalse(any(kind == "external_pose" for kind, _ in bridge.commands))
        control.observe(dataclasses.replace(
            tracking_observation(timestamp=11.51), tracking_state="LOST"
        ))
        self.assertEqual(bridge.commands[-2:], [("stop_navigation", {}), ("disable", {})])

    def test_fresh_consistent_known_qr_hands_off_without_canceling_navigation(self):
        bridge = FakeBridge()
        control = RobotRecoveryCoordinator(bridge, effective_contains=lambda _xy: True)
        control.observe(tracking_observation())
        control.request_goto("00000021", now=10.6)
        for when in (10.8, 11.1):
            bridge.telemetry = dataclasses.replace(
                bridge.telemetry, timestamp=when, detected_qr_id="00000012",
                detected_qr_xy=(0.01, -1.01), qr_detected_at=when,
            )
            control.observe(tracking_observation(timestamp=when, xy=(0.0, -1.0)))
        self.assertEqual(control.snapshot().state, "QR_FINE_NAV")
        self.assertIn(("stop_external_pose", {}), bridge.commands)
        self.assertNotIn(("stop_navigation", {}), bridge.commands)
        self.assertNotIn(("disable", {}), bridge.commands)

    def test_qr_lidar_conflict_cancels_and_disables(self):
        bridge = FakeBridge()
        control = RobotRecoveryCoordinator(bridge, effective_contains=lambda _xy: True)
        control.observe(tracking_observation())
        control.request_goto("00000021", now=10.6)
        bridge.telemetry = dataclasses.replace(
            bridge.telemetry, timestamp=10.8, detected_qr_id="00000012",
            detected_qr_xy=(0.8, -1.0), qr_detected_at=10.8,
        )
        control.observe(tracking_observation(timestamp=10.8, xy=(0.0, -1.0)))
        self.assertEqual(control.snapshot().error, "QR_LIDAR_CONFLICT")
        self.assertEqual(bridge.commands[-2:], [("stop_navigation", {}), ("disable", {})])
```

- [ ] **Step 2: Run tests to verify RED**

Run: `python -m unittest work.test_mid360_robot_control -v`

Expected: FAIL because control types and coordinator are absent.

- [ ] **Step 3: Implement typed states and input validation**

```python
class RobotControlState(StrEnum):
    DISCONNECTED = "DISCONNECTED"
    READY = "READY"
    PRECHECK = "PRECHECK"
    EXTERNAL_GUIDANCE = "EXTERNAL_GUIDANCE"
    QR_HANDOFF = "QR_HANDOFF"
    QR_FINE_NAV = "QR_FINE_NAV"
    ARRIVED = "ARRIVED"
    STOPPING = "STOPPING"
    STOPPED_DISABLED = "STOPPED_DISABLED"
    STOP_FAILED = "STOP_FAILED"
    FAILED = "FAILED"

@dataclass(frozen=True, slots=True)
class MonitoringObservation:
    timestamp: float
    tracking_state: str
    training_xy: tuple[float, float] | None
    speed_mps: float | None
    safety_state: str
    lidar_online: bool
```

Reject booleans/nonfinite numbers, timestamp regressions, unknown safety/tracking states, stale telemetry, and unknown QR IDs.

- [ ] **Step 4: Implement state transitions and command order**

Use a lock around public methods. `request_stop()` must be idempotent and send `stop_navigation` then `disable`; `request_enable()` must require no ALARM, no active navigation, zero/stale upstream command, and safe VCU telemetry. `observe()` sends at most one external pose per 0.2 seconds, stops sending immediately on tracking uncertainty, confirms stop within 2 seconds, and evaluates QR handoff/arrival from fresh post-command evidence only.

- [ ] **Step 5: Run focused tests and inspect the exact command trace**

Run: `python -m unittest work.test_mid360_robot_control -v`

Expected: PASS, including command-order and idempotency tests.

- [ ] **Step 6: Commit**

```powershell
git add work/mid360_robot_control.py work/test_mid360_robot_control.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: add robot recovery control state machine"
```

### Task 3: Bounded JSONL Protocol and Robot-Side ROS 2 Bridge

**Files:**
- Create: `work/mid360_robot_bridge_protocol.py`
- Create: `work/test_mid360_robot_bridge_protocol.py`
- Create: `work/robot_motion/mid360_ros2_bridge.py`
- Create: `work/test_mid360_ros2_bridge.py`

**Interfaces:**
- Produces: `encode_message(kind: str, payload: dict) -> bytes` and `decode_message(line: bytes | str, *, max_bytes=8192) -> dict`.
- Produces robot commands: `heartbeat`, `external_pose`, `region_reloc`, `goto`, `stop_navigation`, `disable`, `enable`, `shutdown`.
- Produces telemetry event with exact keys `kind`, `seq`, `monotonic`, `location`, `move_state`, `cmd_vel`, `chassis`, `vcu_safety`, and `detected_qr`.
- Robot script accepts injected `RosAdapter` in tests and imports `rclpy` only inside `RclpyRosAdapter`/`main`.

- [ ] **Step 1: Write failing protocol and pure bridge tests**

```python
class BridgeProtocolTests(unittest.TestCase):
    def test_round_trip_is_single_line_bounded_json(self):
        encoded = encode_message("external_pose", {"x": 1.0, "y": -2.0, "theta": 0.2, "score": 0.95})
        self.assertTrue(encoded.endswith(b"\n"))
        self.assertEqual(decode_message(encoded)["kind"], "external_pose")

    def test_rejects_unknown_kind_boolean_number_nonfinite_and_oversize(self):
        bad_lines = (
            b"\n",
            b"[]\n",
            b'{"kind":"unknown"}\n',
            b'{"kind":"external_pose","x":true,"y":0,"theta":0,"score":0.95}\n',
            b'{"kind":"external_pose","x":NaN,"y":0,"theta":0,"score":0.95}\n',
            b"{" + b"x" * 8192 + b"}\n",
        )
        for line in bad_lines:
            with self.assertRaises(ValueError):
                decode_message(line)

class RobotBridgeLoopTests(unittest.TestCase):
    def test_eof_while_active_stops_navigation_then_disables(self):
        adapter = FakeRosAdapter(active=True)
        run_bridge(io.BytesIO(b""), io.BytesIO(), adapter, clock=FakeClock())
        self.assertEqual(adapter.calls[-2:], [("stop_navigation",), ("disable",)])
```

- [ ] **Step 2: Run tests to verify RED**

Run: `python -m unittest work.test_mid360_robot_bridge_protocol work.test_mid360_ros2_bridge -v`

Expected: FAIL because both modules are missing.

- [ ] **Step 3: Implement protocol validation**

Use UTF-8 JSON objects only, one line per message, 8 KiB maximum, stable allowed-kind sets, integer non-boolean sequence values, finite scalars, exact pose lengths, and no unknown command fields. Never log private keys or passwords.

- [ ] **Step 4: Implement import-safe bridge loop and ROS adapter boundary**

```python
class RosAdapter(Protocol):
    def telemetry(self) -> dict: raise NotImplementedError
    def publish_external_pose(self, x: float, y: float, theta: float, score: float) -> None: raise NotImplementedError
    def region_reloc(self, x: float, y: float, theta: float) -> None: raise NotImplementedError
    def goto(self, x: float, y: float, theta: float) -> int: raise NotImplementedError
    def stop_navigation(self) -> int: raise NotImplementedError
    def disable(self) -> bool: raise NotImplementedError
    def enable(self) -> bool: raise NotImplementedError
```

The concrete adapter subscribes `/location`, `/agv/result`, `/move_state`, `/cmd_vel`, `/t4b/state`, and `/vcu_safety`; publishes `/livox_location` and `/region_reloc`; calls `MoveCtrl` and Trigger services. On stdin EOF, heartbeat timeout over 0.75 seconds while active, or unhandled exception while active, call navigation stop then `/disable` before exit.

- [ ] **Step 5: Verify on Windows without ROS and compile on the robot without running it**

Run: `python -m unittest work.test_mid360_robot_bridge_protocol work.test_mid360_ros2_bridge -v`

Expected: PASS without importing `rclpy` at module import time.

Later live compile command (Task 9): `python3 -m py_compile /opt/tetraelc/applet/mid360_monitor/mid360_ros2_bridge.py`.

- [ ] **Step 6: Commit**

```powershell
git add work/mid360_robot_bridge_protocol.py work/test_mid360_robot_bridge_protocol.py work/robot_motion/mid360_ros2_bridge.py work/test_mid360_ros2_bridge.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: add bounded robot ROS bridge protocol"
```

### Task 4: Strict-SSH Bridge Client and Control Coordinator Wiring

**Files:**
- Create: `work/mid360_robot_bridge.py`
- Create: `work/test_mid360_robot_bridge.py`
- Modify: `work/mid360_robot_control.py`
- Modify: `work/test_mid360_robot_control.py`

**Interfaces:**
- Produces: `SshRobotBridgeConfig(host, user, key_path, known_hosts_path, host_key_alias, remote_script_path, heartbeat_s=0.25, telemetry_timeout_s=0.75)`.
- Produces: `SshRobotBridgeClient.start()`, `.stop()`, `.send(kind, **payload)`, `.latest_telemetry()`, `.healthy`.
- Consumes strict SSH executable injection for tests and real `ssh.exe` in live mode.

- [ ] **Step 1: Write failing SSH argument/lifecycle tests**

```python
class SshRobotBridgeClientTests(unittest.TestCase):
    def test_command_uses_key_only_strict_host_check_and_alias(self):
        client = SshRobotBridgeClient(config, popen_factory=fake_popen)
        client.start()
        args = fake_popen.calls[0]
        self.assertIn("BatchMode=yes", args)
        self.assertIn("PasswordAuthentication=no", args)
        self.assertIn("StrictHostKeyChecking=yes", args)
        self.assertIn("HostKeyAlias=192.168.2.123", args)
        self.assertNotIn("tc123456", " ".join(args))

    def test_telemetry_reader_keeps_latest_copy_and_marks_timeout_unhealthy(self):
        process = FakeProcess(stdout_lines=[encode_message("telemetry", TELEMETRY)])
        clock = FakeClock(20.0)
        client = SshRobotBridgeClient(config, popen_factory=lambda *_args, **_kw: process, clock=clock)
        client.start()
        process.wait_until_stdout_consumed()
        received = client.latest_telemetry()
        received["location"]["x"] = 99.0
        self.assertNotEqual(client.latest_telemetry()["location"]["x"], 99.0)
        clock.advance(0.76)
        self.assertFalse(client.healthy)

    def test_stop_closes_stdin_waits_and_terminates_only_owned_process(self):
        process = FakeProcess(stdout_lines=[])
        client = SshRobotBridgeClient(config, popen_factory=lambda *_args, **_kw: process)
        client.start()
        client.stop()
        self.assertTrue(process.stdin.closed)
        self.assertEqual(process.wait_timeouts, [2.0])
        self.assertEqual(process.unrelated_termination_attempts, 0)
```

- [ ] **Step 2: Run tests to verify RED**

Run: `python -m unittest work.test_mid360_robot_bridge -v`

Expected: FAIL because the SSH client is missing.

- [ ] **Step 3: Implement the owned long-lived SSH process**

Construct an argument array without a shell. Pin identity, known-hosts file, host-key alias, connect timeout, server-alive interval, and server-alive count. Use one writer lock, one stdout reader thread, one bounded latest telemetry value, and one heartbeat thread. Never enumerate or terminate unrelated SSH processes.

- [ ] **Step 4: Integrate bridge telemetry/commands with coordinator**

Convert protocol telemetry into `RobotTelemetry`. Keep state-machine decisions in `mid360_robot_control.py`; the SSH client only transports validated messages. Ensure API thread, monitor thread, and bridge reader cannot mutate the same dict without copy/lock ownership.

- [ ] **Step 5: Run focused tests**

Run: `python -m unittest work.test_mid360_robot_bridge work.test_mid360_robot_control -v`

Expected: PASS with no real subprocess or network access.

- [ ] **Step 6: Commit**

```powershell
git add work/mid360_robot_bridge.py work/test_mid360_robot_bridge.py work/mid360_robot_control.py work/test_mid360_robot_control.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: connect recovery control through strict SSH"
```

### Task 5: Monitoring Engine Integration and Automatic ALARM Stop

**Files:**
- Modify: `work/mid360_monitoring_engine.py`
- Modify: `work/test_mid360_monitoring_engine.py`
- Create: `work/test_mid360_robot_control_integration.py`

**Interfaces:**
- `DemoMonitoringEngine(config_path, events_path, update_hz=10.0, robot_control=None)` uses a deterministic no-network demo controller when omitted.
- `LiveMonitoringEngine(config_path, events_path, rotation_training_from_ground, translation_training_from_ground, *, background_model=None, ground_transform=None, frame_source_factory=None, prior_source=None, site_map=None, robot_control=None)` accepts an injected coordinator without creating SSH in observation-only tests.
- Every snapshot adds top-level `robot_control`; existing `tracking` remains unchanged.

- [ ] **Step 1: Write failing snapshot and ALARM stop tests**

```python
def test_demo_snapshot_adds_control_contract_without_robot_access(self):
    snapshot = engine.step(0.0)
    self.assertEqual(snapshot["robot_control"]["connection"], "DEMO")
    self.assertNotIn("display_name", snapshot["tracking"])

def test_live_alarm_calls_unified_stop_once(self):
    control = FakeControl()
    with tempfile.TemporaryDirectory() as directory:
        engine = DemoMonitoringEngine(
            PRODUCTION_CONFIG,
            Path(directory) / "events.jsonl",
            robot_control=control,
        )
        engine.step(8.0)
        engine.step(8.31)
        engine.step(8.60)
    self.assertEqual(control.stop_reasons, ["GEOFENCE_ALARM"])
```

- [ ] **Step 2: Run tests to verify RED**

Run: `python -m unittest work.test_mid360_monitoring_engine work.test_mid360_robot_control_integration -v`

Expected: FAIL because snapshots do not contain `robot_control` and the engine does not observe/control ALARM.

- [ ] **Step 3: Add coordinator hooks without coupling tracker internals**

After building the tracking/safety snapshot, construct a `MonitoringObservation`, call `robot_control.observe(observation)`, and attach `robot_control.snapshot().to_dict()`. Trigger `request_stop(GEOFENCE_ALARM)` only on active alarm transition; repeated frames are idempotent in both engine and coordinator.

- [ ] **Step 4: Verify demo never creates live SSH**

Patch `subprocess.Popen` to raise in the demo test and require the demo engine to start, step, and stop successfully.

- [ ] **Step 5: Run focused and full tests**

Run: `python -m unittest work.test_mid360_monitoring_engine work.test_mid360_robot_control_integration -v`

Run: `python -m unittest discover -s work -p "test_*.py"`

Expected: all PASS.

- [ ] **Step 6: Commit**

```powershell
git add work/mid360_monitoring_engine.py work/test_mid360_monitoring_engine.py work/test_mid360_robot_control_integration.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: connect alarms to robot stop coordinator"
```

### Task 6: Robot and QR Web API

**Files:**
- Modify: `work/mid360_web_api.py`
- Modify: `work/test_mid360_web_api.py`
- Modify: `work/mid360_web_server.py`
- Modify: `work/test_mid360_web_server.py`

**Interfaces:**
- `create_app(engine, web_directory, config_manager=None, robot_control=None)`.
- `GET /api/qr-points`, `GET /api/robot/status`, `POST /api/robot/goto`, `POST /api/robot/stop`, `POST /api/robot/enable`.
- Live CLI adds `--robot-host-key-alias` and `--robot-bridge-script`; demo ignores all robot paths.

- [ ] **Step 1: Replace the old no-robot-routes test with failing contract tests**

```python
def test_qr_points_and_robot_routes_use_coordinator(self):
    control = FakeControl()
    app = create_app(engine, web, robot_control=control)
    with TestClient(app) as client:
        qrs = client.get("/api/qr-points")
        goto = client.post("/api/robot/goto", json={"code_id": "00000013"})
        stop = client.post("/api/robot/stop", json={"reason": "MANUAL"})
        enable = client.post("/api/robot/enable")
    self.assertEqual(qrs.json()["targets"][0]["code_id"], "00000013")
    self.assertEqual(control.calls, [("goto", "00000013"), ("stop", "MANUAL"), ("enable",)])

def test_goto_rejects_coordinates_unknown_ids_and_missing_control(self):
    app_with_control = create_app(engine, web, robot_control=FakeControl())
    app_without_control = create_app(engine, web, robot_control=None)
    with TestClient(app_with_control) as client:
        coordinates = client.post("/api/robot/goto", json={"x": 0.0, "y": 0.0, "yaw": 0.0})
        unknown = client.post("/api/robot/goto", json={"code_id": "00009999"})
    with TestClient(app_without_control) as client:
        unavailable = client.post("/api/robot/goto", json={"code_id": "00000013"})
    self.assertIn(coordinates.status_code, (400, 422))
    self.assertEqual(unknown.status_code, 400)
    self.assertEqual(unavailable.status_code, 503)
```

- [ ] **Step 2: Run API/server tests to verify RED**

Run: `python -m unittest work.test_mid360_web_api work.test_mid360_web_server -v`

Expected: FAIL because robot/QR routes and live bridge CLI options are absent.

- [ ] **Step 3: Implement narrow routes and error mapping**

Return `202 Accepted` for accepted commands, `400` for invalid/blocked commands, `409` for an already active conflicting task, and `503` when live control is unavailable. Never accept user-supplied target coordinates. `GET /api/robot/status` returns a copy.

- [ ] **Step 4: Build demo and live coordinators in the server factory**

Demo uses a deterministic no-network controller. Live constructs `SshRobotBridgeClient` and `RobotRecoveryCoordinator` with the current effective-geofence predicate. Validate key, known-hosts, and bridge script paths only in live mode.

- [ ] **Step 5: Run API/server tests**

Run: `python -m unittest work.test_mid360_web_api work.test_mid360_web_server -v`

Expected: PASS; existing site-map/geofence/WebSocket routes remain PASS.

- [ ] **Step 6: Commit**

```powershell
git add work/mid360_web_api.py work/test_mid360_web_api.py work/mid360_web_server.py work/test_mid360_web_server.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: expose bounded QR robot control API"
```

### Task 7: QR Map Markers and Right-Side Robot Controls

**Files:**
- Modify: `work/web/index.html`
- Modify: `work/web/app.js`
- Modify: `work/web/styles.css`
- Modify: `work/test_mid360_web_assets.py`

**Interfaces:**
- Consumes `/api/qr-points` once and `snapshot.robot_control` continuously.
- Produces DOM IDs `qrTargetSelect`, `gotoRobot`, `emergencyStop`, `enableRobot`, `robotControlState`, `localizationSource`, `activeTarget`, `controlMessage`.

- [ ] **Step 1: Write failing served-asset tests**

```python
def test_dashboard_exposes_qr_selection_and_explicit_control_buttons(self):
    parser.feed(page.text)
    self.assertTrue({
        "qrTargetSelect", "gotoRobot", "emergencyStop", "enableRobot",
        "robotControlState", "localizationSource", "controlMessage",
    } <= parser.ids)
    self.assertNotIn("急停与 Goto 尚未接入", page.text)

def test_script_contains_qr_hit_testing_and_id_only_goto(self):
    script = (WORK / "web" / "app.js").read_text(encoding="utf-8")
    self.assertIn('/api/qr-points', script)
    self.assertIn('JSON.stringify({code_id:', script)
    self.assertNotIn('JSON.stringify({x:', script)
```

- [ ] **Step 2: Run asset tests to verify RED**

Run: `python -m unittest work.test_mid360_web_assets -v`

Expected: FAIL because the control panel and QR interactions do not exist.

- [ ] **Step 3: Add semantic control markup and responsive styling**

Replace the dashed `next-stage` panel with a `robot-control-panel`. Use a native `<select>`, one primary Go to button, an always-visible red stop button, and an explicit enable button. Keep existing industrial dark palette and make states readable at 390 px width.

- [ ] **Step 4: Add QR fetch, rendering, and bidirectional selection**

Extend `state` with `qrPoints`, `selectedQrId`, and loading state. Include QR positions in map bounds. Draw diamond markers and labels; selected and active targets use different rings. On canvas pointerdown, when not editing the fence, hit-test QR markers within 14 px and update the select. Select changes highlight the map but do not call any command.

- [ ] **Step 5: Add bounded command actions and status rendering**

```javascript
async function gotoSelected(){
  const codeId=state.selectedQrId;
  if(!codeId)return controlMessage("请选择二维码",true);
  await json("/api/robot/goto",{method:"POST",body:JSON.stringify({code_id:codeId})});
  controlMessage("Go to 请求已接受");
}
```

Use backend `can_goto`, `can_stop`, and `can_enable` flags to set disabled states. HTTP acceptance is not arrival; render asynchronous state from WebSocket. Fence edit mode disables QR hit testing but leaves markers visible.

- [ ] **Step 6: Run asset/API tests and JavaScript syntax check**

Run: `python -m unittest work.test_mid360_web_assets work.test_mid360_web_api -v`

Run: `node --check work/web/app.js`

Expected: PASS.

- [ ] **Step 7: Commit**

```powershell
git add work/web/index.html work/web/app.js work/web/styles.css work/test_mid360_web_assets.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: add QR map and robot controls"
```

### Task 8: End-to-End Simulation, Regression, and Browser QA

**Files:**
- Modify: `work/test_mid360_robot_control_integration.py`
- Modify: `work/test_mid360_monitoring_engine.py`
- Modify: `work/test_mid360_web_api.py`
- Modify: `work/test_mid360_web_assets.py`

**Interfaces:**
- End-to-end fake bridge scenario covers `READY → EXTERNAL_GUIDANCE → QR_HANDOFF → QR_FINE_NAV → ARRIVED`.
- Failure scenarios cover `ALARM`, tracking loss, bridge timeout, QR conflict, stale old `finish`, and cold start.

- [ ] **Step 1: Add failing end-to-end scenario tests**

Create a deterministic timeline with a fake bridge: stable track, goto QR21, 5 Hz external pose, two QR12 detections, injection stop without navigation cancel, fresh QR21 detection, fresh `finish`, Mid-360 within 0.25 m, and stationary confirmation. Assert exact state sequence and no `/disable` on normal arrival.

- [ ] **Step 2: Add failing full failure-matrix tests**

Assert each failure produces the required reason and command ordering. Explicitly assert `COLD_START_UNSUPPORTED` never sends goto, relocation, external pose, enable, or velocity commands.

- [ ] **Step 3: Run tests, implement only missing integration glue, and rerun**

Run: `python -m unittest work.test_mid360_robot_control_integration -v`

Expected RED before glue, then PASS after minimal fixes.

- [ ] **Step 4: Run complete verification**

Run: `python -m unittest discover -s work -p "test_*.py"`

Run: `python -m py_compile work/mid360_qr_targets.py work/mid360_robot_control.py work/mid360_robot_bridge_protocol.py work/mid360_robot_bridge.py work/robot_motion/mid360_ros2_bridge.py work/mid360_monitoring_engine.py work/mid360_web_api.py work/mid360_web_server.py`

Run: `node --check work/web/app.js`

Expected: all tests PASS, both compile checks PASS.

- [ ] **Step 5: Start demo server and perform real-browser QA**

Run the worktree demo on a non-production port such as 8876. Verify desktop and 390×844 layouts, QR marker/select bidirectional interaction, no command on selection, demo Go to state flow, stop/enable buttons, fence-edit click precedence, alarm display, and zero browser console errors. Stop only the owned demo process afterward.

- [ ] **Step 6: Commit**

```powershell
git add work/test_mid360_robot_control_integration.py work/test_mid360_monitoring_engine.py work/test_mid360_web_api.py work/test_mid360_web_assets.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "test: cover robot guidance end to end"
```

### Task 9: Robot Deployment, Stationary Gates, Low-Speed Live Validation, and Handoff

**Files:**
- Modify: `PROJECT_STATUS.md`
- Modify: `task_plan.md`
- Modify: `findings.md`
- Modify: `progress.md`
- Create locally for evidence: `outputs/pointcloud/mount_v2_robot_control_guidance_validation.json`

**Interfaces:**
- Deploys the exact committed `work/robot_motion/mid360_ros2_bridge.py` to `/opt/tetraelc/applet/mid360_monitor/mid360_ros2_bridge.py` after hash verification.
- Uses the dedicated strict SSH key and `HostKeyAlias=192.168.2.123` for `172.20.0.47`.

- [ ] **Step 1: Re-read plan and verify the live preflight without motion**

Require: strict host fingerprint match, robot identity `cstipc`, Task/Standby, `/vcu_safety` clear, current velocity zero, `/juxie_chassis` diff2, `/disable` and `/enable` service types, `/slam/move_base/move_control`, `/location`, `/agv/result`, `/livox_location`, Mid-360 ROS 1 point cloud rate, dashboard tracking `TRACKING`, and no current `ALARM`.

- [ ] **Step 2: Deploy bridge recoverably and compile only**

Resolve `/opt/tetraelc/applet/mid360_monitor` exactly. If the target exists, copy it to a timestamped sibling backup after verifying the target path. Transfer to a sibling temporary file, verify SHA-256 against the committed local file, atomically rename, set owner/mode, and run `python3 -m py_compile`. Do not restart the robot stack.

- [ ] **Step 3: Start bridge read-only and verify telemetry/heartbeat**

Start through the actual SSH client with no active target. Confirm fresh `/location`, `/move_state`, `/t4b/state`, `/vcu_safety`, no external-pose publications, no service calls, and clean stop on normal shutdown.

- [ ] **Step 4: Stationary bottom-stop and explicit-enable validation**

With the robot physically stationary and the area clear, call the webpage/manual stop path. Require navigation stop response, `/disable` success, `enabled=false`, internal chassis velocity zero, Mid-360 speed zero, and `STOPPED_DISABLED`. Then call explicit enable; require `enabled=true`, zero/stale upstream velocity, and continued physical stillness. If stop is not confirmed within 2 seconds, stop the validation and request manual power removal.

- [ ] **Step 5: Stationary external-position convergence validation**

Do not move. Compare Mid-360 `training_map` position with robot `/location`. For discrepancy ≤0.50 m, publish gated 5 Hz `/livox_location`; require internal position convergence without jump or rejection. For discrepancy >0.50 m, require stable Mid-360 for 1.0 s and zero speed before one `region_reloc`, then require ≤0.30 m convergence within 1.0 s. Stop external publication afterward.

- [ ] **Step 6: Low-speed QR guidance and automatic handoff**

Choose the nearest valid QR target inside the current effective fence; prefer QR21 or QR13 based on current robot position, never invent a target. Run one short low-speed `Go to`. Record state sequence, external-pose rate, internal/external discrepancy, fresh `/agv/result` IDs, automatic handoff, move state, Mid-360 target distance, chassis speed, safety states, and stop path availability. Require no physical-fence exit.

- [ ] **Step 7: Validate automatic ALARM stop without driving outside the physical fence**

Use a temporary in-memory/test geofence around a stationary or already-safe robot, as in the prior alarm validation. Trigger `ALARM`, require one unified stop request and bottom `/disable`, then restore the user’s production geofence bytes/hash. Do not overwrite the user’s saved fence with repository defaults.

- [ ] **Step 8: Save evidence and update project docs**

Write a bounded JSON validation report with timestamps, versions, file hashes, state sequences, command results, positions, QR events, stop confirmation, and limitations. Update the four project documents with exact evidence and the next step. Do not store passwords, private keys, or raw credential material.

- [ ] **Step 9: Final verification and commit documentation**

Run the complete test/compile/JS suite again after documentation changes. Run `git diff --check`, scan changed files for secrets, inspect staged paths, and commit only intended code/docs; keep live geofence site-data changes outside commits.

```powershell
git add PROJECT_STATUS.md task_plan.md findings.md progress.md
git -c user.name=Codex -c user.email=codex@localhost commit -m "docs: validate robot QR guidance"
```

- [ ] **Step 10: Merge locally and restart the formal live service**

Use `superpowers:finishing-a-development-branch`. After all verifications pass, fast-forward `main` locally from the clean feature worktree, rerun the full suite on `main`, stop only the existing owned 8766 server process, and start the new formal live server. Verify one listener, HTTP health, WebSocket snapshot, QR/control UI, live robot status, and no unintended command on startup. Do not push a remote branch unless explicitly requested.

---

## Plan Self-Review Checklist

- [x] Every design-spec section maps to at least one task.
- [x] No task depends on arbitrary map-coordinate input.
- [x] QR13 always uses `MoveCtrl`, not `/pose_nav`.
- [x] Stop always reaches `/disable`; alarm recovery never auto-enables.
- [x] Demo cannot open SSH.
- [x] External pose cannot initialize a QR-less cold start.
- [x] QR handoff uses fresh `/agv/result` and consistency, not score alone.
- [x] Normal arrival does not disable the chassis.
- [x] All movement follows stationary/offline gates.
- [x] Every executable plan step and code snippet contains exact names, values, and assertions.
