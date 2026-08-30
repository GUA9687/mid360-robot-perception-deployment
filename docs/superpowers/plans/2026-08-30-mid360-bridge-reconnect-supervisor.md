# Mid-360 Control Bridge Reconnect Supervisor Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add a generation-safe, fail-closed SSH control-bridge supervisor that reconnects without restarting LiDAR/web processing and never replays motion, goto, QR search, or enable state.

**Architecture:** `SshRobotBridgeClient` owns one supervisor thread and one current SSH generation. Pure snapshot/backoff/safety helpers make decisions testable; generation-bound reader/heartbeat workers cannot mutate a replacement connection. The robot-side bridge exits on heartbeat timeout even while idle, and reconnect generations become usable only after three disabled/zero/VCU-safe telemetry samples.

**Tech Stack:** Python 3.11, `threading`, `subprocess`, dataclasses/`StrEnum`, existing JSONL bridge protocol, FastAPI/WebSocket snapshot, vanilla JavaScript UI, ROS 2 robot-side Python bridge, `unittest`.

## Global Constraints

- Formal port 8766 remains unchanged until all offline and candidate-port 8876 acceptance gates pass.
- Disconnect handling clears desired velocity before process cleanup or reconnect.
- No generation may inherit desired velocity, velocity sequence, goto, QR search, or enable state.
- Supervisor never sends `enable`, `goto`, `external_pose`, or any non-zero velocity.
- Reconnect becomes usable only after 3 consecutive samples with `connected=true`, `chassis_enabled=false`, all cmd/odom linear/angular speeds `<=0.01`, and `vcu_safe=true`.
- Initial connection reflects the robot state without automatically disabling it; generations after a prior ONLINE state must pass the reconnect safety gate.
- Retry delays are exactly `0.5, 1.0, 2.0, 5.0 s`, capped at `5.0 s`; successful ONLINE resets the sequence.
- Heartbeat period is `0.25 s`, telemetry timeout `0.75 s`, connect grace `6.0 s`, and supervisor poll period `0.10 s`.
- Robot-side heartbeat timeout applies while both active and idle.
- Runtime geofence, audit, backups, SSH keys, known_hosts, robot IP, Windows routes, WLAN, SLAM, LiDAR host, and chassis `auto_enable` are out of scope.
- All production behavior follows RED -> GREEN TDD; no implementation change precedes its failing test.
- User selected inline execution; do not dispatch subagents.

---

### Task 1: Supervisor Contracts, Backoff, and Safety Gate

**Files:**
- Create: `work/mid360_bridge_supervisor.py`
- Create: `work/test_mid360_bridge_supervisor.py`

**Interfaces:**
- Produces `BridgeSupervisorState(StrEnum)` values `STOPPED`, `CONNECTING`, `WAITING_TELEMETRY`, `WAITING_SAFE_TELEMETRY`, `ONLINE`, `BACKOFF`.
- Produces `BridgeDisconnectReason(StrEnum)` values `PROCESS_EXITED`, `PIPE_BROKEN`, `TELEMETRY_STALE`, `CONNECT_TIMEOUT`, `PROTOCOL_EOF`, `APPLICATION_STOP`.
- Produces immutable `BridgeSupervisorSnapshot` with `state`, `generation`, `reconnect_count`, `consecutive_safe_samples`, `retry_in_s`, `last_disconnect_reason`, `last_connected_at`, and `last_telemetry_age_s`, plus `to_dict()`.
- Produces `ReconnectBackoff.next_delay()` and `.reset()`.
- Produces `ReconnectSafetyGate.observe(telemetry) -> bool` and `.reset()`.

- [x] **Step 1: Write RED contract, backoff, and safety-gate tests**

Add tests that instantiate the missing types and require:

```python
def test_backoff_is_exact_and_resets():
    value=ReconnectBackoff((.5,1.0,2.0,5.0))
    self.assertEqual([value.next_delay() for _ in range(6)],[.5,1.0,2.0,5.0,5.0,5.0])
    value.reset();self.assertEqual(value.next_delay(),.5)

def test_reconnect_gate_requires_three_consecutive_disabled_zero_safe_samples():
    gate=ReconnectSafetyGate(required_samples=3,speed_limit=.01)
    self.assertFalse(gate.observe(telemetry(enabled=False,vcu=True)))
    self.assertFalse(gate.observe(telemetry(enabled=False,vcu=True)))
    self.assertTrue(gate.observe(telemetry(enabled=False,vcu=True)))
    self.assertEqual(gate.consecutive_safe_samples,3)

def test_reconnect_gate_resets_on_enabled_motion_disconnect_or_vcu_fault():
    unsafe=[
        telemetry(enabled=True),telemetry(cmd=.011),telemetry(odom=.011),
        telemetry(cmd_w=.011),telemetry(odom_w=.011),telemetry(vcu=False),
        telemetry(connected=False),
    ]
    for sample in unsafe:
        gate=ReconnectSafetyGate(3,.01);gate.observe(telemetry());gate.observe(telemetry())
        self.assertFalse(gate.observe(sample));self.assertEqual(gate.consecutive_safe_samples,0)
```

Also require enum values, snapshot immutability, finite non-negative `retry_in_s`/age validation, and `to_dict()` JSON-safe values.

- [x] **Step 2: Verify RED**

Run:

```powershell
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m unittest -v work.test_mid360_bridge_supervisor
```

Expected: import failure because `work.mid360_bridge_supervisor` does not exist.

- [x] **Step 3: Implement the pure contracts**

Implement strict validation:

```python
class ReconnectBackoff:
    def __init__(self,delays=(.5,1.0,2.0,5.0)):
        if tuple(delays)!=(.5,1.0,2.0,5.0):raise ValueError("unsupported reconnect backoff")
        self.delays=tuple(float(v) for v in delays);self.index=0
    def next_delay(self):
        value=self.delays[min(self.index,len(self.delays)-1)]
        self.index+=1;return value
    def reset(self):self.index=0
```

`ReconnectSafetyGate.observe()` must use all four speed fields and reset to zero on any unsafe sample. Do not import SSH/process code into this pure module.

- [x] **Step 4: Verify GREEN and regression**

Run the focused test and:

```powershell
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m unittest -q work.test_mid360_robot_control work.test_mid360_robot_bridge
```

Expected: all pass.

- [x] **Step 5: Commit**

```powershell
git add work/mid360_bridge_supervisor.py work/test_mid360_bridge_supervisor.py
git diff --cached --check
git commit -m "feat: define bridge reconnect policy"
```

---

### Task 2: Robot-Side Heartbeat Convergence While Idle

**Files:**
- Modify: `work/robot_motion/mid360_ros2_bridge.py`
- Modify: `work/test_mid360_ros2_bridge.py`

**Interfaces:**
- `run_bridge(input_stream, output_stream, adapter, *, heartbeat_timeout=.75, clock=time.monotonic, select_fn=select.select)` remains import-safe without ROS 2.
- Heartbeat timeout exits the bridge regardless of `adapter.active`.
- Existing active-manual-velocity cleanup remains zero then disable.

- [x] **Step 1: Write RED inactive-timeout and shutdown-cleanup tests**

Use an injected fake clock/select function so the test has no real 0.75-second wait:

```python
def test_idle_bridge_exits_after_heartbeat_timeout_without_disabling():
    adapter=FakeAdapter();adapter.active=False
    run_bridge(IdleInput(),io.BytesIO(),adapter,heartbeat_timeout=.75,
               clock=ScriptedClock([0.0,.4,.8]),select_fn=lambda *_: ([],[],[]))
    self.assertNotIn(("disable",),adapter.calls)

def test_active_bridge_timeout_still_zeroes_and_disables():
    adapter=FakeAdapter();adapter.active=True;adapter.velocity_deadline=1.0
    run_bridge(...)
    self.assertEqual(adapter.calls[-2:],[('velocity',0.0,0.0),('disable',)])
```

Add a heartbeat-within-deadline case proving one heartbeat refreshes the deadline and application `shutdown` remains a normal exit.

- [x] **Step 2: Verify RED**

Run the two new tests. Expected: inactive bridge never exits because current code guards timeout with `adapter.active` and lacks the injected seams.

- [x] **Step 3: Implement unconditional heartbeat timeout**

Change only the timeout condition and deterministic seams. The loop must break when `clock()-last_heartbeat > heartbeat_timeout` even if idle. Preserve the existing `finally` rule: zero/disable only when manual velocity was active; idle exit closes ROS resources without altering the chassis.

- [x] **Step 4: Verify GREEN, protocol, and compile**

Run:

```powershell
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m unittest -v work.test_mid360_ros2_bridge work.test_mid360_robot_bridge_protocol
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m py_compile work/robot_motion/mid360_ros2_bridge.py
```

- [x] **Step 5: Commit**

```powershell
git add work/robot_motion/mid360_ros2_bridge.py work/test_mid360_ros2_bridge.py
git diff --cached --check
git commit -m "fix: expire idle robot bridge heartbeats"
```

---

### Task 3: Generation-Safe Local Supervisor Lifecycle

**Files:**
- Modify: `work/mid360_robot_bridge.py`
- Modify: `work/test_mid360_robot_bridge.py`

**Interfaces:**
- Extends `SshRobotBridgeConfig` with exact validated defaults: `connect_grace_s=6.0`, `supervisor_poll_s=.10`, `backoff_s=(.5,1.0,2.0,5.0)`, `safe_samples=3`, `safe_speed_limit=.01`.
- `start()` starts one supervisor and returns immediately.
- `stop()` cancels supervisor/backoff and leaves state `STOPPED`.
- `supervisor_snapshot() -> BridgeSupervisorSnapshot`.
- Internal generation-bound methods accept `(generation, process)` explicitly: `_read_loop(generation,process)`, `_heartbeat_loop(generation,process)`, `_send_generation(generation,process,kind,**payload)`.

- [x] **Step 1: Replace the simple FakeProcess with controllable process fixtures**

Create `ControllableProcess` with blocking stdout queue, explicit `exit(code)`, recorded stdin frames, `poll/wait/terminate`, and a factory returning scripted processes. Create `eventually(predicate,timeout=1.0)` using condition polling only for thread scheduling, never for backoff timing.

- [x] **Step 2: Write RED initial lifecycle tests**

Require:

```python
client.start()
self.assertTrue(eventually(lambda: factory.calls==1))
self.assertEqual(client.supervisor_snapshot().state,"WAITING_TELEMETRY")
process.emit(telemetry_frame(enabled=True))
self.assertTrue(eventually(lambda: client.supervisor_snapshot().state=="ONLINE"))
self.assertNotIn(b'"kind":"disable"',process.stdin_bytes)
```

Also require idempotent `start()` and that the first generation number is 1.

- [x] **Step 3: Write RED reconnect/backoff tests**

Inject a `waiter(stop_event,delay)` that records delays and advances a fake clock. Force process exit and require one replacement generation, exact delay progression `.5,1,2,5,5`, reconnect count increments once per replacement after an ONLINE generation, and successful ONLINE resets the next delay to `.5`.

- [x] **Step 4: Write RED stale-telemetry and stop-cancellation tests**

Require an alive process with old `_received_at` to be torn down as `TELEMETRY_STALE`. While in BACKOFF call `stop()` and assert no further factory calls, supervisor state `STOPPED`, supervisor thread joined, and reconnect count unchanged for application stop.

- [x] **Step 5: Implement minimal supervisor ownership**

Implement one `_supervisor_loop()` that exclusively creates/replaces processes. Reader/heartbeat workers may signal a generation-local failure event but may not spawn. Clear `_telemetry` and `_received_at` when a generation ends. Keep stderr bounded/unexposed; do not add an unbounded stderr collector.

The generation cleanup order is exact:

```text
clear desired velocity under _data_lock
best-effort old-generation manual_velocity_stop
best-effort old-generation disable only for reconnect generations or uncertain active command
send shutdown/close stdin when possible
wait <=2 s
terminate and wait <=2 s if needed
join generation workers
enter BACKOFF unless application stop
```

- [x] **Step 6: Verify focused GREEN**

Run all bridge and supervisor tests repeatedly:

```powershell
1..10 | ForEach-Object {
  & 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m unittest -q work.test_mid360_robot_bridge work.test_mid360_bridge_supervisor
  if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
```

This repetition is a bounded thread-race check, not a substitute for assertions.

- [x] **Step 7: Commit**

```powershell
git add work/mid360_robot_bridge.py work/test_mid360_robot_bridge.py
git diff --cached --check
git commit -m "feat: supervise robot bridge generations"
```

---

### Task 4: Fail-Closed Motion and Reconnect Safety Gate

**Files:**
- Modify: `work/mid360_robot_bridge.py`
- Modify: `work/test_mid360_robot_bridge.py`
- Modify: `work/mid360_robot_control.py`
- Modify: `work/test_mid360_robot_control.py`

**Interfaces:**
- `set_manual_velocity()` succeeds only in `ONLINE` with fresh telemetry and stores no command otherwise.
- A generation failure atomically clears desired velocity before cleanup.
- Reconnect generation enters `WAITING_SAFE_TELEMETRY`; enabled/moving telemetry triggers only zero/disable.
- Three safe samples transition bridge to ONLINE.
- Coordinator already uses `STOP_FAILED/BRIDGE_TIMEOUT`; safe fresh reconnect converges to `STOPPED_DISABLED`.

- [x] **Step 1: Write RED no-replay and stale-generation tests**

Start generation 1 ONLINE, call `set_manual_velocity(.03,0)`, then break the process. Assert `_desired_velocity is None` before factory returns generation 2. Emit telemetry on the old process after generation 2 exists and prove it does not replace new telemetry or alter state. Inspect generation 2 stdin and require zero occurrences of non-zero `manual_velocity`.

- [x] **Step 2: Write RED non-ONLINE command rejection tests**

For `CONNECTING`, `WAITING_TELEMETRY`, `WAITING_SAFE_TELEMETRY`, `BACKOFF`, and `STOPPED`, require `set_manual_velocity()` to raise `RuntimeError("robot bridge is not safely online")`, leave desired velocity `None`, and write no frame.

- [x] **Step 3: Write RED reconnect safe-gate tests**

After a prior ONLINE generation fails, emit generation-2 samples:

1. enabled=true -> state remains WAITING_SAFE_TELEMETRY and zero/disable sent;
2. disabled but cmd=.02 -> remains waiting and counter resets;
3. VCU unsafe -> remains waiting and counter resets;
4. three disabled/zero/safe samples -> ONLINE.

Require supervisor itself never emits enable, goto, external_pose, or non-zero velocity.

- [x] **Step 4: Write RED coordinator convergence test**

Drive active direct control into bridge timeout and confirm `STOP_FAILED/BRIDGE_TIMEOUT`. Then supply two safe fresh samples and require no recovery; on the third safe sample require `STOPPED_DISABLED`, `error=None`, `can_enable=True`, `can_goto=False`.

- [x] **Step 5: Implement fail-closed gate and coordinator integration**

Use `ReconnectSafetyGate` from Task 1. Do not duplicate speed predicates. Initial generation may be ONLINE on its first valid telemetry; only `ever_online=True` replacement generations use the gate. Expose only safe telemetry to command eligibility while retaining diagnostic telemetry internally.

- [x] **Step 6: Verify focused/full GREEN**

Run bridge/control tests, then complete discovery. Require zero failures.

- [x] **Step 7: Commit**

```powershell
git add work/mid360_robot_bridge.py work/mid360_robot_control.py work/test_mid360_robot_bridge.py work/test_mid360_robot_control.py
git diff --cached --check
git commit -m "fix: prevent motion replay after bridge reconnect"
```

---

### Task 5: Snapshot, API, and Web Diagnostics

**Files:**
- Modify: `work/mid360_robot_control.py`
- Modify: `work/mid360_monitoring_engine.py`
- Modify: `work/web/index.html`
- Modify: `work/web/app.js`
- Modify: `work/test_mid360_robot_control.py`
- Modify: `work/test_mid360_monitoring_engine.py`
- Modify: `work/test_mid360_web_assets.py`

**Interfaces:**
- Adds `bridge_supervisor: dict` to `RobotControlSnapshot.to_dict()`.
- UI IDs: `bridgeSupervisorState`, `bridgeGeneration`, `bridgeReconnectCount`, `bridgeRetryIn`, `bridgeLastDisconnect`.
- Existing top-level monitor schema remains `mid360-monitor-snapshot-v1`.

- [x] **Step 1: Write RED snapshot/API tests**

Inject a fake bridge whose `supervisor_snapshot().to_dict()` returns fixed diagnostics. Require robot-control snapshot round-trip values, JSON-safe enum strings, finite retry/age values, and disabled controls for every state except ONLINE.

- [x] **Step 2: Write RED HTML/JS tests**

Require all five IDs, Chinese labels, rendering for ONLINE/BACKOFF/WAITING_SAFE_TELEMETRY, retry formatting to one decimal second, and no changes to QR selection behavior. Require that JS never enables buttons based solely on supervisor ONLINE; it must use server `can_*` fields.

- [x] **Step 3: Implement snapshot and UI**

Render compact rows in the existing robot command diagnostics section. Use `—` for absent reason/retry. Do not add authentication, new control routes, or manual reconnect buttons.

- [x] **Step 4: Verify focused/full and JS checks**

Run robot-control, monitoring, web assets/API tests; run full discovery and `node --check work/web/app.js`.

- [x] **Step 5: Commit**

```powershell
git add work/mid360_robot_control.py work/mid360_monitoring_engine.py work/web/index.html work/web/app.js work/test_mid360_robot_control.py work/test_mid360_monitoring_engine.py work/test_mid360_web_assets.py
git diff --cached --check
git commit -m "feat: display bridge reconnect diagnostics"
```

---

### Task 6: Full Offline Verification and Self-Review

**Files:**
- Modify: `PROJECT_STATUS.md`
- Modify: `task_plan.md`
- Modify: `findings.md`
- Modify: `progress.md`
- Create ignored evidence later: `outputs/pointcloud/phase15_bridge_reconnect_acceptance.json`

- [x] **Step 1: Run deterministic race and mutation checks**

Prove tests fail if each safety line is locally mutated: preserve desired velocity on disconnect, remove generation check, accept one safe sample, allow set velocity in BACKOFF, or retain `adapter.active` on the robot timeout. Restore production immediately after each expected failure.

- [x] **Step 2: Run complete verification**

```powershell
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m unittest discover -s work -p 'test_*.py'
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m compileall -q work
node --check work/web/app.js
git diff --check
```

Require zero failures. Scan added lines for secret-like literals. Confirm runtime geofence/audit/backups are absent from staged files.

- [x] **Step 3: Self-review against every design section**

Check lifecycle ownership, stop during backoff, process cleanup, stale generation rejection, no motion replay, reconnect safe gate, diagnostics, remote idle exit, test determinism, and unchanged out-of-scope files. Record every found issue in `progress.md` before fixing it with a RED test.

- [x] **Step 4: Update project documents and commit**

Record exact test count and offline acceptance without claiming live success. Commit documentation only after checks pass.

---

### Task 7: Candidate 8876 Three-Cycle Live Reconnect Acceptance

**Files:**
- Create ignored evidence: `outputs/pointcloud/phase15_bridge_reconnect_acceptance.json`
- Modify after evidence: `PROJECT_STATUS.md`, `task_plan.md`, `findings.md`, `progress.md`

- [x] **Step 1: Reconfirm no-motion preflight**

Require strict robot identity, TCP/22, bottom `enabled=false`, t4b cmd/odom linear/angular zero, VCU safe, formal 8766 still listening, LiDAR ONLINE, prior FRESH, TRACKING, INSIDE, alarm=false, and user runtime geofence unchanged by SHA-256.

- [x] **Step 2: Deploy matching robot-side bridge script**

Compare local/remote SHA first. Back up the current remote script, copy only `work/robot_motion/mid360_ros2_bridge.py`, verify SHA and `python3 -m py_compile`. Do not restart SLAM, LiDAR, chassis, or network services. Keep rollback path in the evidence.

- [x] **Step 3: Start branch live service on 8876**

Use main runtime geofence/background/transforms and dedicated strict SSH files. Require candidate supervisor ONLINE and robot STOPPED_DISABLED before fault injection.

- [x] **Step 4: Run exactly three owned-process interruption cycles**

For each cycle resolve the 8876 server PID, then its exact control-bridge SSH child by command line containing `mid360_ros2_bridge.py`; do not touch prior SSH or 8766 children. Stop only that local child. Record state sequence, timestamps, generation, reconnect count, retry delays, remote bridge counts, and bottom telemetry.

Acceptance per cycle:

```text
BACKOFF observed
CONNECTING or WAITING_TELEMETRY observed
WAITING_SAFE_TELEMETRY observed
ONLINE observed
generation increments exactly 1
reconnect_count increments exactly 1
robot enabled=false throughout
cmd/odom vx/w=0 throughout
remote bridge count converges to 1
no non-zero manual velocity frame
```

- [x] **Step 5: Browser QA**

On 8876 verify desktop and 390x844 diagnostics, WebSocket survives/reconnects, QR selection sends no command, and console has zero error/warn. Restore viewport and close the temporary tab.

- [x] **Step 6: Stop candidate and verify cleanup**

Stop only owned 8876. Require no 8876 listener or child SSH, no candidate remote bridge after heartbeat timeout, formal 8766 unchanged, and robot disabled/zero.

- [x] **Step 7: Save evidence and run fresh full suite**

Evidence includes code/remote script/config hashes, three state timelines, exact process targets, bottom telemetry, rollback path, browser result, and `motion_published=false`. Any failed gate prevents merge.

- [x] **Step 8: Commit live-acceptance documentation**

Do not commit ignored evidence or runtime geofence files.

---

### Task 8: Merge Main and Formal 8766 Deployment

- [x] **Step 1: Verify feature branch clean and protected paths absent**

Require `main` is an ancestor, runtime geofence/audit/backups absent from branch diff, and candidate worktree clean except ignored Rerun hardlink.

- [x] **Step 2: Fast-forward main locally**

Preserve main runtime files and merge with `--ff-only`. Do not push a remote.

- [x] **Step 3: Re-run merged-result verification**

Run complete tests, compileall, JS check, diff check, evidence JSON parsing, and secret scan from main.

- [x] **Step 4: Replace formal 8766 only after bottom zero confirmation**

Verify current listener owner command, stop it, start main live 8766, and wait for supervisor `ONLINE` plus robot `STOPPED_DISABLED`. Require LiDAR ONLINE, prior FRESH, TRACKING, strong identity anchor, INSIDE, alarm=false, and user geofence version/hash unchanged.

- [x] **Step 5: Formal explicit enable/stop acceptance without Go to**

POST enable only after fresh disabled/zero/VCU-safe telemetry. Require READY, enabled=true, cmd/odom zero. Immediately POST stop with `MANUAL`; require STOPPED_DISABLED and enabled=false within 2 seconds. Never call Go to in this task.

- [x] **Step 6: Final cleanup and documentation**

Update status with final main HEAD/PID/supervisor snapshot, delete the merged feature worktree/branch, preserve runtime/evidence files, and leave the robot disabled/zero.

---

## Plan Self-Review Checklist

- [x] Every design section maps to a task.
- [x] Exact state names, disconnect reasons, timings, backoff, sample counts, and speed thresholds are consistent with the specification.
- [x] Initial connection and reconnect generation behavior are distinct.
- [x] No task auto-enables or restores previous control state.
- [x] Generation-bound workers and stale data rejection are explicitly tested.
- [x] Remote idle bridge convergence is implemented before live reconnect testing.
- [x] Candidate interruption resolves exact owned SSH children and excludes prior/formal processes.
- [x] Runtime geofence/audit/backups and secrets remain outside commits.
- [x] No placeholder tasks, undefined interfaces, or deferred production behavior remain.
