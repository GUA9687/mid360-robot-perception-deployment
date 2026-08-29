# Mid-360 External Velocity Guidance Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Drive one QR-initialized robot to a selected QR using fixed Mid-360 X/Y, internal yaw, bounded direct manual velocity, and the verified bottom stop.

**Architecture:** A pure controller outputs `VelocityDecision`; the coordinator owns task/failure states; the robot bridge independently validates each short-lived frame before publishing `/middleware/manual_control_cmd_vel`. Normal arrival sends zero and stays enabled; abnormal exits send zero then `/disable`.

**Tech Stack:** Python 3.13/3.10, NumPy, FastAPI, Canvas JavaScript, ROS 2 Humble rclpy, geometry_msgs/Twist, unittest.

## Global Constraints

- Continue in `codex/robot-control-guidance`; do not merge before live acceptance.
- No nonzero command before Tasks 1–5 pass and the robot is explicitly enabled.
- Approach `|v|≤0.08 m/s`; QR creep `|v|≤0.05 m/s`; `|w|≤0.12 rad/s`.
- Commands run at 10 Hz, expire within 0.25 s, and use `/middleware/manual_control_cmd_vel`.
- Do not call `/pose_nav` or navigation goto `MoveCtrl`.
- Abnormal stop is zero then `/disable`; normal arrival stays enabled.
- QR-less cold start remains unsupported; API accepts only server-owned QR IDs.
- QR-map `yaw` is metadata, not an arrival heading; the next command starts from the current measured robot yaw.
- Use TDD and one commit per task.

---

### Task 1: Pure Controller and Validated Config

**Files:** Create `work/config/mount_v2_external_guidance.json`, `work/mid360_external_guidance.py`, `work/test_mid360_external_guidance.py`.

**Interfaces:** `GuidanceConfig.from_json(path)`, `GuidanceInput`, `VelocityDecision`, `ExternalGuidanceController.step(input)`.

- [ ] Write failing tests for `EXTERNAL_TURN → EXTERNAL_APPROACH → QR_CREEP → FINAL_ALIGN → ARRIVED`, all speed limits, 0.5 s arrival hold, nonfinite input, stale data, and predicted exit.

```python
turn=c.step(inp(xy=(0,0),theta=-1.57,target=(0,1),qr=False,t=0))
self.assertEqual((turn.state,turn.linear_x_mps),("EXTERNAL_TURN",0.0))
creep=c.step(inp(xy=(0,.75),theta=1.57,target=(0,1),qr=True,t=.2))
self.assertEqual(creep.state,"QR_CREEP");self.assertLessEqual(creep.linear_x_mps,.05)
```

- [ ] Run `python -m unittest work.test_mid360_external_guidance -v`; require RED because the module is absent.
- [ ] Implement finite immutable config, wrapped-angle proportional control, 12° turn gate, 25° re-turn gate, 0.35 m creep gate, and 0.12 m final distance.
- [ ] Run focused tests and full suite; require GREEN.
- [ ] Commit `feat: add external guidance controller`.

### Task 2: Velocity Protocol and Bridge Enforcement

**Files:** Modify bridge protocol, robot bridge, and their tests.

**Interfaces:** Add `manual_velocity(sequence, linear_x_mps, angular_z_radps, valid_for_s)` and `manual_velocity_stop`.

- [ ] Write RED tests rejecting booleans, NaN, replayed sequences, `|v|>.08`, `|w|>.12`, and validity outside `(0,.25]`; test expiry/EOF emits velocity zero then disable.

```python
dispatch(valid_velocity(sequence=1),adapter)
expire_velocity(adapter,now=.26)
self.assertEqual(adapter.calls[-2:],[('velocity',0.0,0.0),('disable',)])
```

- [ ] Implement exact-field validation, sequence guard, `/middleware/manual_control_cmd_vel` publisher, 10 Hz refresh, zero command, and expiry.
- [ ] Run protocol/bridge tests, compile the robot script, and run full suite.
- [ ] Commit `feat: enforce short-lived manual velocity commands`.

### Task 3: Coordinator Direct-Control States

**Files:** Modify `work/mid360_robot_control.py` and its tests.

- [ ] Write RED tests proving no `goto` command is sent, bounded velocities follow a synthetic QR13→QR21 route, no-motion-after-command stops, wrong direction stops, QR conflict stops, and normal arrival sends five zero frames without disable.

```python
control.request_goto("00000021",now=10.0)
feed_synthetic_route(control)
self.assertFalse(any(kind=="goto" for kind,_ in bridge.commands))
self.assertEqual(control.snapshot().state,"ARRIVED")
```

- [ ] Replace navigation execution with controller decisions and states `EXTERNAL_TURN`, `EXTERNAL_APPROACH`, `QR_CREEP`, `FINAL_ALIGN`, `ARRIVED`.
- [ ] Add `COMMAND_NOT_EXECUTED`, `WRONG_DIRECTION`, `UNEXPECTED_TRANSLATION`, predicted-exit, and distance-growth fail-closed paths.
- [ ] Run focused/full tests and commit `feat: drive recovery with Mid-360 velocity feedback`.

### Task 4: Monitoring and Web Diagnostics

**Files:** Modify monitoring/server, web HTML/JS/CSS, and related tests.

- [ ] Write RED tests requiring `control_mode`, `guidance_state`, `heading_error_deg`, `command_linear_mps`, and `command_angular_radps` in snapshots and DOM.
- [ ] Load the new config/controller in live mode; demo never opens SSH.
- [ ] Render direct-control stage, heading error, commands, QR ID, stop reason, and expected-heading arrow; QR selection still does not move.
- [ ] Run monitoring/API/assets tests plus `node --check`; commit `feat: display direct guidance diagnostics`.

### Task 5: Full Simulation and Browser QA

**Files:** Extend integration tests and persistent progress documents.

- [ ] Add a deterministic full-route test traversing every state, detecting target QR, confirming stationary arrival without a forced final yaw, emitting five zero frames, and never exceeding 0.08/0.05/0.12 limits.
- [ ] Add every stop reason and confirm zero then disable ordering.
- [ ] Run the complete unittest suite, py_compile, node check, diff check, and secret scan.
- [ ] Run demo browser QA on port 8876 at desktop and 390×844; verify diagnostics, QR selection without command, and clean console.
- [ ] Commit `test: cover direct guidance end to end`.

### Task 6: Incremental Robot Validation

- [ ] Reconfirm disabled, zero, VCU-safe, TRACKING/FRESH; deploy hash-matched bridge/config.
- [ ] Disabled dry-run computes commands but publishes none.
- [ ] Enable and publish zero-only stream; confirm stationary and timeout behavior.
- [ ] Rotate at most 10–15°, then zero and disable.
- [ ] Drive at most 0.10 m, then zero and disable; verify Mid-360 direction/distance.
- [ ] Return to start with the same limits.
- [ ] Execute QR13→QR21; require QR creep ≤0.05 m/s, fresh QR21, final QR-reported position≤0.12 m, QR/LiDAR discrepancy≤0.30 m, and0.5 s chassis-stationary hold without forced final rotation.
- [ ] Verify manual stop and stationary test-geofence ALARM stop.
- [ ] Save commands, positions, yaw, QR, speeds, safety, stop results, and hashes.
- [ ] Run fresh complete verification and code review; merge locally only if every gate passes.

Any failed live step leaves the robot disabled and ends escalation.

### Task 7: QR Arrival Uses Position, Not QR-Map Yaw

**Files:**
- Modify: `work/test_mid360_external_guidance.py`
- Modify: `work/mid360_external_guidance.py`
- Modify: `work/test_mid360_robot_control.py`
- Modify: `work/test_mid360_web_assets.py`
- Modify: `work/web/app.js`
- Modify: `PROJECT_STATUS.md`, `task_plan.md`, `findings.md`, `progress.md`

**Interfaces:** Keep `GuidanceInput.target_yaw` and API state `FINAL_ALIGN` for compatibility. Add `GuidanceInput.target_qr_confirmed` and `angular_speed_radps`; `target_qr_fresh` only selects QR creep, while confirmed means the fresh target QR reports an internal position within `final_distance_m`. The coordinator rejects QR/LiDAR discrepancy above0.30 m and passes maximum absolute cmd/odom linear and angular speeds for arrival confirmation. The web maps raw `FINAL_ALIGN` to the user-facing label `二维码确认`.

- [x] **Step 1: Write the controller regression test.** Add a case whose current yaw is the live QR21 value `1.4974 rad` while QR21 map yaw remains `0.0`; use the live Mid-360 center `(-0.0559,1.1139)`, set target QR fresh and confirmed, and use zero chassis speed. Both hold samples must command zero angular velocity and the second must be `ARRIVED`, even though the external-center distance is about0.127 m.

```python
first = self.c.step(inp(20.0, xy=(-.0559, 1.1139), theta=1.4974,
                        target=(0, 1), target_yaw=0, qr=True,
                        qr_confirmed=True, speed=0))
second = self.c.step(inp(20.51, xy=(-.0559, 1.1139), theta=1.4974,
                         target=(0, 1), target_yaw=0, qr=True,
                         qr_confirmed=True, speed=0))
self.assertEqual((first.state, first.angular_z_radps), ("FINAL_ALIGN", 0.0))
self.assertEqual((second.state, second.angular_z_radps, second.arrived),
                 ("ARRIVED", 0.0, True))
```

- [x] **Step 2: Verify RED.** Run `python -m unittest work.test_mid360_external_guidance.GuidanceTests.test_fresh_qr_arrival_does_not_force_map_yaw -v`; require failure because the old controller emits a negative angular command.

- [x] **Step 3: Implement the minimal controller correction.** Check `target_qr_confirmed` before external distance/heading control; emit `FINAL_ALIGN` with zero linear/angular command while chassis speed/0.5 s hold is incomplete, then `ARRIVED`. Preserve target bearing control when the target QR is merely fresh but its internal position is not confirmed, and preserve every existing stop condition.

- [x] **Step 4: Add the coordinator regressions.** Keep `theta=1.4974` throughout QR21 arrival. Use fresh QR position `(0.002,1.0074)` and live external center `(-0.0559,1.1139)`; assert `ARRIVED`, five `manual_velocity_stop` commands, no `disable`, and no nonzero angular command after QR confirmation. Add a direct-control case whose QR/LiDAR discrepancy exceeds0.30 m and require zero then disable with `QR_LIDAR_CONFLICT`.

- [x] **Step 5: Add and implement the web-label contract.** The asset test must require the literal user-facing label `二维码确认`; add a small `controlStateLabel` mapping and render raw `FINAL_ALIGN` through it while leaving every other unknown/raw state unchanged.

- [x] **Step 6: Verify GREEN.** Run focused controller/bridge/coordinator/web tests, including a rotating-chassis case that cannot start the hold timer, then the complete unittest suite, Python compile, `node --check work/web/app.js`, `git diff --check`, and the repository secret scan.

- [x] **Step 7: Perform a no-motion QR21 acceptance.** With the chassis disabled, read fresh `/agv/result`, `/location`, `/t4b/state`, and a freshly seeded Mid-360 sequence. Feed the captured values to the corrected pure controller; require QR21 internal position error≤0.12 m, QR/LiDAR discrepancy≤0.30 m, zero output for the full hold, and `ARRIVED`. Do not enable or publish velocity.

- [x] **Step 8: Record evidence and commit.** Update the four persistent project records with the observed QR21 values and no-motion result, then commit only branch-owned files as `fix: complete QR arrival without forced yaw`.

## Self-Review

- [x] QR creep is exactly 0.05 m/s maximum.
- [x] No native navigation goto remains.
- [x] Every abnormal path reaches zero plus disable.
- [x] Normal arrival stays enabled.
- [x] QR-map yaw is not treated as a required robot arrival heading.
- [x] Each requirement maps to a task; names and limits are consistent.
- [x] No placeholders remain.
