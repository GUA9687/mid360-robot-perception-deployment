# Mid-360 QR Reference Calibration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Calibrate the LiDAR visible centroid to the robot base reference, deploy it without changing QR/fence contracts, and validate it through reproducible multi-route motion.

**Architecture:** Add a pure-NumPy calibration unit that jointly estimates a small map-frame correction and a yaw-rotated body centroid offset. Preserve yaw in the synchronized robot prior, apply the calibration only to the tracked robot reference inside `LiveMonitoringEngine`, and retain the raw centroid for diagnostics. Collect versioned site samples and gate deployment on held-out residuals before deterministic random route acceptance.

**Tech Stack:** Python 3.13, NumPy, unittest, ROS 2/strict SSH bridge, FastAPI/Uvicorn, existing Mid-360 tracker and web dashboard.

## Global Constraints

- Do not modify `QR_TARGETS`, the static site-map transform, or the user's runtime geofence.
- Candidate code runs on port8876; formal8766 remains on the last accepted main until candidate gates pass.
- Preserve old three-argument `RobotLocationPrior` construction with `theta=None`.
- A configured calibration with missing/stale yaw must not claim a calibrated base position.
- Manual velocity refresh remains0.10 s and its bounded lease is1.00 s; at0.08 m/s this caps lease travel at8 cm.
- Fit requires at least6 stable windows,3 non-collinear QR IDs, and at least45 degrees yaw span.
- Deploy only when train/holdout RMSE≤0.05 m and holdout max≤0.08 m.
- Every motion round ends in ARRIVED enabled+zero or an explicit disabled+zero stop; final handoff is disabled+zero.
- Do not stage runtime geofence, audit/backups, large samples, or prior evidence JSON files.

---

### Task 1: Pure Calibration Model

**Files:**
- Create: `work/mid360_robot_reference_calibration.py`
- Create: `work/test_mid360_robot_reference_calibration.py`

**Interfaces:**
- Consumes: stable window samples in training_map.
- Produces: `ReferenceCalibrationSample`, `RobotReferenceCalibration.apply()`, `fit_robot_reference_calibration()`, `evaluate_robot_reference_calibration()`, and `load_robot_reference_calibration()`.

- [x] **Step 1: Write RED validation and apply tests**

Use literal samples to require `apply(c,theta)=R_delta@c+t-R(theta)@body_offset`, reject booleans/nonfinite/nonorthogonal matrices, and reject malformed JSON.

- [x] **Step 2: Run RED**

Run:

```powershell
work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_robot_reference_calibration -v
```

Expected: import/attribute failures because the module does not exist.

- [x] **Step 3: Implement immutable validated samples/model and JSON loader**

Use defensive NumPy copies; `apply()` returns a new finite `(2,)` array; `to_dict()` is JSON-safe and contains schema/version/fit.

- [x] **Step 4: Write RED fit recovery tests**

Generate hand-derived synthetic QR windows from a known2° correction, `(0.03,-0.02)` translation, and `(0.12,-0.04)` body offset. Require parameter recovery and held-out residual below1 mm. Add failures for collinear QR IDs, yaw span<45°, and fewer than6 windows.

- [x] **Step 5: Implement deterministic bounded-angle fit and evaluation**

For each candidate angle, solve `[tx,ty,bx,by]` by `np.linalg.lstsq`; refine the angle deterministically inside±15°. Report count, QR IDs, yaw span, per-QR residuals, RMSE, P95, max, determinant, and orthogonality error.

- [x] **Step 6: Run GREEN and commit**

Run the focused tests and commit:

```powershell
git add work/mid360_robot_reference_calibration.py work/test_mid360_robot_reference_calibration.py
git commit -m "feat: add robot reference calibration model"
```

### Task 2: Preserve Synchronized Robot Yaw

**Files:**
- Modify: `work/mid360_identity_association.py`
- Modify: `work/mid360_robot_prior.py`
- Modify: `work/test_mid360_identity_association.py`
- Modify: `work/test_mid360_robot_prior.py`

**Interfaces:**
- Consumes: CSV theta already returned by `parse_location_csv_line()`.
- Produces: `RobotLocationPrior.theta: float | None` in training_map radians.

- [x] **Step 1: Write RED prior tests**

Require `RobotPriorBuffer.update_csv_line(...theta=0.5)` to preserve `prior.theta==0.5`; require old `RobotLocationPrior(xy,timestamp,score)` to keep working with `theta is None`; reject boolean/NaN theta.

- [x] **Step 2: Run RED**

Run the two focused test modules; expected failures are missing theta and missing validation.

- [x] **Step 3: Implement minimal backward-compatible theta field**

Add `theta: float | None=None` and pass `parsed["theta"]` from the buffer. Do not change identity score/age behavior.

- [x] **Step 4: Run GREEN, mutation check, and commit**

Temporarily dropping theta forwarding must fail the buffer test. Restore, run focused tests, then commit:

```powershell
git add work/mid360_identity_association.py work/mid360_robot_prior.py work/test_mid360_identity_association.py work/test_mid360_robot_prior.py
git commit -m "feat: preserve robot yaw in synchronized prior"
```

### Task 3: Apply Base Reference in Live Monitoring

**Files:**
- Modify: `work/mid360_monitoring_engine.py`
- Modify: `work/test_mid360_monitoring_engine.py`

**Interfaces:**
- Consumes: optional `RobotReferenceCalibration` and fresh `RobotLocationPrior.theta`.
- Produces: corrected `tracking.training_xy`, `tracking.raw_centroid_training_xy`, `tracking.reference_mode`, and `tracking.reference_calibration_version`.

- [x] **Step 1: Write RED calibrated-base behavior test**

Create a real observation-test engine with identity rotation, a literal calibration, and a prior containing theta. Require raw centroid to remain the candidate median while `training_xy` equals `calibration.apply(raw,theta)`; require safety and `MonitoringObservation` to receive corrected coordinates.

- [x] **Step 2: Write RED yaw-unavailable test**

With calibration configured and prior theta missing, require `raw_centroid_training_xy` present, `training_xy=None`, `reference_mode="YAW_UNAVAILABLE"`, and safety `TRACK_UNCERTAIN`.

- [x] **Step 3: Run RED**

Run `work.test_mid360_monitoring_engine.LiveMonitoringEngineTests`; expected constructor/snapshot contract failures.

- [x] **Step 4: Implement calibration injection and snapshot fields**

Default `robot_reference_calibration=None` preserves current behavior exactly. Configured mode applies only with a prior no more than0.5 s old and finite theta. The trajectory, geofence and control observation use corrected base position.

- [x] **Step 5: Run GREEN and regress unconfigured behavior**

Run monitoring, geofence, robot-control and web API tests. Mutating the engine to feed raw centroid into safety must fail the calibrated-base test.

- [x] **Step 6: Commit**

```powershell
git add work/mid360_monitoring_engine.py work/test_mid360_monitoring_engine.py
git commit -m "feat: expose calibrated robot base position"
```

### Task 4: CLI and Production Configuration Contract

**Files:**
- Modify: `work/mid360_web_server.py`
- Modify: `work/test_mid360_web_server.py`
- Create after live fit: `work/config/mount_v2_robot_reference_calibration.json`

**Interfaces:**
- Consumes: `--robot-reference-calibration PATH`.
- Produces: `LiveMonitoringEngine.from_paths(...robot_reference_calibration_path=Path)`.

- [x] **Step 1: Write RED CLI/factory tests**

Require demo mode not to need the file, live mode to validate it, and `build_engine()` to forward the exact path. Extend the complete `SimpleNamespace` fixture rather than using a partial mock.

- [x] **Step 2: Run RED**

Run `work.test_mid360_web_server`; expected missing argument/forwarding failures.

- [x] **Step 3: Implement CLI/load path**

Default to `work/config/mount_v2_robot_reference_calibration.json`. Until a fitted file is deployed, allow explicit `--robot-reference-calibration none` only on candidate capture runs; formal live requires a real file after Task6.

- [x] **Step 4: Run GREEN, compile and commit**

```powershell
git add work/mid360_web_server.py work/test_mid360_web_server.py
git commit -m "feat: load robot reference calibration in live mode"
```

### Task 5: Stable Site Sample Capture

**Files:**
- Create ignored: `outputs/pointcloud/phase17_qr_reference_samples.json`
- Modify: `findings.md`, `progress.md`, `task_plan.md`

**Interfaces:**
- Consumes: formal/candidate `/api/state`, `/api/robot/status`, strict SSH `/t4b/state`.
- Produces: one median `ReferenceCalibrationSample` per accepted QR/yaw window plus raw window statistics and hashes.

- [x] **Step 1: Record current QR12 window**

Persist the already observed60-frame window, including centroid ranges, internal pose/yaw/score, bridge generation/reconnect and bottom zero state.

- [x] **Step 2: Capture QR13, QR21 and QR18 at two yaw windows each**

Use existing Go to first. If it safely stops short, use bounded low-speed differential correction with a cleanup trap that always publishes zero then disables. At the QR center, require fresh matching QR and score≥0.95 before capture. Rotate in place only while the QR remains detected.

- [x] **Step 3: Attempt QR17 as held-out difficult point**

Accept it only if the full window gate passes; otherwise record rejection reason and use QR14 as holdout. Never fit a rejected window.

Result: `NOT_RUN_PRECONDITION`. Core QR12→QR21 already ended in trusted fail-closed `TRACKING_LOST`, so QR11/14/17 expansion was not forced.

- [x] **Step 4: Verify sample geometry**

Require≥6 windows,≥3 non-collinear QR centers, yaw span≥45°, unique `(qr_id,yaw_window)` keys, finite values, and bottom zero at every capture.

- [x] **Step 5: Update planning evidence**

Record every route, correction, error and accepted/rejected window before fitting.

### Task 6: Fit, Holdout Gate and Candidate Deployment

**Files:**
- Create: `work/config/mount_v2_robot_reference_calibration.json`
- Create ignored: `outputs/pointcloud/phase17_qr_reference_fit.json`
- Modify tests only if a newly reproduced bug requires TDD.

**Interfaces:**
- Consumes: Task5 sample artifact.
- Produces: production calibration JSON and holdout report.

- [x] **Step 1: Fit without deploying**

Train on QR12/13/21/18 windows and hold out one QR at a time. Save parameters and residuals.

- [x] **Step 2: Enforce deployment gates**

Require train and holdout RMSE≤0.05 m, holdout max≤0.08 m, QR12 improvement, non-regression, determinant and orthogonality gates. If any fail, leave formal untouched and diagnose sample/model mismatch.

- [x] **Step 3: Create versioned production JSON and backup**

Use version `mount-v2-reference-v1`, sample SHA-256 and exact fit report. Back up any prior config before replacement.

- [x] **Step 4: Run candidate8876 no-motion validation**

Require corrected QR point near its contract, raw centroid still visible, CALIBRATED_BASE, QR_STRONG/TRACKING/INSIDE, bridge generation1/reconnect0, and bottom disabled+zero.

- [x] **Step 5: Run full automated verification and commit**

Run all tests, compileall, JS check, diff check and secret scan. Commit the configuration and any required integration changes.

### Task 7: Deterministic Random Multi-Route Acceptance

**Files:**
- Create ignored: `outputs/pointcloud/phase17_random_route_acceptance.json`
- Modify: `PROJECT_STATUS.md`, `task_plan.md`, `findings.md`, `progress.md`

**Interfaces:**
- Consumes: candidate8876 calibrated snapshots and existing robot APIs.
- Produces: seeded route sequence and per-leg acceptance records.

- [x] **Step 1: Generate and save the route before motion**

Use a fixed recorded seed and sample6 transitions from QR12/13/21/18 with no equal adjacent targets. Verify at least one long leg, one reversal/revisit and a near/far change; otherwise deterministically regenerate with the next integer seed and record both attempts.

- [x] **Step 2: Run each core leg with condition polling**

Before each Go to require ONLINE/TRACKING/trusted identity/INSIDE/no alarm and either READY or ARRIVED. If stopped-disabled, enable and wait for three consecutive `can_goto=true` samples. Never use fixed sleeps as completion criteria.

- [x] **Step 3: Accept or stop each leg**

Accept only ARRIVED with target QR, score≥0.90, bridge generation/reconnect unchanged, and bottom zero. On any other terminal state, stop, verify disabled+zero, save evidence and debug before another leg.

- [x] **Step 4: Conditionally exercise difficult points**

Add up to3 seeded legs involving QR11/14/17 only when preflight tracking is trusted. Record `NOT_RUN_PRECONDITION` instead of forcing motion through an unobservable target.

- [x] **Step 5: Final candidate stop and report**

Manual Stop; require STOPPED_DISABLED, enabled=false, cmd/odom linear/angular zero, VCU safe, bridge ONLINE and one remote bridge process.

### Task 8: Main Merge and Formal8766 Verification

**Files:**
- Modify: `PROJECT_STATUS.md`, `task_plan.md`, `findings.md`, `progress.md`

**Interfaces:**
- Consumes: accepted branch and Phase17 evidence.
- Produces: formal8766 calibrated service and final repository state.

- [ ] **Step 1: Merge without runtime files**

Fast-forward main while preserving `mount_v2_geofence.json`, its audit/backups, and ignored evidence.

- [ ] **Step 2: Run fresh merged verification**

Run complete unittest discovery, compileall, JS, diff, evidence JSON parsing and tracked-secret scan.

- [ ] **Step 3: Restart formal8766 and run bounded verification**

With the existing browser WebSocket connected, require30 consecutive ONLINE/generation1/reconnect0 samples and run one current-QR no-motion Go to.

- [ ] **Step 4: Final safe state and cleanup**

Manual Stop, verify disabled+zero/VCU safe, remove the clean worktree and merged branch, and report remaining user runtime files unchanged.

## Self-Review

- [x] Spec coverage: model, yaw flow, engine use, capture, gates, random routes, rollback and final state all have tasks.
- [x] Placeholder scan: no placeholder markers, cross-task shorthand, or unspecified error-handling steps.
- [x] Type consistency: calibration/prior/engine/CLI interfaces use the same field and function names across tasks.
- [x] Execution choice: inline execution is selected because the user approved automatic execution and current instructions prohibit unrequested subagent dispatch.
