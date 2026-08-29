# Mid-360 Tracker Optimization and Geofence Alarm Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the hand-written alpha-beta association core with a mature Kalman/Mahalanobis tracker, reject the recorded QR11 static identity lock, and then deliver a tested read-only virtual-fence alarm.

**Architecture:** Existing voxel background subtraction, mount-v2 transforms, raw point handling, and the grid connected-component baseline remain. New focused modules provide candidate-provider adapters, a Stone Soup single-target backend, identity conflict management, offline regression, Shapely-based geofence state, and alarm event output. Live robot motion is used only after offline gates pass; the first live alarm test uses a temporary validation polygon rather than physically driving outside the fenced area.

**Tech Stack:** Python 3.13.5, NumPy 2.5.2, Stone Soup 1.9.1, SciPy, Shapely 2.1.2, unittest, Rerun SDK/CLI 0.36.3, ROS 1 TCPROS, JSON/JSONL, NPZ/RRD.

## Global Constraints

- Run every behavior change through RED → GREEN → REFACTOR; no production function is added before its failing test is observed.
- Preserve the current grid connected-component implementation as the deterministic baseline.
- Treat Open3D as an optional A/B provider; dependency absence must be explicit and must not break the live path.
- Radar tracking is authoritative. Robot `/location` is only a fresh, score-qualified weak prior and may never create a radar track by itself.
- Do not send robot motion until dependency installation, unit tests, and four-sequence offline regression complete successfully.
- Before every live move, verify fresh `/location`, Task/Standby, zero current velocity, clear emergency-stop and bumper inputs, and an available stop path.
- Do not drive the robot physically outside the fenced area. Validate live ALARM with a temporary polygon around a stationary or safely positioned robot, then restore the production polygon.
- Do not store passwords, private keys, tokens, or raw credentials in source, tests, logs, manifests, commits, or chat.
- Keep Rerun bound to `127.0.0.1`.
- The first increment does not automatically call stop or goto from an alarm.

---

### Task 1: Lock Dependencies and Candidate Provider Boundary

**Files:**
- Modify: `work/rerun_requirements.txt`
- Create: `work/open3d_ab_requirements.txt`
- Create: `work/mid360_candidate_providers.py`
- Create: `work/test_mid360_candidate_providers.py`
- Modify: `work/mid360_robot_tracking.py`

**Interfaces:**
- Consumes: `RobotCandidate`, `RobotTrackingConfig`, and existing `generate_robot_candidates(foreground_xyz, config)`.
- Produces: `CandidateProvider.generate(foreground_xyz) -> tuple[RobotCandidate, ...]`, `GridComponentCandidateProvider`, `Open3DDBSCANCandidateProvider`, and `CandidateProviderStatus`.

- [ ] **Step 1: Write failing provider tests**

```python
class CandidateProviderTests(unittest.TestCase):
    def test_grid_provider_matches_existing_generator(self):
        provider = GridComponentCandidateProvider(config)
        self.assertEqual(provider.generate(points), tuple(generate_robot_candidates(points, config)))

    def test_open3d_provider_reports_dependency_unavailable(self):
        provider = Open3DDBSCANCandidateProvider(config, module_loader=lambda: None)
        self.assertEqual(provider.status.code, "DEPENDENCY_UNAVAILABLE")
        with self.assertRaisesRegex(RuntimeError, "Open3D"):
            provider.generate(points)
```

- [ ] **Step 2: Run the focused test and verify RED**

Run: `python -m unittest work/test_mid360_candidate_providers.py -v`

Expected: import failure because `mid360_candidate_providers` does not exist.

- [ ] **Step 3: Implement the minimal provider module and dependency locks**

`work/rerun_requirements.txt` must contain exact pins for `rerun-sdk==0.36.3`, `stonesoup==1.9.1`, and `shapely==2.1.2`. `work/open3d_ab_requirements.txt` must document `open3d==0.19.0` with Python 3.12 as the isolated A/B environment and must not be installed into the main Python 3.13 venv.

The grid provider delegates to the existing generator. The Open3D provider imports lazily, exposes `DEPENDENCY_UNAVAILABLE` when import fails, and converts DBSCAN labels into the same geometry-filtered `RobotCandidate` contract.

- [ ] **Step 4: Run focused and existing candidate tests**

Run: `python -m unittest work/test_mid360_candidate_providers.py work/test_mid360_robot_tracking.py -v`

Expected: PASS.

- [ ] **Step 5: Commit Task 1**

```powershell
git add work/rerun_requirements.txt work/open3d_ab_requirements.txt work/mid360_candidate_providers.py work/test_mid360_candidate_providers.py work/mid360_robot_tracking.py
git commit -m "feat: add candidate provider boundary"
```

### Task 2: Stone Soup Kalman and Mahalanobis Single-Target Backend

**Files:**
- Create: `work/mid360_stonesoup_tracking.py`
- Create: `work/test_mid360_stonesoup_tracking.py`

**Interfaces:**
- Consumes: timestamped `RobotCandidate` tuples and an explicit initial XY seed.
- Produces: `StoneSoupTrackingConfig`, `StoneSoupRobotTracker.step(receive_time, candidates) -> RobotTrackResult`, prediction covariance, innovation Mahalanobis distance, and the existing `TrackState` codes.

- [ ] **Step 1: Write failing Kalman behavior tests**

```python
def test_constant_velocity_track_uses_kalman_state_and_covariance(self):
    tracker = StoneSoupRobotTracker((0.0, 0.0), config)
    for index in range(12):
        result = tracker.step(index * 0.1, [candidate(index * 0.02, 0.0)])
    self.assertEqual(result.state, TrackState.TRACKING)
    self.assertAlmostEqual(result.velocity_xy[0], 0.2, delta=0.05)
    self.assertTrue(np.all(np.linalg.eigvalsh(tracker.covariance) > 0))

def test_mahalanobis_gate_rejects_statistically_impossible_candidate(self):
    tracker = initialized_tracker()
    result = tracker.step(0.3, [candidate(2.0, 2.0)])
    self.assertEqual(result.state, TrackState.COASTING)
```

- [ ] **Step 2: Verify RED**

Run: `python -m unittest work/test_mid360_stonesoup_tracking.py -v`

Expected: import failure because the backend does not exist.

- [ ] **Step 3: Install locked main dependencies**

Run: `work\.venv-rerun\Scripts\python.exe -m pip install -r work\rerun_requirements.txt`

Verify: `work\.venv-rerun\Scripts\python.exe -c "import stonesoup, shapely; print(stonesoup.__version__, shapely.__version__)"`

- [ ] **Step 4: Implement the Stone Soup adapter**

Use `CombinedLinearGaussianTransitionModel([ConstantVelocity(q), ConstantVelocity(q)])`, `LinearGaussian` measurement mapping `(0, 2)`, `KalmanPredictor`, `KalmanUpdater`, `Mahalanobis`, and `NearestNeighbour`. The adapter owns Stone Soup timestamps and states but returns copy-owned project `RobotTrackResult` values so Rerun and metrics do not depend on Stone Soup types.

- [ ] **Step 5: Run focused and legacy tracker tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work/test_mid360_stonesoup_tracking.py work/test_mid360_robot_tracking.py -v`

Expected: PASS with the alpha-beta tracker still available as the baseline.

- [ ] **Step 6: Commit Task 2**

```powershell
git add work/mid360_stonesoup_tracking.py work/test_mid360_stonesoup_tracking.py work/rerun_requirements.txt
git commit -m "feat: add Stone Soup robot tracker"
```

### Task 3: Identity Conflict, Weak Prior, and Reassociation

**Files:**
- Create: `work/mid360_identity_association.py`
- Create: `work/test_mid360_identity_association.py`
- Modify: `work/mid360_stonesoup_tracking.py`
- Modify: `work/mid360_robot_tracking.py`

**Interfaces:**
- Consumes: Kalman predictions, candidates, timestamps, and optional `RobotLocationPrior(training_xy, timestamp, score)` transformed back into the tracking frame.
- Produces: `IdentityAwareRobotTracker.step(receive_time, candidates, prior=None)`, `TrackState.IDENTITY_UNCERTAIN`, conflict reason, candidate score breakdown, and re-association diagnostics.

- [ ] **Step 1: Write a failing static-lock regression test**

```python
def test_stationary_impostor_is_rejected_and_moving_robot_is_reassociated(self):
    tracker = initialized_identity_tracker()
    for index in range(12):
        stationary = candidate(0.0, 0.0)
        moving = candidate(0.08 * index, 0.0)
        prior = RobotLocationPrior((0.08 * index, 0.0), index * 0.1, 0.99)
        result = tracker.step(index * 0.1, [stationary, moving], prior)
    self.assertEqual(result.state, TrackState.TRACKING)
    self.assertGreater(result.position_xyz[0], 0.6)
    self.assertNotEqual(result.identity_conflict_reason, "")
```

Also write separate failing tests proving stale or score-below-0.80 priors are ignored and cannot initialize a track.

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work/test_mid360_identity_association.py -v`

Expected: missing module or missing `IDENTITY_UNCERTAIN` state.

- [ ] **Step 3: Implement identity evidence and conflict timing**

Maintain bounded per-candidate motion summaries. A selected candidate becomes conflicting after at least 0.8 s with displacement below 0.03 m when a geometry-valid moving competitor exists, or when a fresh score-qualified prior moved more than 0.30 m. Conflict candidates are not fed into the Kalman update. Reassociation requires 3 consecutive hits within 1.0 s.

- [ ] **Step 4: Run identity, Stone Soup, and legacy tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work/test_mid360_identity_association.py work/test_mid360_stonesoup_tracking.py work/test_mid360_robot_tracking.py -v`

Expected: PASS.

- [ ] **Step 5: Commit Task 3**

```powershell
git add work/mid360_identity_association.py work/test_mid360_identity_association.py work/mid360_stonesoup_tracking.py work/mid360_robot_tracking.py
git commit -m "feat: reject static robot identity locks"
```

### Task 4: Four-Sequence Regression and Viewer Integration

**Files:**
- Create: `work/mid360_tracking_regression.py`
- Create: `work/test_mid360_tracking_regression.py`
- Modify: `work/mid360_robot_tracking_eval.py`
- Modify: `work/mid360_rerun_viewer.py`
- Modify: `work/test_mid360_rerun_viewer.py`
- Create: `outputs/pointcloud/mount_v2_tracker_v2_regression.json` (ignored runtime artifact)

**Interfaces:**
- Consumes: four `mount_v2_dynamic_leg*.npz` sequences, mount-v2 background/ground/map transforms, and the old/new tracker factories.
- Produces: deterministic baseline-versus-v2 JSON with coverage, state counts, false-lock duration, path span, final QR18 error, max jump, P50/P95 processing time, and peak traced memory.

- [ ] **Step 1: Write failing report-contract and viewer-selection tests**

```python
def test_regression_rejects_false_high_tracking_with_centimeter_span(self):
    verdict = evaluate_leg4({"tracking_coverage": 0.99, "planar_span_m": 0.02})
    self.assertFalse(verdict["accepted"])
    self.assertEqual(verdict["reason"], "STATIC_IDENTITY_LOCK")

def test_viewer_selects_tracker_v2_explicitly(self):
    args = parse_args(["--tracker", "stonesoup-v2"])
    self.assertEqual(args.tracker, "stonesoup-v2")
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work/test_mid360_tracking_regression.py work/test_mid360_rerun_viewer.py -v`

Expected: missing regression module and unrecognized `--tracker` option.

- [ ] **Step 3: Implement regression runner and explicit viewer backend selection**

Never silently replace `alpha-beta-v1`; the command line and JSON summary must record the selected backend. Preserve tracker state across legs in route order. Historical Leg 4 acceptance requires no sustained QR11 false track; valid span must be at least 1.50 m and final QR18 error at most 0.30 m, or the report must explicitly return `NEEDS_SYNCHRONIZED_PRIOR_CAPTURE` instead of PASS.

- [ ] **Step 4: Run all four recordings and inspect the report**

Run: `work\.venv-rerun\Scripts\python.exe work\mid360_tracking_regression.py --output outputs\pointcloud\mount_v2_tracker_v2_regression.json`

Expected: both original accepted runs retain at least 99.0% coverage and no more than 0.15 m maximum jump; Leg 4 cannot report a false high-confidence QR11 track.

- [ ] **Step 5: Run the full test suite**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -v`

Expected: all tests PASS.

- [ ] **Step 6: Commit Task 4**

```powershell
git add work/mid360_tracking_regression.py work/test_mid360_tracking_regression.py work/mid360_robot_tracking_eval.py work/mid360_rerun_viewer.py work/test_mid360_rerun_viewer.py
git commit -m "feat: integrate tracker v2 regression"
```

### Task 5: Shapely Virtual Fence and Hysteresis State Machine

**Files:**
- Create: `work/mid360_geofence.py`
- Create: `work/test_mid360_geofence.py`
- Create: `work/config/mount_v2_geofence.json`

**Interfaces:**
- Consumes: trusted `training_map` XY positions, timestamps, track state, and a versioned JSON polygon configuration.
- Produces: `GeofenceConfig`, `GeofenceMonitor.update(timestamp, training_xy, track_state) -> SafetySnapshot`, and `SafetyState` values `INSIDE`, `NEAR_BOUNDARY`, `OUTSIDE_PENDING`, `ALARM`, `TRACK_UNCERTAIN`.

- [ ] **Step 1: Write failing geometry and timing tests**

```python
def test_robot_envelope_and_calibration_margin_shrink_allowed_area(self):
    monitor = GeofenceMonitor(default_config())
    snapshot = monitor.update(0.0, (-2.0, -2.0), TrackState.TRACKING)
    self.assertEqual(snapshot.state, SafetyState.NEAR_BOUNDARY)

def test_alarm_requires_300ms_and_recovery_requires_one_second(self):
    monitor = GeofenceMonitor(default_config())
    self.assertEqual(monitor.update(0.00, (1.0, 0.0), TrackState.TRACKING).state, SafetyState.OUTSIDE_PENDING)
    self.assertEqual(monitor.update(0.29, (1.0, 0.0), TrackState.TRACKING).state, SafetyState.OUTSIDE_PENDING)
    self.assertEqual(monitor.update(0.30, (1.0, 0.0), TrackState.TRACKING).state, SafetyState.ALARM)
```

Add tests for concave polygons, self-intersection rejection, boundary points, `TRACK_UNCERTAIN`, and alarm persistence across uncertain tracking.

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work/test_mid360_geofence.py -v`

Expected: import failure.

- [ ] **Step 3: Implement the Shapely geometry and state machine**

Use `Polygon`, `buffer(-(robot_radius_m + calibration_margin_m))`, `covers`, and boundary distance. Reject invalid, empty, self-intersecting, or too-small effective polygons. Load the exact default vertices and timing values from the approved design.

- [ ] **Step 4: Verify focused and full tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work/test_mid360_geofence.py -v`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -v`

Expected: PASS.

- [ ] **Step 5: Commit Task 5**

```powershell
git add work/mid360_geofence.py work/test_mid360_geofence.py work/config/mount_v2_geofence.json
git commit -m "feat: add virtual fence state machine"
```

### Task 6: Alarm Events, Rerun Layers, and Web Data Contract

**Files:**
- Create: `work/mid360_alarm.py`
- Create: `work/test_mid360_alarm.py`
- Modify: `work/mid360_rerun_viewer.py`
- Modify: `work/test_mid360_rerun_viewer.py`
- Modify: `work/README_RERUN_zh.md`

**Interfaces:**
- Consumes: `SafetySnapshot` and operator `acknowledge(alarm_id)` / `set_muted(bool)` actions.
- Produces: immutable JSON-safe alarm snapshot, append-only JSONL events, sound trigger callback, and Rerun paths under `world/safety/*` and `diagnostics/safety/*`.

- [ ] **Step 1: Write failing alarm semantics tests**

```python
def test_ack_and_mute_do_not_change_geometric_alarm_state(self):
    manager = AlarmManager(event_writer=events.append, sound_player=sounds.append)
    alarm = manager.consume(alarm_snapshot())
    manager.acknowledge(alarm.alarm_id)
    manager.set_muted(True)
    current = manager.current
    self.assertEqual(current.safety_state, "ALARM")
    self.assertTrue(current.acknowledged)
    self.assertTrue(current.muted)
```

Add tests for one sound per alarm transition, append-only event order, recovery event, JSON serialization, and log-writer failure diagnostics.

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work/test_mid360_alarm.py -v`

Expected: import failure.

- [ ] **Step 3: Implement alarm manager and Rerun logging**

Log the original polygon, effective center polygon, robot center, nearest boundary point, state color, signed clearance, alarm ID, acknowledged, muted, and log health. The viewer must accept `--geofence-config`, `--alarm-events`, and `--disable-geofence`; geofence is enabled only with tracker v2 and a valid mount-v2 map transform.

- [ ] **Step 4: Run alarm/viewer and full tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work/test_mid360_alarm.py work/test_mid360_rerun_viewer.py -v`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -v`

Expected: PASS.

- [ ] **Step 5: Commit Task 6**

```powershell
git add work/mid360_alarm.py work/test_mid360_alarm.py work/mid360_rerun_viewer.py work/test_mid360_rerun_viewer.py work/README_RERUN_zh.md
git commit -m "feat: add geofence alarm outputs"
```

### Task 7: Live Read-Only Validation and Authorized Robot Motion

**Files:**
- Create: `outputs/pointcloud/mount_v2_tracker_v2_live_validation.json` (ignored runtime artifact)
- Create: `outputs/pointcloud/mount_v2_geofence_live_validation.json` (ignored runtime artifact)
- Modify: `PROJECT_STATUS.md`
- Modify: `task_plan.md`
- Modify: `findings.md`
- Modify: `progress.md`

**Interfaces:**
- Consumes: live `/livox/lidar`, robot `/location`, robot motion services already validated by `work/robot_motion`, and the production/default plus temporary validation geofence configs.
- Produces: bounded live tracker recording, inside/near-boundary/alarm evidence, final stopped robot state, updated project handoff records, and no automatic stop/goto coupling.

- [ ] **Step 1: Run final offline and environment gates**

Run the full suite, compile production modules, validate JSON configs, inspect Git diff, and confirm the regression report passes. Abort live movement if any gate fails.

- [ ] **Step 2: Perform robot/radar preflight without motion**

Verify the exact robot host key, key-only SSH, fresh `/location` with score at least 0.80, Task/Standby, zero `cmd_vel`, clear emergency stop and bumpers, radar ROS publisher/type/rate, and a working explicit Stop command path.

- [ ] **Step 3: Capture a stationary live tracker-v2 seed and prior**

Run a bounded 30-frame read-only capture with the production geofence. Require at least 29/30 trusted tracking frames and no static identity conflict before motion.

- [ ] **Step 4: Navigate only among validated QR points**

Use QR13→QR17→QR21→QR11→QR18 or the shortest subset needed to exercise inside and near-boundary states. For each leg, start bounded point/prior recording first, send one target, monitor state and safety inputs, and verify a fresh finish plus zero velocity before the next target.

- [ ] **Step 5: Validate ALARM without physically leaving the fence**

Keep the robot stationary at a validated QR point. Load a temporary test polygon that places the observed trusted robot center outside; require `OUTSIDE_PENDING` then ALARM after at least 0.30 s, one sound event, an append-only JSONL event, and correct acknowledge/mute behavior. Restore `work/config/mount_v2_geofence.json` and require the live state to return to INSIDE or NEAR_BOUNDARY after 1.00 s.

- [ ] **Step 6: Verify final physical and software state**

Require robot zero velocity, no emergency-stop/bumper input, no outstanding navigation process, production geofence restored, bounded viewer exited or explicitly left running, event log parseable, and Git worktree free of unexpected generated files.

- [ ] **Step 7: Update handoff records and run final verification**

Record exact frame counts, rates, tracker states, route endpoints, alarm transition times, event hashes, test totals, and final robot state. Run the full suite once more after documentation edits.

- [ ] **Step 8: Commit Task 7**

```powershell
git add PROJECT_STATUS.md task_plan.md findings.md progress.md
git commit -m "docs: record tracker and geofence validation"
```

## Final Self-Review Checklist

- The Stone Soup backend is selected explicitly and the alpha-beta baseline remains available.
- Open3D dependency failure is explicit and cannot silently alter the live path.
- Leg 4 cannot pass with a stationary centimeter-scale false trajectory.
- Geofence states use `training_map`, robot envelope, calibration margin, and timestamp-based hysteresis.
- `TRACK_UNCERTAIN` never becomes a false OUTSIDE or false INSIDE claim.
- Alarm acknowledgement and mute never modify geometric state.
- No live physical out-of-fence motion is used for alarm validation.
- No alarm automatically sends stop or goto.
- Full tests pass after the final code and documentation state.
