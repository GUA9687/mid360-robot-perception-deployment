# Mid-360 Identity Rejection and QR Score Search Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Prevent people or arbitrary foreground from acquiring the robot ID after LOST, expose internal localization quality, and recover low QR localization score with a bounded differential-drive search that succeeds only when score is stably at least0.90.

**Architecture:** A pure identity-policy layer classifies QR/prior evidence and gates Stone Soup reassociation; a pure QR-quality evaluator and pure differential-drive search controller produce deterministic decisions. `RobotRecoveryCoordinator` composes those pure layers with existing Mid-360 observations and the strict SSH robot bridge. The existing bridge remains the only writer to `/middleware/manual_control_cmd_vel`.

**Tech Stack:** Python 3.13/3.10, NumPy, Stone Soup 1.9.1, FastAPI, Canvas JavaScript, ROS 2 Humble rclpy, `unittest`.

## Global Constraints

- Implement on branch `codex/identity-qr-score-search` in an isolated `.worktrees/identity-qr-score-search` worktree.
- Preserve and never stage `work/config/mount_v2_geofence.json`, its audit JSONL, or its runtime backup files.
- Existing formal port8766 remains on currentmain until complete offline/browser/no-motion acceptance; use port8876 for branch browser QA.
- No robot motion before Tasks1–8 and the fresh full suite pass.
- No candidate may acquire robot ID from LOST when anchor level is `PRIOR_WEAK` or `NONE`.
- QR success requires target QR fresh plus a0.50 s window with at least5 samples at the10 Hz coordinator rate, score median at least0.90, at least80% qualifying score samples, and at least80% target-QR freshness.
- Longitudinal search offsets are exactly `0,+0.03,-0.03,+0.06,-0.06,+0.09,-0.09 m` relative to entry pose.
- Longitudinal search uses `|linear.x|≤0.03 m/s`, `angular.z=0`.
- Lateral displacement is never a `linear.y`/`vy` command. It is a sequence of in-place rotation, `linear.x` motion, and in-place rotation back to entry yaw.
- Every generated velocity has `linear.y=0`; rotation primitives have `linear.x=0`; translation primitives have `angular.z=0`.
- Lateral motion is allowed only after the approved evidence window: median lateral error at least0.03 m, at least0.02 m greater than forward error, and sign consistency at least80%.
- Lateral primitives use `|linear.x|≤0.03 m/s`, `|angular.z|≤0.05 rad/s`, at most90° per turn, and restore entry yaw within3° before score evaluation.
- Any stale input, identity uncertainty, QR conflict, geofence risk, alarm, VCU fault, yaw drift, or timeout produces zero then `/disable`.
- Personnel negative-sample capture is the final task, after software, browser, no-motion, and robot movement validation.
- Use strict TDD: watch every new behavior test fail for the intended reason before production changes.
- Use the project venv `C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe` for tests.

---

### Task 1: Identity Anchor Classification

**Files:**
- Create: `work/mid360_identity_policy.py`
- Create: `work/test_mid360_identity_policy.py`

**Interfaces:**
- Consumes: `RobotLocationPrior(tracking_xy, timestamp, score)` from `work/mid360_identity_association.py`.
- Produces: `IdentityAnchorLevel`, `IdentityAnchor`, and `classify_identity_anchor(prior, receive_time, qr_fresh)`.

- [x] **Step 1: Write failing behavior tests**

```python
def prior(score, timestamp=10.0):
    return RobotLocationPrior((0.0, 0.0), timestamp, score)

def test_anchor_levels_are_derived_from_freshness_score_and_qr():
    self.assertEqual(classify_identity_anchor(prior(.95),10,True).level,IdentityAnchorLevel.QR_STRONG)
    self.assertEqual(classify_identity_anchor(prior(.85),10,False).level,IdentityAnchorLevel.PRIOR_STRONG)
    self.assertEqual(classify_identity_anchor(prior(.60),10,False).level,IdentityAnchorLevel.PRIOR_WEAK)
    self.assertEqual(classify_identity_anchor(prior(.39),10,False).level,IdentityAnchorLevel.NONE)
    self.assertEqual(classify_identity_anchor(prior(.99,9.4),10,True).level,IdentityAnchorLevel.NONE)
```

Also test booleans, NaN, score boundaries `.40/.80/.90`, future timestamps, and `qr_fresh=True` without a fresh prior. The break caught is a low/stale score being upgraded into a positive identity anchor.

- [x] **Step 2: Verify RED**

Run:

```powershell
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m unittest work.test_mid360_identity_policy -v
```

Expected: FAIL because `mid360_identity_policy` does not exist.

- [x] **Step 3: Implement the pure policy**

```python
class IdentityAnchorLevel(StrEnum):
    QR_STRONG="QR_STRONG"
    PRIOR_STRONG="PRIOR_STRONG"
    PRIOR_WEAK="PRIOR_WEAK"
    NONE="NONE"

@dataclass(frozen=True,slots=True)
class IdentityAnchor:
    level: IdentityAnchorLevel
    tracking_xy: tuple[float,float] | None
    score: float | None
    age_s: float | None
    reason: str
```

Use exact score ranges and0.50 s age from the specification. QR upgrades only a score≥0.90 fresh prior to `QR_STRONG`.

- [x] **Step 4: Verify GREEN and full regression**

Run the focused test and complete discovery suite. Require0 failures.

- [x] **Step 5: Commit**

```powershell
git add work/mid360_identity_policy.py work/test_mid360_identity_policy.py
git commit -m "feat: classify robot identity anchors"
```

### Task 2: Conservative LOST Reassociation and Soft Compatibility

**Files:**
- Modify: `work/mid360_stonesoup_tracking.py`
- Modify: `work/mid360_identity_association.py`
- Modify: `work/test_mid360_stonesoup_tracking.py`
- Modify: `work/test_mid360_identity_association.py`
- Modify: `work/mid360_tracking_regression.py`
- Modify: `work/test_mid360_tracking_regression.py`

**Interfaces:**
- Consumes: `IdentityAnchor` from Task1 and existing `RobotCandidate` values.
- Produces: `candidate_compatibility_cost(candidate, reference)` and `IdentityAwareRobotTracker.step(receive_time, candidates, prior=None, anchor=None)`.

- [x] **Step 1: Write RED tests for no-anchor LOST behavior**

```python
tracker.step(0.0,[robot],anchor=strong)
tracker.step(0.1,[robot],anchor=strong)
for t in (.2,.3,.4,.5,.6,.7): result=tracker.step(t,[],anchor=none)
self.assertEqual(result.state,TrackState.LOST)
for t in (.8,.9,1.0): result=tracker.step(t,[person_near_seed],anchor=none)
self.assertEqual(result.state,TrackState.LOST)
self.assertEqual(result.current_points_xyz.shape,(0,3))
```

Add separate tests that `PRIOR_WEAK` remains `IDENTITY_UNCERTAIN`, `PRIOR_STRONG` requires5 hits, and `QR_STRONG` requires3 hits. The break caught is the current0.80 m/two-hit automatic takeover.

- [x] **Step 2: Verify RED**

Run the two focused modules. Confirm failure shows a normal candidate returning to `TRACKING` under `NONE/PRIOR_WEAK`.

- [x] **Step 3: Implement conservative gating**

Intercept base tracker `LOST/UNINITIALIZED` before `_attempt_initialization`. Feed candidates only when anchor is `QR_STRONG` or `PRIOR_STRONG`; select nearest anchor candidate within0.35 m for QR and0.45 m for strong prior. Weak/none produces no candidate and never changes ID.

- [x] **Step 4: Write RED tests for soft compatibility**

Use literal synthetic candidates. Assert an XY-compatible candidate with a tenfold point-count jump and >2 normalized extent change is marked incompatible while ordinary distance-bin changes remain allowed. Assert the seven-point positive fixtures remain accepted by distance-binned reference envelopes.

- [x] **Step 5: Implement soft compatibility**

Track reference extent, center Z, height, point count, and radar-distance bin. Initial weights:

```text
extent normalized L2 squared: 0.45
center-Z delta/0.30:  0.20
height delta/0.30:    0.15
abs(log count ratio): 0.10
velocity discontinuity:0.10
```

Candidates with cost>3.0 become incompatible for identity association, yielding `IDENTITY_UNCERTAIN`; do not change the broad foreground candidate generator.

- [x] **Step 6: Run unanchored dynamic rejection and anchored positive regressions**

Run the four existing lidar-only dynamic NPZ routes with anchor NONE; require that none can create a confirmed robot identity and that Leg4 static identity lock is not resurrected. Separately replay the seven static QR archives with their known QR positions as `QR_STRONG`; require successful initialization where the current per-frame candidate provider yields a labelled candidate, and record QR14/QR17 candidate-fragmentation limits honestly. Save reports under `outputs/pointcloud/phase14_identity_unanchored_regression.json` and `phase14_identity_positive_regression.json` without adding large NPZ/RRD inputs to Git.

- [x] **Step 7: Commit**

```powershell
git add work/mid360_stonesoup_tracking.py work/mid360_identity_association.py work/mid360_tracking_regression.py work/test_mid360_stonesoup_tracking.py work/test_mid360_identity_association.py work/test_mid360_tracking_regression.py
git commit -m "fix: prevent unanchored robot ID takeover"
```

### Task 3: Robot Telemetry Quality Contract

**Files:**
- Modify: `work/robot_motion/mid360_ros2_bridge.py`
- Modify: `work/mid360_robot_bridge.py`
- Modify: `work/mid360_robot_control.py`
- Modify: `work/test_mid360_ros2_bridge.py`
- Modify: `work/test_mid360_robot_bridge.py`
- Modify: `work/test_mid360_robot_control.py`

**Interfaces:**
- Extends `RobotTelemetry` with `location_received_at`, `qr_yaw`, and existing QR receipt age.
- Extends `RobotControlSnapshot` with `location_x_m`, `location_y_m`, `location_yaw_deg`, `location_score`, `location_age_s`, `score_qualified`, `qr_age_s`, `qr_fresh`, `identity_anchor_level`, `identity_reason`, and `candidate_count`.

- [x] **Step 1: Write RED bridge conversion tests**

Feed one complete real-shaped telemetry payload with location `x=-.0023,y=1.0151,theta=-2.26895,score=.99963,age_s=.02` and detected QR21 age `.03`. Assert exact converted receipt times and snapshot fields. Add malformed/NaN/negative-age cases that return unavailable fields instead of invented zeros.

- [x] **Step 2: Verify RED**

Run bridge/control tests; require missing attributes rather than fixture errors.

- [x] **Step 3: Implement receipt-time fields and snapshot**

Use Windows local monotonic receipt time as the only clock domain. Store `location_received_at=timestamp-location.age_s` and existing `qr_detected_at`. `score_qualified` is display-only `score>=.90`; it does not imply fresh QR.

- [x] **Step 4: Verify remote bridge compatibility**

No robot-side protocol field addition is needed because remote telemetry already contains location XY/theta/score/age and detected QR XY/yaw/age. Compile the local/remote script and prove old complete payloads still decode.

- [x] **Step 5: Commit**

```powershell
git add work/robot_motion/mid360_ros2_bridge.py work/mid360_robot_bridge.py work/mid360_robot_control.py work/test_mid360_ros2_bridge.py work/test_mid360_robot_bridge.py work/test_mid360_robot_control.py
git commit -m "feat: expose robot localization quality"
```

### Task 4: Pure QR Quality Window

**Files:**
- Create: `work/mid360_qr_quality.py`
- Create: `work/test_mid360_qr_quality.py`

**Interfaces:**
- Produces `QrQualityConfig`, `QrQualitySample`, `QrQualityDecision`, and `QrQualityEvaluator.add(sample)`.

- [x] **Step 1: Write RED tests**

```python
samples=[sample(t=i*.05,score=.96,qr=True,code="00000021") for i in range(11)]
decision=feed(samples)
self.assertEqual(decision.state,"QUALIFIED")
self.assertAlmostEqual(decision.score_median,.96)
```

Add literal cases: score `.60–.70` fails, nine samples remain pending,79% pass ratio fails, wrong QR fails, stale QR fails, nonzero linear/angular chassis speed fails, timestamp regression raises, and `.90` boundary passes.

- [x] **Step 2: Verify RED**

Run focused test and confirm missing module failure.

- [x] **Step 3: Implement bounded evaluator**

Keep only0.50 s of samples. Require at least5 at the10 Hz coordinator rate, score median≥.90, qualifying ratio≥.80, QR fresh ratio≥.80, one target code, and four chassis speed components≤.01. Return `PENDING`, `QUALIFIED`, or `FAILED_WINDOW` with JSON-safe diagnostics.

- [x] **Step 4: Verify GREEN and commit**

```powershell
git add work/mid360_qr_quality.py work/test_mid360_qr_quality.py
git commit -m "feat: evaluate stable QR localization score"
```

### Task 5: Pure Differential-Drive QR Search Controller

**Files:**
- Create: `work/mid360_qr_search.py`
- Create: `work/test_mid360_qr_search.py`
- Create: `work/config/mount_v2_qr_search.json`

**Interfaces:**
- Produces `QrSearchConfig.from_json`, `QrSearchInput`, `QrSearchDecision`, and `QrSearchController.step(input)`.
- `QrSearchDecision` fields: `state`, `linear_x_mps`, `linear_y_mps`, `angular_z_radps`, `target_offset_m`, `best_score`, `best_offset_m`, `arrived`, `stop_reason`.

- [x] **Step 1: Write RED longitudinal tests**

Assert literal offset order `[0,.03,-.03,.06,-.06,.09,-.09]`, `|linear_x|≤.03`, `linear_y=0`, `angular_z=0`,0.015 m arrival tolerance,0.50 s hold per point,5 s point timeout,35 s longitudinal timeout, and immediate success when quality is qualified at entry.

- [x] **Step 2: Verify RED**

Confirm missing module/config failure.

- [x] **Step 3: Implement longitudinal planner**

Freeze `entry_xy/entry_yaw`. Compute offset targets along `[cos(yaw),sin(yaw)]`. Use signed `linear.x` only after verifying heading drift≤3°. Never request a turn in longitudinal state.

- [x] **Step 4: Write RED lateral-evidence tests**

Use hand-derived residuals. Cases:

```text
forward=.01,lateral=.04,10/10 same sign -> evidence true
forward=.03,lateral=.04               -> false (dominance<.02)
lateral=.029                           -> false
7/10 same sign                        -> false
QR stale or conflict                  -> false
```

Assert any nonzero angular command before evidence returns `LATERAL_EVIDENCE_REQUIRED`.

- [x] **Step 5: Implement lateral primitive sequence**

For proven lateral sign, emit only:

```text
TURN_OUT:  linear.x=0, linear.y=0, |angular.z|≤.05
MOVE_SIDE: |linear.x|≤.03, linear.y=0, angular.z=0
TURN_BACK: linear.x=0, linear.y=0, |angular.z|≤.05
HOLD:      all velocities=0
```

Offsets are3,6,9 cm in the proven sign. Each turn≤90°, timeout40 s, lateral phase≤240 s, and score is evaluated only in HOLD after entry yaw is restored within3°.

- [x] **Step 6: Write RED failure/return tests**

Assert score success stops immediately; all failure returns to best offset through legal primitives then reports `QR_SCORE_SEARCH_FAILED`; unsafe return reports `QR_SCORE_RETURN_FAILED`; stale identity/QR/geofence/VCU/yaw/timeout returns zero decision with exact stop reason.

- [x] **Step 7: Implement failure and best-point return**

No curved motion: reject any decision where `linear_x_mps !=0 and angular_z_radps !=0`; reject any `linear_y_mps !=0` unconditionally.

- [x] **Step 8: Verify all search tests and commit**

```powershell
git add work/mid360_qr_search.py work/test_mid360_qr_search.py work/config/mount_v2_qr_search.json
git commit -m "feat: plan bounded differential-drive QR search"
```

### Task 6: Coordinator Integration and Unified Stop

**Files:**
- Modify: `work/mid360_robot_control.py`
- Modify: `work/mid360_web_server.py`
- Modify: `work/test_mid360_robot_control.py`
- Modify: `work/test_mid360_robot_control_integration.py`
- Modify: `work/test_mid360_web_server.py`

**Interfaces:**
- Adds states `QR_SCORE_VERIFY`, `QR_LONGITUDINAL_SEARCH`, `QR_LATERAL_EVIDENCE`, `QR_LATERAL_TURN_OUT`, `QR_LATERAL_MOVE`, `QR_LATERAL_TURN_BACK`, `QR_SCORE_SEARCH_FAILED`, and `QR_SCORE_RETURN_FAILED`.
- Consumes Task4 quality decisions and Task5 velocity decisions.

- [x] **Step 1: Write RED no-motion integration test**

Feed current QR21-shaped telemetry with score `.99963`, fresh QR21, zero chassis velocities, external TRACKING and no alarm for0.51 s. Assert state sequence `QR_SCORE_VERIFY→ARRIVED`, at least5 zero frames, no nonzero command, and no `/disable` on success.

- [x] **Step 2: Write RED low-score search test**

Feed score samples `.60–.70`. Assert coordinator enters longitudinal search, emits only legal signed `linear.x`, no `linear.y`, no `angular.z`, and never reports ARRIVED.

- [x] **Step 3: Write RED lateral sequence test**

After full longitudinal failure, feed stable lateral residual evidence. Assert exact `TURN_OUT→MOVE_SIDE→TURN_BACK→HOLD`; no simultaneous linear/angular command, and no score sample is accepted during turns.

- [x] **Step 4: Implement coordinator integration**

When target QR position is confirmed, transition from external guidance to score verify rather than current immediate ARRIVED. Search controller owns final velocities; bridge refresh thread remains unchanged. Every search stop reason uses `clear_manual_velocity`, zero, then `disable`.

- [x] **Step 5: Add identity-control interlock tests**

Assert `COASTING/LOST/IDENTITY_UNCERTAIN`, weak/none anchor, alarm, QR conflict, stale bridge, VCU fault, or predicted fence exit stops an active search once and leaves `STOPPED_DISABLED`.

- [x] **Step 6: Verify focused/full tests and commit**

```powershell
git add work/mid360_robot_control.py work/mid360_web_server.py work/test_mid360_robot_control.py work/test_mid360_robot_control_integration.py work/test_mid360_web_server.py
git commit -m "feat: recover QR score with bounded search"
```

### Task 7: Monitoring Identity Evidence and Web UI

**Files:**
- Modify: `work/mid360_monitoring_engine.py`
- Modify: `work/mid360_web_api.py`
- Modify: `work/web/index.html`
- Modify: `work/web/app.js`
- Modify: `work/web/styles.css`
- Modify: `work/test_mid360_monitoring_engine.py`
- Modify: `work/test_mid360_web_api.py`
- Modify: `work/test_mid360_web_assets.py`

**Interfaces:**
- Monitoring snapshots add identity anchor/reason/candidate count.
- Robot-control snapshot fields from Task3 are rendered in the right panel.

- [x] **Step 1: Write RED monitoring/API tests**

Require JSON values for internal location, score, age, QR freshness, identity anchor/reason, candidate count, quality-window stats, search phase/current offset/best score. Verify `display_name` remains absent from tracking and API never accepts arbitrary XY velocity.

- [x] **Step 2: Implement monitoring contract**

Build `IdentityAnchor` each live frame from synchronized prior and bridge QR telemetry; pass it to identity tracker. Snapshot weak/none anchors even when no robot XY is emitted.

- [x] **Step 3: Write RED UI behavior tests**

Require actual served HTML IDs and state JSON use. Verify score renders as percentage, yaw in degrees, `linear.y` is never presented, longitudinal/lateral stages are distinct, and selecting a QR still does not move.

- [x] **Step 4: Implement UI**

Add compact internal-localization, identity, QR, and search readouts. Use Chinese labels `身份锚点`, `定位Score`, `二维码Fresh`, `纵向搜索`, `横向证据`, `横向搬移`. Do not add authentication or unrelated styling changes.

- [x] **Step 5: Run API/assets/node checks and commit**

```powershell
git add work/mid360_monitoring_engine.py work/mid360_web_api.py work/web work/test_mid360_monitoring_engine.py work/test_mid360_web_api.py work/test_mid360_web_assets.py
git commit -m "feat: display identity and QR search quality"
```

### Task 8: Full Offline, Simulation, and Browser Acceptance

**Files:**
- Modify: `work/test_mid360_robot_control_integration.py`
- Modify: `work/mid360_tracking_regression.py`
- Modify: `PROJECT_STATUS.md`, `task_plan.md`, `findings.md`, `progress.md`
- Create: `outputs/pointcloud/phase14_identity_positive_regression.json` (ignored evidence)
- Create: `outputs/pointcloud/phase14_qr_search_simulation.json` (ignored evidence)

- [x] **Step 1: Add end-to-end deterministic simulation**

Cover strong QR direct success, score `.65` longitudinal search, proven lateral sequence, score recovery, all stop reasons, and no-anchor person-shaped candidate remaining LOST. Assert exact velocity primitive legality.

- [x] **Step 2: Run complete verification**

```powershell
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m unittest discover -s work -p 'test_*.py'
& 'C:\CODE\mid360雷达\work\.venv-rerun\Scripts\python.exe' -m compileall -q work
node --check work/web/app.js
git diff --check
```

Require0 failures. Scan only added lines for secret-like literals. Do not stage runtime geofence files.

- [x] **Step 3: Browser QA on port8876**

Run branch demo or live-read-only service on8876. Verify desktop and390×844 layouts, score/yaw/identity/search labels, QR selection without command, WebSocket reconnect, and clean console.

- [x] **Step 4: Self-review against specification**

Audit every spec section. Mutation checks: removing no-anchor gate must fail; changing threshold to`.89` must fail; allowing `linear.y` or simultaneous linear/angular must fail; moving personnel task earlier must be visible in plan status.

- [x] **Step 5: Commit**

```powershell
git add PROJECT_STATUS.md task_plan.md findings.md progress.md work/test_mid360_robot_control_integration.py work/mid360_tracking_regression.py
git commit -m "test: verify identity rejection and QR search"
```

### Task 9: Current QR21 No-Motion Live Acceptance

- [x] Reconfirm strict robot identity, fresh QR21, `/location` score, disabled chassis, cmd/odom zero, VCU-safe inputs, LiDAR ONLINE, prior FRESH, TRACKING, and no alarm.
- [x] Start branch live service on8876 without replacing formal8766.
- [x] Observe at least1 s and require score-window `QUALIFIED`, `ARRIVED`, zero desired velocity throughout, no bridge motion command, and current QR ID21.
- [x] Save compact evidence `outputs/pointcloud/phase14_qr21_no_motion_acceptance.json` with timestamps, score stats, anchor level, state sequence, command count, hashes, and `motion_published=false`.
- [x] Run the fresh complete suite again. Any failure leaves formal8766 unchanged and robot disabled.

### Task 10: Incremental Differential-Drive Movement Acceptance

- [x] Before each step require robot identity anchor strong, Mid-360 TRACKING, target inside effective fence, no alarm, disabled/zero start, and the user-authorized development stop path.
- [x] Dry-run planner with bridge disconnected; confirm exact target vector and primitive sequence.
- [x] Explicitly enable and test longitudinal `+3 cm`; require `linear.y=0`, `angular.z=0`, actual displacement direction correct, then zero and `/disable`.
- [x] Repeat `-3 cm`; only after both pass extend to±6 cm and then±9 cm.
- [x] Starting QR21 score was above0.90, so record direct qualification and do not force a complete low-score search; transient score changes during deliberate jogs are evidence only.
- [x] Evaluate lateral residual evidence. Evidence rejected at11.47 mm lateral median, so no rotation and field test=`NOT_APPLICABLE`.
- [x] Lateral evidence did not pass; the conditional `±90°→linear.x→return yaw` field test was correctly skipped.
- [x] Verify physical manual stop plus simulated identity-loss, QR-conflict and stationary validation-geofence stop without crossing the physical fence.
- [x] Save compact command/odom/Mid-360/QR/score/identity/safety evidence and both observed failure paths in `phase14_incremental_motion_acceptance.json`; full raw jog time-series were not retained.

### Task 11: Personnel Negative Sample and Final Identity Acceptance

**This task runs last.**

**Status: DEFERRED BY USER / NOT A MERGE BLOCKER FOR THIS RUN.** The conservative no-anchor rejection is accepted now; a real personnel-labelled dataset remains a future calibration task.

- [ ] Keep robot stationary on a strong QR anchor and disabled. Record5 s baseline.
- [ ] Ask one person to walk, stop, and bend at approximately2 m,3 m, and the far test-zone edge, without touching or occluding the robot intentionally.
- [ ] Record bounded raw point-cloud sequences and candidate tables; label the robot from QR/high-score prior and all other moving candidates as personnel/unknown negatives.
- [ ] Replay a synthetic LOST window with anchor `NONE` and the personnel candidates inside the old0.80 m seed gate; require no robot ID takeover.
- [ ] Tune only soft compatibility weights if necessary. Never enable weak/none anchor reacquisition.
- [ ] Generate `outputs/pointcloud/phase14_person_negative_acceptance.json` with false takeover count, unknown-object detections, distances, candidate geometry, and hashes.
- [ ] When personnel sampling is resumed, run fresh complete tests and review again. For this run the user explicitly waived the personnel gate after software/no-motion/movement acceptance, so merge/restart formal8766 may proceed.

## Self-Review

- [x] Every production behavior has an explicit RED test before implementation.
- [x] No task creates or sends `linear.y/vy`; the plan tests it remains zero.
- [x] Lateral displacement uses only in-place rotation, `linear.x`, and in-place rotation back.
- [x] No-anchor and weak-anchor LOST cannot reacquire any candidate.
- [x] Score threshold, window, ratios, offset order, speeds, radii, yaw tolerance, and timeouts are exact.
- [x] Current high-score QR21 is accepted without motion before any movement test.
- [x] Runtime geofence files remain outside staged commits.
- [x] Personnel sample is the final task.
- [x] No placeholders or undefined cross-task interfaces remain.
