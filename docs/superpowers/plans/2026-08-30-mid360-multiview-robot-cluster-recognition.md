# Mid-360 Multiview Robot Cluster Recognition Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking. This execution is explicitly selected as inline execution in the current session; do not dispatch subagents.

**Goal:** Build, capture, train, and validate a view-angle/distance-conditioned soft robot-shape model with bounded merge/split candidate proposals while preserving fail-closed identity association.

**Architecture:** Keep GRID and optional Open3D DBSCAN as raw proposal providers, extract deterministic point-derived features into a new focused module, fit an immutable offline template, and rank raw/merged/split hypotheses with explicit cost components. Add a calibration-only capture controller to the candidate 8876 service; formal 8766 never exposes motion capture routes. Stone Soup remains the motion model and identity anchors remain the only authority for LOST reassociation.

**Tech Stack:** Python 3, NumPy, Stone Soup, optional Open3D, FastAPI/WebSocket, native HTML/CSS/Canvas JavaScript, unittest, existing ROS1 TCPROS point-cloud reader, existing persistent SSH/ROS2 robot bridge.

## Global Constraints

- Training positions are QR13, QR12, QR21, and QR18; collect eight 45-degree headings and 60 valid frames per window, at most 32 windows.
- QR17 is a difficult held-out validation point and must never enter template fitting.
- Distance bins are `NEAR < 2.0 m`, `MID 2.0–3.0 m`, and `FAR >= 3.0 m`; view bins are eight circular 45-degree bins with adjacent interpolation.
- A frame is valid only with matching fresh QR, fresh location score at least 0.95, QR_STRONG, TRACKING, CALIBRATED_BASE, ONLINE bridge without generation/reconnect change, disabled zero-speed chassis, permitted fence state, and no alarm.
- `NONE` and `PRIOR_WEAK` never authorize LOST robot identity recovery; templates are soft costs only.
- Evaluate at most 12 hypotheses per frame, including at most 6 generated MERGED/SPLIT hypotheses; merge at most three fragments.
- Held-out view candidate recall must be at least 95%; QR17 must reach at least 50/100 TRACKING only under QR_STRONG; 930 NONE-anchor frames must produce zero false robot recoveries.
- Corrected base-center error P95 must be at most 0.08 m and candidate generation/scoring P95 must be below 90 ms.
- Formal 8766 remains on the current version until candidate 8876 tests and field acceptance pass.
- No neural detector, multi-robot ID, online template learning, automatic gate relaxation, or extra repeated ROS CLI publisher/subscriber processes.

---

## File Structure

- Create `work/mid360_multiview_features.py`: context, deterministic point features, circular view/distance bins, and candidate observation contracts.
- Create `work/mid360_multiview_template.py`: robust template fit/load/save and decomposed soft scoring.
- Modify `work/mid360_candidate_providers.py`: normalize GRID/DBSCAN candidates and generate bounded MERGED/SPLIT hypotheses.
- Modify `work/mid360_stonesoup_tracking.py`: consume optional multiview scorer without replacing Kalman/Mahalanobis or identity anchors.
- Modify `work/mid360_robot_tracking.py`: add backward-compatible optional diagnostics to `RobotTrackResult`.
- Create `work/mid360_multiview_capture.py`: capture gate, bounded yaw sequence, per-window NPZ writer, manifest, and calibration-only controller.
- Modify `work/mid360_monitoring_engine.py`: optional frame observer and multiview context/diagnostic plumbing.
- Modify `work/mid360_web_api.py` and `work/mid360_web_server.py`: calibration routes only when an explicit capture controller is supplied.
- Create `work/mid360_multiview_regression.py`: template fitting and old/new A/B reports over holdouts, QR17, routes, and unanchored archives.
- Modify `work/web/index.html`, `work/web/app.js`, and `work/web/styles.css`: read-only multiview diagnostic card.
- Create `work/config/mount_v2_multiview_template.json`: versioned production template only after fit/acceptance.
- Create tests beside existing modules under `work/test_mid360_*.py`.

---

### Task 1: Deterministic view context and point-derived features

**Files:**
- Create: `work/mid360_multiview_features.py`
- Create: `work/test_mid360_multiview_features.py`

**Interfaces:**
- Consumes: `RobotCandidate` from `mid360_robot_tracking.py`.
- Produces: `wrap_angle_rad(value) -> float`, `relative_view_angle(robot_yaw_rad, sensor_xy, robot_xy) -> float`, `distance_bin(distance_m) -> str`, `CandidateObservation`, `MultiviewContext`, `CandidateFeatures`, and `extract_candidate_features(observation, context) -> CandidateFeatures`.

- [ ] **Step 1: Write failing behavior tests**

```python
def test_relative_view_is_circular_and_uses_lidar_to_robot_bearing():
    angle = relative_view_angle(math.radians(-179), (0, 0), (-1, 0))
    self.assertAlmostEqual(angle, math.radians(1), places=6)

def test_feature_extraction_is_copy_owned_and_deterministic():
    observation = CandidateObservation("GRID", ("g0",), candidate)
    first = extract_candidate_features(observation, context)
    candidate.points_xyz[:] = 999
    second = extract_candidate_features(CandidateObservation("GRID", ("g0",), original), context)
    self.assertEqual(first.to_dict(), second.to_dict())
    self.assertEqual(len(first.z_histogram), 6)
    self.assertEqual(len(first.xy_occupancy), 64)

def test_yaw_unavailable_disables_directional_features():
    features = extract_candidate_features(observation, replace(context, robot_yaw_rad=None))
    self.assertIsNone(features.view_angle_rad)
    self.assertIsNone(features.xy_occupancy)
    self.assertTrue(features.yaw_fallback_active)
```

- [ ] **Step 2: Run RED**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_multiview_features -v`
Expected: import failure because `mid360_multiview_features` does not exist.

- [ ] **Step 3: Implement the minimal feature module**

Use finite-value validation, 5/95 percentiles, XY covariance eigenvalues, six Z bins, 8×8 XY occupancy in robot-body coordinates, three height slices, non-empty 5 cm voxel count, and immutable tuples. Define view angle exactly as `wrap(robot_yaw - atan2(robot_y-sensor_y, robot_x-sensor_x))` and distance bins exactly as the global constraints.

- [ ] **Step 4: Run GREEN and full local regression**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_multiview_features work.test_mid360_candidate_providers work.test_mid360_stonesoup_tracking -v`
Expected: all tests pass without warnings.

- [ ] **Step 5: Commit**

```powershell
git add work/mid360_multiview_features.py work/test_mid360_multiview_features.py
git commit -m "feat: extract deterministic multiview robot features"
```

### Task 2: Robust multiview template fit, persistence, and scoring

**Files:**
- Create: `work/mid360_multiview_template.py`
- Create: `work/test_mid360_multiview_template.py`

**Interfaces:**
- Consumes: `CandidateFeatures` from Task 1 and labelled capture records from Task 5.
- Produces: `TemplateCell`, `MultiviewTemplate`, `TemplateScore`, `fit_multiview_template(samples, *, excluded_qr_ids=("00000017",))`, `score_multiview_candidate(template, features)`, `save_multiview_template(path, template, manifest_sha256)`, and `load_multiview_template(path)`.

- [ ] **Step 1: Write failing fit/load/score tests**

```python
def test_fit_excludes_qr17_and_holds_two_opposite_views_per_qr():
    template, report = fit_multiview_template(samples)
    self.assertNotIn("00000017", report["training_qr_ids"])
    self.assertEqual(report["holdout_windows_per_training_qr"], 2)

def test_adjacent_view_interpolation_is_continuous():
    left = score_multiview_candidate(template, feature_at(44.9))
    right = score_multiview_candidate(template, feature_at(45.1))
    self.assertLess(abs(left.total_cost - right.total_cost), 0.05)

def test_yaw_fallback_cannot_report_directional_support():
    score = score_multiview_candidate(template, yawless_feature)
    self.assertFalse(score.directional_used)
    self.assertGreater(score.low_support_penalty, 0)

def test_template_round_trip_requires_manifest_hash_and_schema(tmp_path):
    save_multiview_template(path, template, "a" * 64)
    self.assertEqual(load_multiview_template(path), template)
```

- [ ] **Step 2: Run RED**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_multiview_template -v`
Expected: import failure because the template module is absent.

- [ ] **Step 3: Implement robust cells and decomposed cost**

Fit median and MAD with numeric floors, retain source window IDs and support counts, choose two approximately opposite relative-view holdouts per QR deterministically, interpolate adjacent circular cells, and add low-distance-support penalty. Return named cost components: `shape_cost`, `height_profile_cost`, `distance_support_cost`, `completeness_cost`, and `low_support_penalty`.

- [ ] **Step 4: Run GREEN**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_multiview_template work.test_mid360_multiview_features -v`
Expected: all tests pass and JSON round-trip is exact.

- [ ] **Step 5: Commit**

```powershell
git add work/mid360_multiview_template.py work/test_mid360_multiview_template.py
git commit -m "feat: fit versioned multiview robot templates"
```

### Task 3: Bounded raw, merged, and split candidate hypotheses

**Files:**
- Modify: `work/mid360_candidate_providers.py`
- Modify: `work/test_mid360_candidate_providers.py`

**Interfaces:**
- Consumes: GRID/DBSCAN providers, `CandidateObservation`, `MultiviewContext`, and optional predicted/anchor XY.
- Produces: `CandidateProposalConfig`, `MultiviewCandidateProvider.generate(foreground_xyz, context, *, predicted_xy=None, anchor_xy=None) -> tuple[CandidateObservation, ...]`.

- [ ] **Step 1: Write failing proposal tests**

```python
def test_two_adjacent_fragments_offer_one_penalized_merge_without_removing_raw():
    proposals = provider.generate(points, context, anchor_xy=(0.2, 0.1))
    self.assertEqual([p.source for p in proposals[:2]], ["GRID", "GRID"])
    merged = [p for p in proposals if p.source == "MERGED"]
    self.assertEqual(len(merged), 1)
    self.assertEqual(len(merged[0].fragment_ids), 2)

def test_oversized_anchor_intersecting_blob_offers_stable_split():
    proposals = provider.generate(blob, context, anchor_xy=(0.0, 0.0))
    self.assertTrue(any(p.source == "SPLIT" for p in proposals))

def test_none_anchor_and_no_prediction_cannot_create_split_identity_candidate():
    proposals = provider.generate(blob, yawless_context, predicted_xy=None, anchor_xy=None)
    self.assertFalse(any(p.source == "SPLIT" for p in proposals))

def test_proposal_caps_are_deterministic():
    proposals = provider.generate(clutter, context, anchor_xy=(0, 0))
    self.assertLessEqual(len(proposals), 12)
    self.assertLessEqual(sum(p.source in {"MERGED", "SPLIT"} for p in proposals), 6)
```

- [ ] **Step 2: Run RED**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_candidate_providers -v`
Expected: failures for missing `CandidateProposalConfig` and `MultiviewCandidateProvider`.

- [ ] **Step 3: Implement deterministic bounded hypotheses**

Preserve every raw candidate that passes baseline geometry until the 12-item deterministic evaluation cap. Merge only XY/Z-adjacent fragments consistent with anchor/prediction, at most three fragments. Split only oversized anchor/prediction-intersecting blobs using finer local voxel components first and local DBSCAN second when available. Record source, fragment IDs, completeness, and complexity penalty; never silently substitute DBSCAN when Open3D is absent.

- [ ] **Step 4: Run GREEN and provider baseline regression**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_candidate_providers -v`
Expected: old GRID ownership/center tests and new caps all pass.

- [ ] **Step 5: Commit**

```powershell
git add work/mid360_candidate_providers.py work/test_mid360_candidate_providers.py
git commit -m "feat: propose bounded merged and split robot clusters"
```

### Task 4: Stone Soup soft-cost integration and diagnostic result contract

**Files:**
- Modify: `work/mid360_robot_tracking.py`
- Modify: `work/mid360_stonesoup_tracking.py`
- Modify: `work/mid360_identity_association.py`
- Modify: `work/test_mid360_stonesoup_tracking.py`
- Modify: `work/test_mid360_identity_association.py`

**Interfaces:**
- Consumes: observations from Task 3 and `score_multiview_candidate` from Task 2.
- Produces: backward-compatible `RobotTrackResult.diagnostics: dict | None`, `StoneSoupRobotTracker(..., multiview_scorer=None)`, and decomposed selected-candidate diagnostics.

- [ ] **Step 1: Write failing association tests**

```python
def test_motion_gate_remains_primary_and_template_breaks_only_in_gate_tie():
    result = tracker.step(1.0, [near_bad_shape, near_good_shape])
    self.assertTrue(np.allclose(result.position_xyz[:2], near_good_shape.center_xyz[:2]))
    self.assertIn("motion_mahalanobis_cost", result.diagnostics)
    self.assertIn("template_cost", result.diagnostics)

def test_none_anchor_still_rejects_perfect_template_after_lost():
    none_anchor = IdentityAnchor(IdentityAnchorLevel.NONE, None, None, None, "NO_PRIOR")
    result = identity_tracker.step(5.0, [perfect], prior=None, anchor=none_anchor)
    self.assertIn(result.state, {TrackState.LOST, TrackState.IDENTITY_UNCERTAIN})

def test_yaw_fallback_never_upgrades_anchor_authority():
    result = identity_tracker.step(5.0, [perfect_yawless], prior=weak_prior)
    self.assertEqual(result.identity_anchor_level, "PRIOR_WEAK")
    self.assertNotEqual(result.state, TrackState.TRACKING)
```

- [ ] **Step 2: Run RED**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_stonesoup_tracking work.test_mid360_identity_association -v`
Expected: failures for missing scorer/diagnostic contract.

- [ ] **Step 3: Implement optional scorer without changing authority**

Keep Kalman prediction, Mahalanobis gate, confirmation counts, COASTING, and identity-anchor logic. Inside the eligible motion gate, rank by decomposed total cost; use the existing compatibility cost when no template/yaw exists. Never update the offline template online. Add immutable scalar/list diagnostics only; do not store NumPy arrays in snapshots.

- [ ] **Step 4: Run GREEN plus all tracking tests**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_robot_tracking work.test_mid360_stonesoup_tracking work.test_mid360_identity_association work.test_mid360_identity_policy -v`
Expected: all old and new state-machine tests pass.

- [ ] **Step 5: Commit**

```powershell
git add work/mid360_robot_tracking.py work/mid360_stonesoup_tracking.py work/mid360_identity_association.py work/test_mid360_stonesoup_tracking.py work/test_mid360_identity_association.py
git commit -m "feat: rank tracked candidates with multiview soft costs"
```

### Task 5: Calibration-only capture controller and immutable NPZ windows

**Files:**
- Create: `work/mid360_multiview_capture.py`
- Create: `work/test_mid360_multiview_capture.py`
- Modify: `work/mid360_monitoring_engine.py`
- Modify: `work/mid360_web_api.py`
- Modify: `work/mid360_web_server.py`
- Modify: `work/test_mid360_monitoring_engine.py`
- Modify: `work/test_mid360_web_api.py`

**Interfaces:**
- Consumes: full foreground frames from `LiveMonitoringEngine`, control/telemetry from the existing persistent bridge, QR target definitions, and Task 1 feature contracts.
- Produces: `CaptureGateSnapshot`, `evaluate_capture_gate(snapshot, expected_qr_id, bridge_generation)`, `MultiviewWindowWriter`, `MultiviewCaptureController.start(qr_id, heading_offsets_deg)`, `.cancel()`, `.snapshot()`, and optional FastAPI routes under `/api/calibration/multiview/*` only when a controller is injected.

- [ ] **Step 1: Write failing gate, writer, and route tests**

```python
def test_gate_requires_disabled_zero_motion_qr_strong_and_stable_generation():
    verdict = evaluate_capture_gate(valid_snapshot, "00000021", bridge_generation=3)
    self.assertTrue(verdict.accepted)
    invalid = evaluate_capture_gate(
        replace(valid_snapshot, chassis_enabled=True),
        "00000021",
        bridge_generation=3,
    )
    self.assertFalse(invalid.accepted)
    self.assertEqual(invalid.reason, "CHASSIS_ENABLED")

def test_generation_change_discards_whole_window_instead_of_splicing():
    writer.accept(frame(1, generation=2))
    writer.accept(frame(2, generation=3))
    self.assertEqual(writer.valid_frame_count, 0)
    self.assertEqual(writer.last_reject_reason, "BRIDGE_GENERATION_CHANGED")

def test_npz_round_trip_has_points_offsets_labels_and_sha256(tmp_path):
    artifact = writer.finalize(tmp_path / "window.npz")
    loaded = np.load(artifact.path, allow_pickle=False)
    self.assertIn("points_xyz", loaded)
    self.assertIn("frame_offsets", loaded)
    self.assertIn("metadata_json", loaded)
    self.assertEqual(len(artifact.sha256), 64)

def test_calibration_routes_are_absent_without_explicit_controller():
    response = TestClient(build_app(capture_controller=None)).post("/api/calibration/multiview/start")
    self.assertEqual(response.status_code, 404)
```

- [ ] **Step 2: Run RED**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_multiview_capture work.test_mid360_monitoring_engine work.test_mid360_web_api -v`
Expected: capture import fails and calibration route is absent.

- [ ] **Step 3: Implement capture gate and bounded yaw sequence**

Add an optional frame observer to `LiveMonitoringEngine` that receives copy-owned full foreground points and the already-produced snapshot. The controller rotates with the persistent bridge at at most `0.05 rad/s`, uses odom yaw delta from the initial anchor, stops within 2 degrees, clears velocity, waits for cmd/odom angular speed at most 0.01, disables, and only then opens the 60-frame window. Each window times out after 20 seconds, rejects generation/reconnect/QR/motion/alarm changes atomically, and writes SHA-256 plus rejection counts. Cancellation and every exception clear velocity and send disable.

- [ ] **Step 4: Run GREEN and fail-path integration tests**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_multiview_capture work.test_mid360_monitoring_engine work.test_mid360_web_api work.test_mid360_robot_bridge work.test_mid360_robot_control_integration -v`
Expected: all tests pass; route remains unavailable in normal app.

- [ ] **Step 5: Commit**

```powershell
git add work/mid360_multiview_capture.py work/test_mid360_multiview_capture.py work/mid360_monitoring_engine.py work/mid360_web_api.py work/mid360_web_server.py work/test_mid360_monitoring_engine.py work/test_mid360_web_api.py
git commit -m "feat: capture gated multiview robot windows"
```

### Task 6: Offline template build and old/new A/B regression

**Files:**
- Create: `work/mid360_multiview_regression.py`
- Create: `work/test_mid360_multiview_regression.py`
- Create after capture: `work/config/mount_v2_multiview_template.json`

**Interfaces:**
- Consumes: capture manifest/NPZ, Tasks 1–4, existing static archives, four dynamic routes, Phase 14 anchored/unanchored inputs, reference calibration.
- Produces: `build_template_from_manifest`, `evaluate_holdouts`, `evaluate_qr17`, `evaluate_unanchored`, `compare_baseline_candidate_pipeline`, and a single deterministic JSON report with explicit acceptance checks.

- [ ] **Step 1: Write failing report-verdict tests**

```python
def test_report_cannot_pass_with_qr17_below_half_tracking():
    report = accepted_report(qr17_tracking_frames=49)
    self.assertFalse(evaluate_acceptance(report)["accepted"])

def test_report_cannot_trade_unanchored_false_recovery_for_recall():
    report = accepted_report(unanchored_false_recoveries=1)
    self.assertFalse(evaluate_acceptance(report)["accepted"])

def test_all_numeric_and_runtime_gates_pass_together():
    verdict = evaluate_acceptance(accepted_report())
    self.assertTrue(verdict["accepted"])
    self.assertTrue(all(verdict["checks"].values()))
```

- [ ] **Step 2: Run RED**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_multiview_regression -v`
Expected: import failure for the missing regression module.

- [ ] **Step 3: Implement deterministic training and A/B report**

Hash every source artifact, reject QR17 in training, report per-window recall/rank/cost/source, GRID/DBSCAN/MERGED/SPLIT wins, center error, candidate counts, processing P50/P95/max, QR17 state distribution, route coverage, and unanchored false recoveries. Compare baseline and new pipeline on the same frame sequence and configuration.

- [ ] **Step 4: Run GREEN and frozen historical smoke**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_multiview_regression work.test_mid360_tracking_regression -v`
Expected: all verdict tests pass; missing live capture data is reported as `DATASET_INCOMPLETE`, never as success.

- [ ] **Step 5: Commit code before field data**

```powershell
git add work/mid360_multiview_regression.py work/test_mid360_multiview_regression.py
git commit -m "feat: compare multiview cluster recognition offline"
```

### Task 7: Read-only API and web diagnostics

**Files:**
- Modify: `work/mid360_monitoring_engine.py`
- Modify: `work/web/index.html`
- Modify: `work/web/app.js`
- Modify: `work/web/styles.css`
- Modify: `work/test_mid360_web_assets.py`
- Modify: `work/test_mid360_monitoring_engine.py`

**Interfaces:**
- Consumes: selected candidate diagnostics from Task 4.
- Produces: snapshot keys `view_angle_deg`, `view_angle_source`, `view_bin`, `distance_m`, `distance_bin`, `template_version`, `template_cost`, `template_support_count`, `candidate_source`, `candidate_fragment_count`, `candidate_point_count`, `candidate_completeness`, `candidate_total_cost`, `candidate_count_raw`, `candidate_count_evaluated`, and `yaw_fallback_active`.

- [ ] **Step 1: Write failing snapshot/asset tests**

```python
def test_tracking_snapshot_exposes_only_json_safe_multiview_scalars():
    diagnostics = snapshot["tracking"]["multiview"]
    json.dumps(diagnostics, allow_nan=False)
    self.assertEqual(diagnostics["candidate_source"], "MERGED")

def test_dashboard_labels_fallback_without_renaming_robot_contract():
    self.assertIn("相对视角", html)
    self.assertIn("方向模板未启用", javascript)
    self.assertNotIn("display_name", javascript)
```

- [ ] **Step 2: Run RED**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_monitoring_engine work.test_mid360_web_assets -v`
Expected: missing multiview snapshot/card assertions fail.

- [ ] **Step 3: Implement bounded diagnostics and card**

Keep the existing “机器人” label and tracking contract. Add one compact diagnostic card with relative view, distance bucket, source, fragments/points, template cost/support, evaluated count, and explicit yaw fallback text. Never render unknown foreground as robot.

- [ ] **Step 4: Run GREEN and JavaScript syntax check**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_monitoring_engine work.test_mid360_web_assets work.test_mid360_web_api -v`
Run: `node --check work/web/app.js`
Expected: tests pass and Node exits 0.

- [ ] **Step 5: Commit**

```powershell
git add work/mid360_monitoring_engine.py work/web/index.html work/web/app.js work/web/styles.css work/test_mid360_monitoring_engine.py work/test_mid360_web_assets.py
git commit -m "feat: show multiview tracking diagnostics"
```

### Task 8: Full 32-window field capture and template freeze

**Files:**
- Create locally ignored: `outputs/pointcloud/phase18_multiview/*.npz`
- Create locally ignored: `outputs/pointcloud/phase18_multiview_capture_manifest.json`
- Create: `work/config/mount_v2_multiview_template.json`
- Create locally ignored: `outputs/pointcloud/phase18_multiview_fit_report.json`

**Interfaces:**
- Consumes: candidate 8876 calibration mode and Tasks 1–6.
- Produces: frozen data manifest, versioned template, and fit/holdout metrics.

- [ ] **Step 1: Prepare isolated candidate runtime**

Stop formal 8766 only immediately before candidate live launch, verify no second robot bridge remains, start candidate 8876 with explicit capture root, and require ONLINE generation stable, QR_STRONG/TRACKING/INSIDE, alarm false, and disabled zero-speed chassis.

- [ ] **Step 2: Capture QR13/QR12/QR21/QR18**

For each QR, use existing Go to, require score at least 0.95 and fresh matching QR, then run eight 45-degree capture windows. Do not retry a failed window with the identical unresolved condition; record the rejection, diagnose it, and only retry after state recovery. Keep progress updates at least once per QR.

- [ ] **Step 3: Verify artifacts before fitting**

Run: `.\.venv-rerun\Scripts\python.exe work/mid360_multiview_capture.py verify --manifest outputs/pointcloud/phase18_multiview_capture_manifest.json`
Expected: all 32 windows are valid, every accepted window has 60 valid frames, all SHA-256 values match, no generation-spliced window, and every QR retains six training plus two holdout directions. The 90% design threshold is only the capture-process health floor; deployment waits for the complete per-QR split.

- [ ] **Step 4: Fit and evaluate holdouts**

Run: `.\.venv-rerun\Scripts\python.exe work/mid360_multiview_regression.py fit --manifest outputs/pointcloud/phase18_multiview_capture_manifest.json --template work/config/mount_v2_multiview_template.json --output outputs/pointcloud/phase18_multiview_fit_report.json`
Expected: QR17 absent from training, held-out recall at least 95%, base-center P95 at most 0.08 m, and source hashes embedded.

- [ ] **Step 5: Commit only the accepted template/config**

```powershell
git add work/config/mount_v2_multiview_template.json
git commit -m "data: freeze mount-v2 multiview robot template"
```

### Task 9: QR17, dynamic, unanchored, candidate 8876, and final deployment

**Files:**
- Create locally ignored: `outputs/pointcloud/phase18_multiview_ab_regression.json`
- Create locally ignored: `outputs/pointcloud/phase18_multiview_field_acceptance.json`
- Modify: `PROJECT_STATUS.md`
- Modify: `task_plan.md`
- Modify: `findings.md`
- Modify: `progress.md`

**Interfaces:**
- Consumes: frozen template and all prior regression/field contracts.
- Produces: final acceptance decision and deployment evidence.

- [ ] **Step 1: Run complete offline A/B regression**

Run: `.\.venv-rerun\Scripts\python.exe work/mid360_multiview_regression.py evaluate --template work/config/mount_v2_multiview_template.json --artifact-root outputs/pointcloud --output outputs/pointcloud/phase18_multiview_ab_regression.json`
Expected: holdouts at least 95%, QR18 no regression, QR17 at least 50/100 TRACKING only with QR_STRONG, existing route coverage no regression, 930 NONE-anchor false recoveries 0, candidate cap respected, and processing P95 below 90 ms.

- [ ] **Step 2: Run full automated suite and static checks**

Run: `.\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -v`
Run: `.\.venv-rerun\Scripts\python.exe -m compileall -q work`
Run: `node --check work/web/app.js`
Run: `git diff --check`
Expected: zero failures, zero syntax errors, and clean diff check.

- [ ] **Step 3: Validate candidate 8876 routes and browser**

Exercise QR13, QR12, QR21, QR18 and conditionally QR17. For every leg record start identity/fence/bridge generation, result, score, selected candidate source/cost, final cmd/odom zero, and any fail-closed stop. Open 8876 in the in-app browser and verify map, robot label, Go to/Stop, multiview diagnostics, yaw fallback copy, and no calibration controls in the normal dashboard.

- [ ] **Step 4: Self-review requirements and update project memory files**

Check every acceptance item in the design spec against the two Phase 18 reports. Record exact passes, failures, deferred person-negative data, and any QR17 observability limitation in `PROJECT_STATUS.md`, `task_plan.md`, `findings.md`, and `progress.md`; never convert a partial QR17 result into full completion.

- [ ] **Step 5: Finish branch, merge locally, and redeploy formal 8766**

Use `finishing-a-development-branch`; require a clean feature diff and fresh full suite, then fast-forward/merge into local `main` without overwriting unrelated runtime artifacts. Stop candidate 8876, start formal 8766 from main, and verify one fresh live snapshot: LiDAR/prior/bridge healthy, TRACKING with trustworthy identity, fence/alarm state valid, Go to readiness accurate, and robot disabled/zero unless an explicit test is running.

- [ ] **Step 6: Final commit for evidence/docs**

```powershell
git add PROJECT_STATUS.md task_plan.md findings.md progress.md
git commit -m "docs: record phase18 multiview acceptance"
```
