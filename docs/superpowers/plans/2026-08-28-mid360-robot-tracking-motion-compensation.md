# Mid-360 Robot Tracking and Motion Compensation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add deterministic single-robot candidate extraction, temporal tracking, Rerun visualization, and a translation-compensated 500 ms robot point layer to the existing read-only Mid-360 pipeline.

**Architecture:** A new pure NumPy module owns robot candidate generation, α-β tracking, state transitions, robot-only point-window compensation, and metrics. The existing point-cloud pipeline still owns background subtraction and ground-frame transforms; the Viewer owns CLI wiring and Rerun logging. Static recorded sequences prove tracking first, followed by a separately gated moving-sequence capture for compensation evidence.

**Tech Stack:** Python 3.13, NumPy 2.x, unittest, Rerun SDK/CLI 0.36.3, NPZ/RRD/JSON.

## Global Constraints

- Input is local NPZ or read-only ROS 1 `/livox/lidar`; no publishing, service calls, robot control, driver changes, or radar configuration changes.
- World coordinates remain right-handed Z-up `mid360_ground` in metres.
- Tracking is single-target and uses an explicit initial XY hint; it must not jump to an unconstrained distant foreground cluster.
- Motion compensation shifts only associated robot points; raw scene, background, and the existing dense layer remain unchanged.
- The implementation uses NumPy only and must not import Rerun or access the network from `mid360_robot_tracking.py`.
- Existing CLI behavior remains available through `--disable-robot-tracking`.
- Every task uses TDD and ends with a focused commit using the existing local one-shot Git identity convention.

---

### Task 1: Robot candidate generation

**Files:**
- Create: `work/mid360_robot_tracking.py`
- Create: `work/test_mid360_robot_tracking.py`

**Interfaces:**
- Consumes: finite world-frame foreground `ndarray[N,3]`.
- Produces: `RobotTrackingConfig`, `RobotCandidate`, and `generate_robot_candidates(foreground_xyz, config) -> list[RobotCandidate]`.

- [ ] **Step 1: Write configuration and geometry RED tests**

Create tests that require:

```python
config = RobotTrackingConfig(grid_size_m=0.15, z_min_m=0.1, z_max_m=1.7)
candidates = generate_robot_candidates(points, config)
self.assertEqual(len(candidates), 2)
self.assertTrue(np.allclose(candidates[0].center_xyz, expected_center))
```

Cover two vertically separated point layers sharing XY cells, two spatially separated objects, robust 5th/95th percentile bounds, copy ownership, deterministic ordering, malformed shapes, non-finite inputs, bool/nonnumeric values, and invalid threshold relationships.

- [ ] **Step 2: Run focused tests and require RED**

Run:

```powershell
python -m unittest work/test_mid360_robot_tracking.py -v
```

Expected failure: import/module or required names do not exist.

- [ ] **Step 3: Implement immutable configuration and candidate type**

Implement frozen dataclasses with these stable fields:

```python
@dataclass(frozen=True)
class RobotTrackingConfig:
    grid_size_m: float = 0.15
    z_min_m: float = 0.10
    z_max_m: float = 1.70
    min_points: int = 12
    max_points: int = 5000
    min_horizontal_extent_m: float = 0.05
    max_horizontal_extent_m: float = 1.20
    min_height_m: float = 0.20
    max_height_m: float = 1.80
    initial_gate_m: float = 0.80
    association_gate_m: float = 0.50
    confirm_hits: int = 2
    max_missed_frames: int = 5
    alpha: float = 0.60
    beta: float = 0.15
    extent_alpha: float = 0.40
    window_seconds: float = 0.50

@dataclass(frozen=True)
class RobotCandidate:
    points_xyz: np.ndarray
    center_xyz: np.ndarray
    min_xyz: np.ndarray
    max_xyz: np.ndarray
    extent_xyz: np.ndarray
    point_count: int
    score: float = math.inf
```

Reject bools where numeric values are expected, non-finite values, non-positive durations/gates, invalid min/max ordering, and non-integer count settings.

- [ ] **Step 4: Implement XY connected-component candidates**

Quantize XY with `floor(xy / grid_size_m)`, build cell-to-point indices, traverse deterministic sorted 8-neighbour components, recover all 3D points, compute median center and 5th/95th percentile bounds, apply geometry filters, own copies, and sort candidates by `(-point_count, center_x, center_y)`.

- [ ] **Step 5: Run tests and commit**

Run the focused tests, then the existing 58-test suite. Commit:

```powershell
git add work/mid360_robot_tracking.py work/test_mid360_robot_tracking.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: add deterministic Mid-360 robot candidates"
```

### Task 2: α-β single-target tracker and state machine

**Files:**
- Modify: `work/mid360_robot_tracking.py`
- Modify: `work/test_mid360_robot_tracking.py`

**Interfaces:**
- Consumes: candidate lists, finite monotonic receive time, explicit initial XY.
- Produces: `TrackState`, `RobotTrackResult`, and `RobotTracker.step(receive_time, candidates) -> RobotTrackResult`.

- [ ] **Step 1: Write tracker RED tests**

Require stable integer state codes and exact behavior:

```python
tracker = RobotTracker(initial_xy=np.array([0.0, 0.0]), config=config)
first = tracker.step(0.0, [candidate_at(0.05, 0.0)])
second = tracker.step(0.1, [candidate_at(0.10, 0.0)])
self.assertEqual(second.state, TrackState.TRACKING)
```

Cover confirmation hits, distant distractor rejection, nearest predicted candidate selection, geometry/point-count tie breaking, constant-velocity convergence, time validation, five-frame coasting, reacquisition, transition to LOST, LOST reinitialization only near the explicit hint, empty current points during COASTING/LOST, and owned result arrays.

- [ ] **Step 2: Run focused tests and require RED**

Expected failure: `RobotTracker`, `TrackState`, and `RobotTrackResult` are missing.

- [ ] **Step 3: Implement state and result contracts**

Use:

```python
class TrackState(IntEnum):
    UNINITIALIZED = 0
    TRACKING = 1
    COASTING = 2
    LOST = 3

@dataclass(frozen=True)
class RobotTrackResult:
    state: TrackState
    position_xyz: np.ndarray | None
    velocity_xy: np.ndarray
    extent_xyz: np.ndarray | None
    current_points_xyz: np.ndarray
    candidate_count: int
    association_distance_m: float | None
    hit_count: int
    missed_frames: int
```

- [ ] **Step 4: Implement prediction, scoring, update, and transitions**

Distance-gate before scoring. Score finite gated candidates by normalized planar distance plus smaller extent and point-count deviation terms. Apply α-β update to XY, exponential smoothing to Z/extent, and preserve the explicit initial hint for LOST reinitialization. Never attach a far candidate merely because it is largest.

- [ ] **Step 5: Run focused/full tests and commit**

Commit:

```powershell
git add work/mid360_robot_tracking.py work/test_mid360_robot_tracking.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: track one Mid-360 robot over time"
```

### Task 3: Robot-only compensation window and tracking metrics

**Files:**
- Modify: `work/mid360_robot_tracking.py`
- Modify: `work/test_mid360_robot_tracking.py`

**Interfaces:**
- Consumes: valid TRACKING results and robot candidate points.
- Produces: `RobotPointWindow`, `RobotTrackingMetrics`, and `process_robot_frame(...) -> RobotFrameOutput`.

- [ ] **Step 1: Write compensation and metrics RED tests**

Require:

```python
window.add(0.0, old_points, np.array([0.0, 0.0, 0.5]))
window.add(0.5, current_points, np.array([1.0, 0.0, 0.5]))
compensated = window.compensated(np.array([1.0, 0.0, 0.5]))
self.assertTrue(np.allclose(np.median(compensated[:len(old_points)], axis=0), [1.0, 0.0, 0.5]))
```

Cover inclusive 500 ms boundary, eviction beyond boundary, copy ownership, monotonic time, empty state, pure translation, no input mutation, COASTING/LOST not adding points, and metrics for coverage, state counts, center P95-P05, speed median, max jump, and final compensated count.

- [ ] **Step 2: Run focused tests and require RED**

Expected failure: window, output, and metrics contracts are missing.

- [ ] **Step 3: Implement window and orchestration**

Add:

```python
@dataclass(frozen=True)
class RobotFrameOutput:
    track: RobotTrackResult
    candidates: tuple[RobotCandidate, ...]
    compensated_points_xyz: np.ndarray

def process_robot_frame(foreground_xyz, receive_time, tracker, point_window, config): ...
```

Only a TRACKING result with non-empty current points is added to `RobotPointWindow`; otherwise compensation returns `(0,3)`.

- [ ] **Step 4: Implement bounded metrics**

Store scalar state/center/speed/jump samples only, not point clouds. `summary()` returns JSON-safe counts and nullable vectors, including `tracking_coverage`, `center_p95_minus_p05_xyz_m`, `planar_center_span_m`, `speed_median_mps`, and `max_planar_jump_m`.

- [ ] **Step 5: Run focused/full tests and commit**

Commit:

```powershell
git add work/mid360_robot_tracking.py work/test_mid360_robot_tracking.py
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: compensate tracked robot point windows"
```

### Task 4: Viewer CLI and Rerun integration

**Files:**
- Modify: `work/mid360_rerun_viewer.py`
- Modify: `work/test_mid360_rerun_viewer.py`
- Modify: `work/README_RERUN_zh.md`

**Interfaces:**
- Consumes: Task 3 tracking contracts and existing `foreground_world` per frame.
- Produces: CLI seed/config behavior, new Rerun entities/diagnostics, and tracking summary fields.

- [ ] **Step 1: Write Viewer integration RED tests**

Test parser validation for paired initial X/Y, finite positive tracking parameters, motion-JSON fallback, missing seed failure, disabled-tracking compatibility, lazy imports, exact entity paths, explicit clearing when no measurement, bounded trajectory length, state integer codes, and final JSON metrics.

- [ ] **Step 2: Run Viewer tests and require RED**

Run:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

- [ ] **Step 3: Add CLI configuration and seed resolution**

Add `--initial-robot-x`, `--initial-robot-y`, `--robot-gate-m`, `--robot-max-missed`, `--robot-grid-m`, and `--disable-robot-tracking`. Validate paired seed options during parsing; resolve fallback from `motion_json["after_move"]["center_median_xyz_m"]` before starting Rerun.

- [ ] **Step 4: Integrate per-frame tracking**

Instantiate one tracker, one robot window, and one metrics object per run. Feed `foreground_world` after the existing pipeline call. Keep old mode byte-for-byte behavior when disabled except for explicit summary fields indicating tracking is disabled.

- [ ] **Step 5: Log robot entities and diagnostics**

Extend `RerunLogger` to log/clear:

```text
world/robot/current_points
world/robot/box
world/robot/center
world/robot/trajectory
world/robot/compensated_500ms
```

Log finite diagnostics only. Clear measurement-dependent entities on COASTING/LOST so Rerun does not carry stale robot points forward.

- [ ] **Step 6: Run tests and commit**

Run Viewer tests, tracking tests, full 58+ suite, and both `py_compile` environments. Commit:

```powershell
git add work/mid360_rerun_viewer.py work/test_mid360_rerun_viewer.py work/README_RERUN_zh.md
git -c user.name=Codex -c user.email=codex@localhost commit -m "feat: visualize tracked Mid-360 robot in Rerun"
```

### Task 5: Offline static-sequence evaluation and RRD artifacts

**Files:**
- Create: `work/mid360_robot_tracking_eval.py`
- Create: `work/test_mid360_robot_tracking_eval.py`
- Create locally ignored: `outputs/pointcloud/mid360_robot_tracking_before_100frames.rrd`
- Create locally ignored: `outputs/pointcloud/mid360_robot_tracking_after_100frames.rrd`
- Create: `outputs/pointcloud/mid360_robot_tracking_static_metrics.json`

**Interfaces:**
- Consumes: two existing 100-frame NPZ archives, motion confirmation JSON, background, transform, and Viewer RRD mode.
- Produces: reproducible JSON comparison and two verified RRDs.

- [ ] **Step 1: Write evaluator RED tests**

Test JSON-safe aggregation, exact before/after seed selection, no pickle loading, expected frame count checks, threshold reporting without hiding failure, and deterministic output ordering using synthetic saved sequences.

- [ ] **Step 2: Implement evaluator**

Expose a CLI that runs both sequences through the pure tracking pipeline and writes one JSON containing configuration, source relative paths, per-sequence metrics, acceptance booleans, and an overall static acceptance result. It must not launch Viewer or access ROS.

- [ ] **Step 3: Run the two real sequences**

Run the evaluator, then invoke existing Viewer RRD mode twice with explicit before/after seeds and `--max-frames 100`. Save console summaries separately in the metrics JSON or manifest.

- [ ] **Step 4: Verify acceptance and visual artifacts**

Require at least 90% tracking coverage, no jump beyond the configured gate, after-sequence centimetre-scale planar span, and measurable before-sequence improvement versus the recorded 0.255 m raw span. Run `rerun.exe rrd verify` on both RRDs and open the RRD visually without altering live devices.

- [ ] **Step 5: Commit evaluator and small metrics**

RRDs remain ignored; commit code/tests/JSON:

```powershell
git add work/mid360_robot_tracking_eval.py work/test_mid360_robot_tracking_eval.py outputs/pointcloud/mid360_robot_tracking_static_metrics.json
git -c user.name=Codex -c user.email=codex@localhost commit -m "test: validate Mid-360 tracking on static recordings"
```

### Task 6: Documentation, live read-only smoke, and physical movement gate

**Files:**
- Modify: `README.md`
- Modify: `PROJECT_STATUS.md`
- Modify: `outputs/todolist.md`
- Modify: `task_plan.md`
- Modify: `findings.md`
- Modify: `progress.md`

**Interfaces:**
- Consumes: all static evidence and current ROS read-only endpoint.
- Produces: operator handoff, bounded live evidence, and an explicit gate before movement capture.

- [ ] **Step 1: Run bounded live tracking smoke**

Use native or RRD mode with a positive frame cap. Verify approximately 10 Hz, loopback-only listener, source cleanup, state diagnostics, and no ROS publish/service/control action.

- [ ] **Step 2: Update user-facing documentation**

Document tracking state codes, CLI seed/threshold options, layer colors, translation-only limitation, how to disable tracking, static metrics, and how to reproduce both RRDs.

- [ ] **Step 3: Run full completion verification**

Run all tests, both interpreter compiles, both RRD verifications, Git diff checks, secret/path scans, and verify ignored large files are not staged.

- [ ] **Step 4: Commit the static milestone**

Commit:

```powershell
git add README.md PROJECT_STATUS.md outputs/todolist.md task_plan.md findings.md progress.md
git -c user.name=Codex -c user.email=codex@localhost commit -m "docs: record Mid-360 static tracking milestone"
```

- [ ] **Step 5: Stop at the physical movement gate**

Only after static acceptance passes, tell the user exactly when to begin a low-speed continuous movement. Do not start the capture until the user confirms the robot is ready and the training area is clear. The later moving-sequence capture will extend this same plan with recorded evidence rather than weakening the gate.
