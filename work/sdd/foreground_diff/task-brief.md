# Task brief: First Mid-360 voxel foreground difference

## Context

A verified robot-present snapshot exists at `outputs/pointcloud/mid360_robot_scene.npz`. The recommended development background is `outputs/pointcloud/mid360_empty_background_10cm_p50.npz` with 0.1 m voxels and 5,838 kept background voxels. Implement the first deterministic foreground extraction without assuming all foreground is the robot. This workspace is not a Git repository; do not initialize Git or commit.

## Binding constraints

- Local/offline work only. Do not connect to devices, publish ROS, call services, or control the robot.
- Do not modify the two input NPZ artifacts or Livox runtime.
- Preserve the complete structured point dtype and all seven Livox fields in foreground output.
- Use Python standard library plus NumPy only.
- Use `apply_patch` for edits.
- Strict TDD: write and run a failing behavior test before each production behavior.

## Existing interfaces

- `work/mid360_background.py`: `load_background_npz` and model structure.
- `work/ros1_background_capture.py`: raw sequence archive helpers.
- `work/ros1_topic_probe.py`: single snapshot NPZ shape (`points`, `metadata_json`).
- `work/mid360_matplotlib_viewer.py`: views structured point NPZ files.

## Required files

- Create `work/mid360_foreground.py`.
- Create `work/test_mid360_foreground.py`.
- Write the implementation report to `work/sdd/foreground_diff/task-report.md`.
- Do not modify planning/todo or output artifacts; controller owns the live artifact run.

## Required pure interfaces

### `foreground_mask(points, background_model, margin_voxels=1, min_range=0.05)`

- Validate a structured input with `x,y,z` fields.
- Reject negative/non-integer `margin_voxels`, non-finite/negative `min_range`, invalid/non-finite/non-positive model voxel size, and malformed `(N,3)` integer voxel keys with `ValueError`.
- Non-finite or range `< min_range` points must return `False`; they are invalid, not foreground.
- Quantize valid points with `floor(xyz / voxel_size)`.
- With margin 0, a point is background only on exact voxel-key match.
- With margin 1, a point is background if any background key lies within Chebyshev distance 1 in voxel coordinates (27-cell cube). Generalize for larger integer margins without materializing a globally dilated background array.
- Return a Boolean mask aligned exactly with input points.

### `extract_foreground(points, background_model, margin_voxels=1, min_range=0.05)`

- Return `points[mask].copy()` so dtype, field order, tag/line/timestamp values remain exact.

### `summarize_foreground(points)`

- Return JSON-safe values with at least `point_count`, `center_median_xyz`, `min_xyz`, `max_xyz`, `extent_xyz`.
- For empty input, return point count 0 and `null` for vector values.
- Reject missing XYZ fields. Ignore non-finite XYZ if invoked independently.

### `save_foreground_npz(path, foreground_points, source_metadata, summary, background_path, margin_voxels)`

- Save `points` plus scalar `metadata_json`, no pickle/object arrays.
- Metadata must include source metadata, summary, background path and margin.

## Required tests — observe RED first

1. Exact background voxel is suppressed at margin 0 and a distant voxel is foreground.
2. Adjacent voxel is foreground at margin 0 but suppressed at margin 1; diagonal `(1,1,1)` is also suppressed, while `(2,0,0)` remains foreground.
3. Non-finite and near-zero points are invalid and never foreground.
4. Foreground extraction preserves exact structured dtype and all seven field values.
5. Summary uses median center and correct min/max/extent literals; empty input returns JSON-safe null vectors.
6. Invalid model/input/margin settings raise `ValueError`.
7. Saved NPZ loads with `allow_pickle=False` and retains exact points and metadata.

## CLI

Add a small CLI in the same module:

```text
CURRENT_NPZ BACKGROUND_NPZ OUTPUT_NPZ OUTPUT_JSON [MARGIN_VOXELS]
```

- Load current snapshot `points` and JSON metadata without pickle.
- Load background using `load_background_npz`.
- Default margin 1.
- Extract, summarize and save foreground NPZ.
- Write the same summary plus input/output paths, input point count, foreground ratio, voxel size and margin to UTF-8 JSON.
- Print the JSON summary.
- No plotting in this module.

## Verification

- Record targeted RED commands and expected reasons.
- Run targeted tests GREEN.
- Run full `python -m unittest discover -s work -p "test_*.py" -v`.
- Run `python -m py_compile work/mid360_foreground.py`.
- Do not execute the CLI on real files; controller does that after independent review.

## Report contract

- Status: DONE, DONE_WITH_CONCERNS, NEEDS_CONTEXT or BLOCKED.
- Files created/modified.
- Exact RED/GREEN/full-suite evidence.
- Self-review, especially performance of margin lookup for ~20k points and 5,838 background voxels.
- No credentials.
