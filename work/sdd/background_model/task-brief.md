# Task brief: Mid-360 multi-frame empty-scene capture and voxel background

## Context

The user approved the existing point-cloud playground plan and asked to start building empty-scene data. A verified single-frame baseline already exists at `outputs/pointcloud/mid360_empty_scene.npz`. The next step is a local Windows-side, read-only TCPROS capture of a multi-frame empty scene and a deterministic voxel occupancy background model. The workspace is projectless and is not a Git repository; do not initialize Git and do not commit.

## Binding constraints

- Do not connect to or control the robot.
- Do not publish ROS messages or call ROS services.
- Do not modify the Livox runtime on `192.168.61.20` or anything below `/opt`.
- Live integration may only request the existing ROS 1 TCPROS topic `/livox/lidar` and read messages.
- Use only Python standard library plus NumPy already installed.
- Preserve the seven structured fields `x,y,z,intensity,tag,line,timestamp` in raw sequence data.
- Use `apply_patch` for all file edits.
- Follow strict TDD: add each behavior test, run it and observe the expected failure, then add the minimum implementation and rerun.

## Existing reusable code

- `work/ros1_topic_probe.py`: TCPROS negotiation, exact reads, header building, `decode_pointcloud_points`, metadata parsing, single-frame NPZ.
- `work/test_ros1_pointcloud_decode.py`: synthetic payload and NPZ round-trip examples.
- `work/mid360_matplotlib_viewer.py`: offline structured-array viewer.

## Required files

- Create `work/mid360_background.py`.
- Create `work/ros1_background_capture.py`.
- Create `work/test_mid360_background.py`.
- Create `work/test_ros1_background_capture.py` only if needed to keep sequence serialization behavior separate and testable.
- Write the implementation report to `work/sdd/background_model/task-report.md`.

## Required pure interfaces

### `build_voxel_background(frames, voxel_size=0.05, min_presence_ratio=0.7, min_range=0.05)`

- `frames` is an iterable of NumPy structured arrays containing at least `x,y,z`.
- Reject non-positive `voxel_size`, ratios outside `(0,1]`, and an empty frame iterable with `ValueError`.
- Remove non-finite XYZ and points whose Euclidean range is less than `min_range`.
- Quantize with `floor(xyz / voxel_size)` to signed integer voxel keys.
- A voxel contributes at most once per frame, even when multiple points in that frame fall in the same voxel.
- Keep voxels whose frame-presence count is at least `ceil(frame_count * min_presence_ratio)`.
- Return a dictionary containing at least:
  - `voxel_keys`: sorted `int32` array shaped `(N,3)`, lexicographic by x,y,z;
  - `presence_counts`: `int32` array aligned with `voxel_keys`;
  - `frame_count`: integer;
  - `threshold_count`: integer;
  - `voxel_size`: float;
  - `min_presence_ratio`: float;
  - `min_range`: float.

### `save_background_npz(path, model)` and `load_background_npz(path)`

- Round-trip all arrays and scalar metadata without pickle.
- Loaded model must reproduce exact voxel keys/counts and numeric settings.

### Raw sequence packing

Provide pure helpers that pack a list of same-dtype structured point arrays into:

- one concatenated `points` array;
- `frame_offsets` shaped `(frame_count + 1,)`, starting at 0 and ending at total point count;
- JSON-safe per-capture metadata.

Save/load the sequence NPZ without pickle and reconstruct each frame exactly.

## Required tests, written and observed failing first

1. Two persistent voxels appearing across three frames survive a `2/3` threshold while a transient voxel is excluded.
2. Multiple points in one frame in the same voxel count once, not multiple times.
3. NaN/Inf and near-zero range points are excluded.
4. Invalid settings and empty input raise `ValueError`.
5. Background NPZ round-trip preserves keys, counts and settings exactly.
6. Raw multi-frame sequence NPZ round-trip preserves frame boundaries, dtype, all seven fields and timestamp values.

Every test must name the concrete break it catches and exercise real pure functions rather than mocks.

## Live capture CLI

`work/ros1_background_capture.py` must accept:

```text
NODE_URI TOPIC SAMPLE_COUNT RAW_SEQUENCE_NPZ BACKGROUND_NPZ
```

Behavior:

- Use existing TCPROS read-only negotiation helpers from `ros1_topic_probe.py`.
- Read exactly `SAMPLE_COUNT` point-cloud messages.
- Decode and retain every frame.
- Save raw sequence NPZ, then build/save a background model using defaults `voxel_size=0.05`, `min_presence_ratio=0.7`, `min_range=0.05`.
- Print JSON summary with capture rate, frame count, total/raw valid points, unique kept voxels, threshold count and both output paths.
- Always close the socket in a `finally` block.
- No ROS registration, publication, service calls or remote filesystem writes.

## Verification

- Run the new targeted tests and show the expected red failures before implementation.
- Run all existing `work/test_*.py` tests after implementation.
- Do not run the live 30-second capture; the controller will do that after review.

## Report contract

The report must contain:

- Status: `DONE`, `DONE_WITH_CONCERNS`, `NEEDS_CONTEXT`, or `BLOCKED`.
- Files created/modified.
- Exact RED commands and why each failed.
- Exact GREEN/full-suite commands and counts.
- A short self-review, including memory usage concerns for 300 frames.
- No secrets or credentials.
