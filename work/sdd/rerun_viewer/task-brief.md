# Task brief: Mid-360 live/offline Rerun viewer prototype

## Context

The user approved a Rerun-based Windows viewer. The project-local virtual environment is `work/.venv-rerun` with `rerun-sdk==0.36.3`, NumPy 2.5.2 and PyArrow 25. Existing live TCPROS decoding, ground transform, background, foreground and confirmed robot motion artifacts are already verified. This workspace is not Git; do not initialize Git or commit.

## Safety and scope

- Windows/local files only. Do not SSH, modify `.20`, publish ROS, call services, or control the robot.
- Live mode may only use ROS master `lookupNode`, `requestTopic`, and read `/livox/lidar` TCPROS messages.
- Use `apply_patch` for edits.
- Strict TDD for every pure behavior. External Rerun integration must have a bounded offline RRD smoke run; do not open the native/web viewer during implementation.
- Keep imports of `rerun` lazy so the existing system-Python `work/test_*.py` suite remains runnable without Rerun installed.

## Verified Rerun 0.36.3 APIs

- `rr.init(application_id, spawn=False)`
- `rr.spawn(port=9876, connect=True, memory_limit='75%', server_memory_limit='1GiB', executable_path=...)`
- `rr.serve_grpc(grpc_port=9876, server_memory_limit='512MiB', newest_first=True) -> URI`
- `rr.serve_web_viewer(web_port=9090, open_browser=True, connect_to=URI)`
- `rr.save(path)` must be called before logging.
- `rr.log(path, entity, static=False)`
- `rr.set_time('frame', sequence=i)`
- `rr.Points3D`, `rr.Boxes3D`, `rr.LineStrips3D`, `rr.Scalars`, `rr.TransformAxes3D`
- `rr.ViewCoordinates.RIGHT_HAND_Z_UP`
- `rr.Radius.ui_points(value)`

## Existing reusable modules/artifacts

- `work/ros1_topic_probe.py`: TCPROS helpers and `decode_pointcloud_points`.
- `work/ros1_background_capture.py`: `load_raw_sequence_npz`.
- `work/mid360_background.py`: `load_background_npz`.
- `work/mid360_foreground.py`: `foreground_mask`.
- Transform: `outputs/pointcloud/mid360_ground_frame_transform.json`.
- Background: `outputs/pointcloud/mid360_empty_background_10cm_p50.npz`.
- Offline sequence: `outputs/pointcloud/mid360_robot_moved_10s_frames.npz`.
- Confirmed motion: `outputs/pointcloud/mid360_robot_motion_confirmation_world.json`.

## Required files

- Create `work/mid360_rerun_pipeline.py`.
- Create `work/mid360_rerun_viewer.py`.
- Create `work/test_mid360_rerun_pipeline.py`.
- Create `work/test_mid360_rerun_viewer.py` if CLI/source iteration needs separate pure tests.
- Create `work/README_RERUN_zh.md` with concise native/web/offline commands.
- Write report to `work/sdd/rerun_viewer/task-report.md`.

## Pure pipeline contracts

### Ground transform

- `load_ground_transform(path)` loads the JSON, validates finite 3x3 R, finite 3-vector origin, `R @ R.T` within `1e-8`, determinant within `1e-8` of +1, and returns numeric arrays plus frame names.
- `transform_xyz(xyz, transform)` validates `(N,3)` finite numeric input and returns `(xyz-origin) @ R.T`.
- `transform_structured_points(points, transform, min_range=0.05)` returns a copy of only finite/range-valid rows, preserves the exact structured dtype and non-XYZ fields, and replaces XYZ with world coordinates.

### Sliding point window

- `SlidingPointWindow(window_seconds)` rejects non-positive/non-finite duration.
- `add(receive_time, xyz)` requires finite monotonic time and finite `(N,3)` XYZ, stores copies, evicts frames where `current_time - frame_time > window_seconds`, and returns the current concatenated cloud.
- At 10 Hz and 0.5 s it should retain approximately 5-6 frames according to exact timestamps, not a hard-coded frame count.
- Empty state returns shape `(0,3)` float array.

### Static/background and per-frame layers

- `background_centers_world(model, transform)` converts voxel centers `(key+0.5)*voxel_size` into world coordinates.
- `prepare_frame_layers(points, background_model, transform, dense_window, receive_time, margin_voxels=1)` returns raw world XYZ, dense world XYZ and foreground world XYZ. It must reuse `foreground_mask` in lidar coordinates before transformation.
- All arrays are finite `float32` or `float64`, meters, shape `(N,3)`.

### Offline source

- A pure iterator over a loaded raw-sequence archive yields `(frame_index, receive_time_seconds, structured_points, metadata)` with receive time derived from frame index/nominal 10 Hz if no trustworthy per-frame wall time exists.
- Preserve metadata and do not treat the per-point `timestamp` field as seconds; its units are not yet normalized.

## Rerun logging contract

Use a small class/function with lazy `rerun` import. It must log:

- `world` static `RIGHT_HAND_Z_UP` and `TransformAxes3D(1.0)`.
- `world/background`: gray, static, UI radius about 1.
- `world/lidar/raw_100ms`: white, updated every frame.
- `world/lidar/dense_500ms`: blue/semi-transparent, updated every `dense_every` frames (default 5), not every frame.
- `world/lidar/foreground`: red, updated every frame.
- If motion JSON is supplied: yellow line strip with before/after centers and two labeled 3D boxes using the recorded extents.
- Diagnostics as scalar entities: input points, raw points, dense points, foreground points, processing milliseconds.
- Time timeline `frame` using integer sequence.

## CLI contract

`work/mid360_rerun_viewer.py` supports:

- Common: `--transform`, `--background`, `--motion-json`, `--window-ms` default 500, `--dense-every` default 5, `--max-frames` default 0.
- Offline source: `--sequence PATH`.
- Live source when sequence omitted: `--master-uri` default `http://192.168.61.20:11311/`, `--publisher-node` default `/livox_lidar_publisher2`, `--topic` default `/livox/lidar`.
- Modes: `--mode rrd|native|web`.
- RRD: `--output-rrd PATH` required; call `rr.save` before any log.
- Native: call `rr.spawn` using the sibling `rerun.exe` next to `sys.executable` as `executable_path`.
- Web: `rr.serve_grpc(server_memory_limit='512MiB', newest_first=True)`, then `rr.serve_web_viewer(connect_to=uri, web_port=..., open_browser=not --no-open-browser)`. Keep the process alive while live/offline frames are being processed; support `--hold-seconds` after finite offline playback.
- `--max-frames 0` means all offline frames or unlimited live frames.
- Always close a created TCPROS socket in `finally`.
- Print a final JSON summary with source mode, visualization mode, processed frames, observed/nominal rate, raw/dense/foreground final counts, transform/background paths and RRD/web information.

## Tests — RED before implementation

1. Transform maps ground origin to `[0,0,0]`, lidar origin to `[0,0,height]`, and a ground plane point to z≈0.
2. Structured transform preserves all seven field names/values except transformed XYZ and removes invalid/near-zero rows.
3. Transform validation rejects malformed/non-orthogonal/reflected/non-finite matrices.
4. Sliding window exact boundary retention/eviction, copy semantics, invalid/non-monotonic inputs and empty shape.
5. Background voxel centers transform correctly.
6. Layer preparation returns correct raw/dense/foreground semantics on a tiny synthetic fixture.
7. Offline iterator preserves frames/metadata and uses nominal receive times without interpreting point timestamps.
8. CLI validation rejects conflicting/missing mode/source/output values without importing/spawning Rerun.

Every test names the production break it catches and uses real pure functions, not mocks, unless testing the external Rerun boundary.

## Verification

- Targeted RED evidence.
- Targeted GREEN.
- System-Python full suite `python -m unittest discover -s work -p "test_*.py" -v`.
- Venv suite `work/.venv-rerun/Scripts/python.exe -m unittest ...`.
- `py_compile` both new modules.
- Bounded offline smoke, no viewer: run 5 saved frames with `--mode rrd`, produce `outputs/pointcloud/mid360_rerun_smoke_5frames.rrd`, verify file exists and is non-empty. Do not open native/web viewer; controller owns visual verification.

## Report

- Status, files, exact RED/GREEN/full/smoke evidence, RRD byte size, self-review and open concerns.
- Include dependency/version evidence (`rerun-sdk 0.36.3`).
- No credentials.
