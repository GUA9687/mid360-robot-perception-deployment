# Mid-360 Point Cloud Playground Implementation Plan

> For agentic workers: REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** Build a learning-oriented ROS 1 point-cloud playground for live and recorded Livox Mid-360 PointCloud2 data.

**Architecture:** Keep the existing /opt Livox runtime unchanged. Develop under /home/comstar/lidar_playground, subscribe to /livox/lidar, convert messages to NumPy, and expose snapshot, statistics, filtering, ground-removal and clustering commands. Use RViz for live layers and optional offline Python visualization.

**Tech Stack:** Ubuntu ARM64, ROS Noetic, Python 3, rospy, NumPy, pytest, RViz, optional Open3D, optional PCL.

## Global Constraints

- Do not modify /opt/livox-dev-runtime.
- Do not publish robot velocity, navigation, estop or safety messages.
- Run development files as comstar, not root.
- Preserve x, y, z, intensity, tag, line and timestamp fields when saving NPZ.
- Treat Open3D as optional until ARM64 availability is checked.
- Each completed task must update outputs/todolist.md.

---

## File Structure

Create on the Ubuntu development host:

~~~
/home/comstar/lidar_playground/
├── pyproject.toml
├── README_zh.md
├── config/playground.yaml
├── src/mid360_playground/__init__.py
├── src/mid360_playground/pointcloud_io.py
├── src/mid360_playground/stats.py
├── src/mid360_playground/filters.py
├── src/mid360_playground/ground.py
├── src/mid360_playground/clustering.py
├── src/mid360_playground/background.py
├── src/mid360_playground/live_node.py
├── src/mid360_playground/cli.py
├── tests/test_pointcloud_io.py
├── tests/test_stats.py
├── tests/test_filters.py
├── tests/test_ground.py
├── tests/test_clustering.py
├── tests/test_background.py
├── recordings/
├── snapshots/
└── outputs/
~~~

## Task 1: Establish Development Access and Capability Baseline

**Files:**

- Update: outputs/todolist.md

**Interfaces:**

- Consumes: existing SSH service and ROS 1 runtime.
- Produces: confirmed user, hostname, ROS environment and installed-tool inventory.

- [ ] Step 1: Verify the current ED25519 host fingerprint.

Run on Windows:

~~~
ssh-keyscan -t ed25519 192.168.61.20 2>$null | ssh-keygen -lf -
~~~

Expected fingerprint:

~~~
SHA256:UufJ6yWBrjMWcblc9bzGKWRCnVAWHRQYfR3CE1us6d4
~~~

- [ ] Step 2: Log in as comstar using local interactive credential entry.

Run:

~~~
ssh comstar@192.168.61.20
~~~

- [ ] Step 3: Verify identity.

Run:

~~~
hostname
id -un
uname -m
~~~

Expected:

~~~
cstipc
comstar
aarch64
~~~

- [ ] Step 4: Inspect tools without installing anything.

Run:

~~~
source /opt/ros/noetic/setup.bash
command -v rostopic
command -v rosbag
command -v rviz
python3 --version
python3 -c "import numpy; print(numpy.__version__)"
python3 -c "import open3d; print(open3d.__version__)"
rostopic type /livox/lidar
rostopic hz -w 20 /livox/lidar
~~~

The Open3D command may fail; record that result instead of installing immediately.

- [ ] Step 5: Mark A1–A6 only when their evidence is available.

## Task 2: Create the Project and PointCloud Decoder

**Files:**

- Create: /home/comstar/lidar_playground/pyproject.toml
- Create: /home/comstar/lidar_playground/src/mid360_playground/pointcloud_io.py
- Create: /home/comstar/lidar_playground/tests/test_pointcloud_io.py

**Interfaces:**

- Produces: pointcloud2_to_array(msg) returning a NumPy structured array.
- Produces: save_npz(path, points, metadata) and load_npz(path).

- [ ] Step 1: Write a failing synthetic-field test.

The test must assert exact field names, point count and timestamp preservation.

- [ ] Step 2: Run the test.

Run:

~~~
cd /home/comstar/lidar_playground
pytest -q tests/test_pointcloud_io.py
~~~

Expected: failure because pointcloud_io.py has no implementation.

- [ ] Step 3: Implement the minimal decoder.

Required structured dtype:

~~~
[("x","<f4"),("y","<f4"),("z","<f4"),("intensity","<f4"),
 ("tag","u1"),("line","u1"),("timestamp","<f8")]
~~~

- [ ] Step 4: Run the test and confirm it passes.
- [ ] Step 5: Check ownership and ensure every new file belongs to comstar.

## Task 3: Snapshot, Recording and Statistics

**Files:**

- Create: src/mid360_playground/stats.py
- Create: src/mid360_playground/cli.py
- Create: tests/test_stats.py
- Create: config/playground.yaml

**Interfaces:**

- Produces: summarize(points), returning a JSON-serializable dictionary.
- Produces CLI commands: snapshot and stats.

- [ ] Step 1: Write a failing statistics test using known synthetic points.
- [ ] Step 2: Implement min, max, mean, P50, P90 and P99 for XYZ distance and intensity.
- [ ] Step 3: Add NaN/Inf, tag, line and timestamp-span counts.
- [ ] Step 4: Run all tests.
- [ ] Step 5: Record a 10-second bag.

Run:

~~~
rosbag record -O recordings/mid360_first_10s.bag /livox/lidar /livox/imu
~~~

- [ ] Step 6: Validate the bag.

Run:

~~~
rosbag info recordings/mid360_first_10s.bag
~~~

- [ ] Step 7: Save a live snapshot and stats.json.

## Task 4: RViz and Offline Viewing

**Files:**

- Create: config/playground.rviz
- Modify: src/mid360_playground/cli.py
- Create: README_zh.md

**Interfaces:**

- Consumes: NPZ snapshots.
- Produces CLI command: view PATH --color MODE.

- [ ] Step 1: Open /livox/lidar in RViz with livox_frame.
- [ ] Step 2: Save the RViz configuration.
- [ ] Step 3: Implement offline XYZ display.
- [ ] Step 4: Add height, range, intensity and timestamp color modes.
- [ ] Step 5: Save screenshots for all four modes.
- [ ] Step 6: Document the coordinate axes in README_zh.md.

## Task 5: ROI and Voxel Filtering

**Files:**

- Create: src/mid360_playground/filters.py
- Create: tests/test_filters.py
- Modify: config/playground.yaml
- Modify: src/mid360_playground/cli.py

**Interfaces:**

- Produces: crop_roi(points, bounds).
- Produces: voxel_downsample(points, voxel_size).

- [ ] Step 1: Write failing ROI boundary tests.
- [ ] Step 2: Implement bounds exactly as documented.
- [ ] Step 3: Write a failing deterministic voxel test.
- [ ] Step 4: Implement voxel selection while preserving representative attributes.
- [ ] Step 5: Compare 0.01, 0.02 and 0.05 m voxels on the same snapshot.
- [ ] Step 6: Record point count and processing time.

## Task 6: Ground Removal and Clustering

**Files:**

- Create: src/mid360_playground/ground.py
- Create: src/mid360_playground/clustering.py
- Create: tests/test_ground.py
- Create: tests/test_clustering.py
- Modify: src/mid360_playground/cli.py

**Interfaces:**

- Produces: split_by_height(points, z_threshold).
- Produces: fit_ground_ransac(points, seed), returning a plane and inlier mask.
- Produces: cluster_points(points, eps, min_points), returning labels.
- Produces: cluster_boxes(points, labels), returning JSON records.

- [ ] Step 1: Implement and visualize simple Z-threshold splitting.
- [ ] Step 2: Write a synthetic tilted-plane RANSAC test.
- [ ] Step 3: Implement seeded NumPy RANSAC.
- [ ] Step 4: Write a two-cluster synthetic test.
- [ ] Step 5: Implement DBSCAN using an available library; if unavailable, use the already installed PCL route rather than adding broad dependencies.
- [ ] Step 6: Save nonground.npz and clusters.json.
- [ ] Step 7: Display clusters with different colors and boxes.

## Task 7: Static Background and Time Windows

**Files:**

- Create: src/mid360_playground/background.py
- Create: tests/test_background.py
- Modify: src/mid360_playground/live_node.py
- Modify: config/playground.yaml

**Interfaces:**

- Produces: build_background(frames, voxel_size, min_observation_ratio).
- Produces: extract_foreground(points, background, distance_threshold).
- Produces: PointWindow.add(points, stamp) and PointWindow.snapshot(duration).

- [ ] Step 1: Record an empty-scene bag.
- [ ] Step 2: Write a synthetic background/foreground test.
- [ ] Step 3: Build and save the background model.
- [ ] Step 4: Extract and visualize foreground points.
- [ ] Step 5: Write time-window retention tests.
- [ ] Step 6: Compare 100, 200, 300 and 500 ms windows.
- [ ] Step 7: Color points by age and record motion-smear observations.

## Task 8: Learning Handoff

**Files:**

- Modify: README_zh.md
- Modify: outputs/todolist.md
- Create: outputs/learning_report.md

- [ ] Step 1: Run the complete test suite.

Run:

~~~
cd /home/comstar/lidar_playground
pytest -q
~~~

- [ ] Step 2: Replay the recorded bag and reproduce ROI, nonground and clusters outputs.
- [ ] Step 3: Check every completed Todo item against actual evidence.
- [ ] Step 4: Write the main observations and unresolved questions.
- [ ] Step 5: Decide whether the next project is robot-candidate detection or more point-cloud experiments.
