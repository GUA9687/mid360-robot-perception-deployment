# Public Deployment Point-Cloud Preflight Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add one stranger-facing command that discovers a ROS1 Mid-360 publisher, verifies 30 PointCloud2 frames, and creates a reusable site config, snapshot, and report.

**Architecture:** Refactor the existing read-only TCPROS probe into a callable function without changing its CLI, then add `mid360_deploy.py` as the user-facing orchestration layer. Keep ROS Master discovery, capture, report construction, and filesystem writes separately testable.

**Tech Stack:** Python 3, stdlib XML-RPC/socket/argparse/json/pathlib, NumPy, unittest.

## Global Constraints

- Command: `python work/mid360_deploy.py preflight --site SITE --master-uri URI --publisher-node NODE --topic TOPIC`.
- Defaults: `--samples 30`, `--output-root outputs/sites`.
- Required fields: `x`, `y`, `z`; minimum observed receive rate: 8 Hz.
- Outputs: `site.json`, `preflight_snapshot.npz`, `preflight_report.json`.
- Preserve `ros1_topic_probe.py` positional CLI compatibility.
- No ROS Python package dependency and no device writes.
- NPZ must load with `allow_pickle=False`.

---

### Task 1: Callable TCPROS probe

**Files:**
- Modify: `work/ros1_topic_probe.py`
- Modify: `work/test_ros1_pointcloud_decode.py`

**Interfaces:**
- Produces: `probe_pointcloud(node_uri, topic, sample_count, snapshot_path=None, *, server_proxy_factory=xmlrpc.client.ServerProxy, connect=socket.create_connection, clock=time.monotonic) -> dict`.

- [ ] Write failing tests proving the function reads all frames, records every point count, saves the first frame, and closes the socket on success/error.
- [ ] Run `python -m unittest work.test_ros1_pointcloud_decode -v` and require the new tests to fail because the function is absent.
- [ ] Extract the current `main()` data path into `probe_pointcloud`; keep `main()` as the positional adapter.
- [ ] Re-run the directed tests and `py_compile`.
- [ ] Commit: `refactor: expose callable ROS1 pointcloud probe`.

### Task 2: ROS Master discovery and preflight command

**Files:**
- Create: `work/mid360_deploy.py`
- Create: `work/test_mid360_deploy.py`

**Interfaces:**
- Produces: `discover_pointcloud_source(master_uri, publisher_node, topic, *, server_proxy_factory=xmlrpc.client.ServerProxy) -> dict`, `run_preflight(site, master_uri, publisher_node, topic, samples, output_root, *, discover=discover_pointcloud_source, probe=probe_pointcloud) -> dict`, `atomic_write_json(path, payload)`, `main(argv=None) -> int`.

- [ ] Write failing tests for successful discovery/output, stable schemas, site-name validation, wrong topic type, missing fields, empty points, rate below 8 Hz, and failure leaving no final JSON.
- [ ] Run `python -m unittest work.test_mid360_deploy -v`; require failures caused by the absent module.
- [ ] Implement the minimal argparse subcommand, master calls, validation, relative output paths, atomic JSON writes, clear PASS output and stable failure codes.
- [ ] Re-run directed tests plus `work.test_ros1_pointcloud_decode`.
- [ ] Commit: `feat: add public Mid-360 pointcloud preflight`.

### Task 3: Documentation and verification

**Files:**
- Modify: `README.md`
- Modify: `task_plan.md`
- Modify: `progress.md`

**Interfaces:**
- Documents the exact approved command and outputs; records verification evidence.

- [ ] Add the concise stranger-facing Step 1 command to README.
- [ ] Run `python work/mid360_deploy.py preflight --help` and the real preflight against the current PointCloud2 source.
- [ ] Load the generated NPZ with `allow_pickle=False` and parse both JSON files.
- [ ] Run the full unittest suite, `compileall`, JavaScript syntax check, and `git diff --check`.
- [ ] Commit: `docs: add pointcloud preflight deployment step`.
