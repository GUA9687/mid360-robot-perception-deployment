# Public Deployment Empty-Scene Background Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans and test-driven-development.

**Goal:** Implement `capture-background --site` as a two-batch 300-frame capture that produces a replayable sequence, selected production background, and deterministic report.

**Architecture:** Expose the existing TCPROS background receiver as a callable batch function. The deployment command owns staging, two-batch merge, explicit 10 cm/50% model generation, validation and final file replacement.

**Tech Stack:** Python, NumPy, XML-RPC/TCPROS, unittest.

### Task 1: Callable batch capture

- Modify `work/ros1_background_capture.py` and `work/test_ros1_background_capture.py`.
- RED: test exact frame collection, receive-time metadata, rate metrics and socket cleanup.
- GREEN: add `capture_pointcloud_frames(node_uri, topic, sample_count, ...) -> dict`; keep positional CLI compatible.
- Verify directed tests and commit.

### Task 2: Deployment subcommand

- Modify `work/mid360_deploy.py` and `work/test_mid360_deploy.py`.
- RED: test site config loading, two 150-frame calls, 300-frame output, 10 cm/50% background, report hashes, timestamp rejection and no overwrite on failure.
- GREEN: add `capture-background`, staging and deterministic outputs.
- Verify directed tests and commit.

### Task 3: Documentation and regression

- Update README, task_plan, findings and progress.
- Rebuild the selected background from the existing 300-frame empty sequence and compare voxel keys/counts with the current baseline.
- Run full unittest, compileall, JavaScript syntax and diff checks.
- Commit the approved Step 2 documentation and evidence.
