# Mid-360 Motion Refresh and Enable Hold Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans. Steps use checkbox syntax.

**Goal:** Prevent velocity watchdog expiry during normal Go to and retain motor enable after successful arrival.

**Architecture:** Keep supervisor fail-closed rules unchanged. Increase online heartbeat/manual-velocity refresh margin, catch closed-pipe ValueError, and explicitly regress ARRIVED-without-disable behavior.

**Tech Stack:** Python, threading, existing JSONL bridge, ROS 2 remote adapter, unittest.

## Global Constraints

- Refresh period exactly0.10 s; velocity TTL is0.50 s; remote bridge process timeout and local telemetry timeout are5.0 s.
- No old velocity replay after reconnect and no automatic enable.
- ARRIVED holds enabled+zero; final handoff still manually stops/disables.
- Formal8766 remains unchanged until8876 motion acceptance passes.

### Task 1: RED Timing and Closed-Pipe Tests

- [x] Add tests in `work/test_mid360_robot_bridge.py` requiring default heartbeat0.10 s, at least3 heartbeat and3 velocity frames in0.36 s, and closed stdin ValueError to produce a reconnect without thread traceback.
- [x] Add/strengthen `work/test_mid360_robot_control.py` requiring ARRIVED emits zero stops, no disable, and retains enabled telemetry.
- [x] Run focused tests and confirm failures against0.25 s/current exception handling.

### Task 2: Minimal Production Fix

- [x] Change config default heartbeat to0.10 s and catch ValueError in heartbeat worker.
- [x] Set `valid_for_s=.50`; after formal WebSocket load exposed false0.75 s exits, set both remote process heartbeat timeout and local telemetry timeout to5.0 s while keeping reconnect safety gate and no-replay behavior unchanged.
- [x] Suppress success ACKs for heartbeat/manual velocity while preserving errors and low-rate command ACKs.
- [x] Make `can_goto` reflect chassis-enabled, VCU-safe and initialized readiness so the button and server gate agree.
- [x] Run focused tests and complete280-test suite.
- [x] Run final compileall/node/diff checks and commit remaining code/test changes.

### Task 3: Candidate Motion Acceptance

- [ ] Reconfirm robot disabled/zero, LiDAR TRACKING, strong identity, INSIDE/no alarm and formal8766 unchanged.
- [ ] Start8876 with branch code and existing robot-side bridge.
- [ ] Enable, command a safe target QR12 from current QR21, record supervisor generation, cmd/odom, Mid-360 trajectory, control states and errors.
- [ ] Require actual motion, no CHASSIS_DISABLED, no supervisor reconnect, and ARRIVED or bounded manual stop.
- [ ] If arrival occurs, require enabled+zero before final manual Stop; always finish disabled+zero.
- [ ] Save ignored evidence and run fresh full suite.

### Task 4: Main Deployment

- [ ] Fast-forward main without runtime geofence/audit/backups.
- [ ] Re-run merged verification, deploy formal8766, repeat one bounded Go to, and finish manual Stop/disabled/zero.
- [ ] Update docs, clean worktree/branch, preserve evidence.

## Self-Review

- [x] Normal completion and fault completion are distinct.
- [x] TTL, refresh, and heartbeat timeout values are exact.
- [x] No supervisor safety rule is weakened.
- [x] Real motion is required before success claim.
