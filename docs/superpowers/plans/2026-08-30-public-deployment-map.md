# Public Deployment Training-Map Calibration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans and test-driven-development.

**Goal:** Implement interactive reference capture and deterministic 2D `mid360_ground → training_map` fitting.

### Task 1: Map calibration core

- Create `work/mid360_map_calibration.py` and tests.
- RED known-transform, noise, collinearity and error-gate tests.
- GREEN 2D Kabsch fit, transform application and report payload.
- Commit.

### Task 2: Persistent target extraction

- Add tests using structured frames, background and ground transform.
- RED stable target, empty foreground and competing-component tests.
- GREEN frame-presence voxel accumulation, XY connectivity and raw-point center refinement.
- Commit.

### Task 3: Deployment command and verification

- Extend `mid360_deploy.py` and tests with repeated `--reference ID X Y`.
- Implement prompt/capture/staging/output/site-index behavior.
- Validate core fit with existing mount-v2 references.
- Update project docs, run full verification and commit.
