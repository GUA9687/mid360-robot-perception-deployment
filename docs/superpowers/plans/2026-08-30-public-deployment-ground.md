# Public Deployment Ground Calibration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans and test-driven-development.

**Goal:** Add deterministic ground fitting and expose it through `mid360_deploy.py calibrate-ground --site`.

**Architecture:** A focused ground-calibration module owns plane selection, raw refinement, transform construction and preview. The deployment CLI owns site inputs, staging, reports and site indexing.

### Task 1: Ground calibration core

- Create `work/mid360_ground_calibration.py` and `work/test_mid360_ground_calibration.py`.
- RED synthetic tilted-floor, wall-outlier and invalid-input tests.
- GREEN deterministic RANSAC, covariance refinement, transform and metrics.
- Commit core module and tests.

### Task 2: Deployment command

- Modify `work/mid360_deploy.py` and `work/test_mid360_deploy.py`.
- RED site loading, three outputs, runtime-loader compatibility and failure no-overwrite tests.
- GREEN `calibrate-ground` staging, report, preview and site update.
- Commit command and tests.

### Task 3: Real-data and full verification

- Run the fitter against the existing mount-v2 empty sequence/background.
- Compare normal, height, residuals and transform with the accepted mount-v2 transform.
- Update README/task_plan/findings/progress.
- Run full unittest, compileall, JavaScript syntax and diff checks; commit Step 3.
