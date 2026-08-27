# Mid-360 Project Handoff Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make `C:\CODE\mid360雷达` the verified canonical Mid-360 project root with persistent planning files and a clean Git baseline.

**Architecture:** Preserve the working `work/`, `outputs/`, and `docs/` layout while separating Git-tracked source/documentation from ignored runtime and large experimental artifacts. Copy instead of move, rebuild the Python venv at the new absolute path, rewrite active path metadata, then verify before switching the live viewer.

**Tech Stack:** PowerShell, Git, Python 3.13, unittest, Rerun 0.36.3, JSON/NPZ/RRD artifacts.

## Global Constraints

- Canonical root is exactly `C:\CODE\mid360雷达`.
- The old Codex workspace remains untouched as a rollback source.
- No robot control, ROS publishing, service calls, driver changes, or radar configuration changes are authorized.
- Only the exact project processes whose command lines reference the old root may be stopped.
- The new Rerun listener must bind exactly `127.0.0.1`.
- `.venv-rerun`, EXE, NPZ, RRD, generated PNG, caches, and secrets must not enter Git.

---

### Task 1: Capture migration evidence and stop old-root processes

**Files:**
- Create: `docs/history/pre-migration-file-manifest.json`
- Modify: `progress.md`

**Interfaces:**
- Consumes: old project root and current Windows process table.
- Produces: immutable source file inventory and a process-clean migration boundary.

- [ ] Record relative path, byte size, and SHA-256 for source, documents, JSON, requirements, Rerun EXE, and key NPZ/RRD artifacts.
- [ ] Identify only processes whose executable or command line contains the exact old root.
- [ ] Stop those exact owned processes and verify port 9876 and old-root commands are gone.
- [ ] Append evidence to `progress.md`.

### Task 2: Copy project and rebuild runtime

**Files:**
- Create: `work/`, `outputs/`, `docs/history/`
- Create: `work/.venv-rerun/`
- Modify: `progress.md`

**Interfaces:**
- Consumes: Task 1 manifest and `work/rerun_requirements.txt`.
- Produces: a complete new-root working tree and newly created Python runtime.

- [ ] Copy `work/` while excluding `.venv-rerun` and `__pycache__`; copy `outputs/` and old design documents.
- [ ] Save old root planning files under `docs/history/pre-migration-*.md` before merging their content into active files.
- [ ] Create the venv with `python -m venv work/.venv-rerun` and install `-r work/rerun_requirements.txt`.
- [ ] Verify the project Rerun EXE version, byte size, and SHA-256 against the source manifest.
- [ ] Compare source and destination key artifact hashes.

### Task 3: Rewrite paths and create operator documentation

**Files:**
- Create: `README.md`
- Create: `PROJECT_STATUS.md`
- Create: `.gitignore`
- Modify: active Markdown/JSON/NPZ metadata containing the old project root
- Modify: `task_plan.md`, `findings.md`, `progress.md`

**Interfaces:**
- Consumes: copied files and old-root scan results.
- Produces: commands executable from the canonical root with no active old-root dependency.

- [ ] Replace the exact old root in active text metadata with repo-relative paths or `C:\CODE\mid360雷达` where an absolute operator path is necessary.
- [ ] Inspect NPZ `metadata_json` fields and rewrite only string metadata that contains the exact old root while preserving arrays, dtypes, and frame offsets.
- [ ] Document setup, native/web/RRD commands, project structure, completed milestones, current next step, known limits, privacy setting, and data boundary.
- [ ] Configure `.gitignore` for venv, caches, EXE, NPZ, RRD, generated PNG, logs, and local secrets while allowing small manifests and documentation.
- [ ] Run an old-root residual scan across active tracked text and artifact metadata.

### Task 4: Verify the canonical root

**Files:**
- Modify: `progress.md`
- Modify: `PROJECT_STATUS.md`

**Interfaces:**
- Consumes: new-root code, environment, data, and tools.
- Produces: fresh test and live-read evidence.

- [ ] Run `python -m unittest discover -s work -p "test_*.py" -v` and require all tests to pass.
- [ ] Run the Rerun venv pipeline/viewer suites and require all tests to pass.
- [ ] Run `py_compile` for `work/mid360_rerun_pipeline.py` and `work/mid360_rerun_viewer.py` in both interpreters.
- [ ] Run `work/tools/rerun-0.36.3/rerun.exe rrd verify outputs/pointcloud/mid360_rerun_robot_moved_100frames.rrd` and require success.
- [ ] Run a finite new-root live native session, verify approximately 10 Hz, exactly loopback port 9876 while active, clean shutdown, and no old-root process or listener afterward.

### Task 5: Establish Git baseline and switch live runtime

**Files:**
- Create: `.git/`
- Modify: `task_plan.md`, `progress.md`, `PROJECT_STATUS.md`

**Interfaces:**
- Consumes: all Task 4 verification evidence.
- Produces: audited Git baseline and final new-root live Viewer.

- [ ] Initialize Git with branch `main`.
- [ ] Inspect `git status --short`, ignored files, staged maximum size, and scan staged text for passwords/tokens/private keys and the old root.
- [ ] Stage only intended source, tests, docs, requirements, small JSON manifests, and planning files.
- [ ] Create commit `chore: establish canonical Mid-360 project baseline` using existing Git identity.
- [ ] Start continuous native Rerun from the new root and verify its executable, command line, title, responding state, and `127.0.0.1:9876` listener.
- [ ] Mark migration phases complete and set the single next task to persistent robot clustering plus 500 ms motion compensation.
