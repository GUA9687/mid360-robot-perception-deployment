# Mid-360 Fixed Lidar Site Map Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Project the validated mount-v2 fixed background into a deterministic, height-classified `training_map` site layer and show it with explicit radar and robot labels in the LAN dashboard.

**Architecture:** A pure builder converts stable background voxel centers through ground and map transforms, filters height, quantizes 10 cm cells, merges by highest class, and hashes source bytes/parameters into a version. Monitoring engines cache the result; `/api/site-map` serves it separately while WebSocket snapshots carry only `site_map_version`. Canvas loads by version, draws static cells before live layers, and adds radar/robot markers without changing the tracking contract.

**Tech Stack:** Python 3.13.5, NumPy 2.5.2, FastAPI 0.141.1, Shapely 2.1.2, native Canvas 2D, unittest, existing mount-v2 NPZ/JSON artifacts.

## Global Constraints

- Follow RED → GREEN → REFACTOR for all Python behavior.
- Use only the fixed mount-v2 background; do not learn or mutate background online.
- Keep cells with `0.15 ≤ ground Z < 2.20 m`; classify LOW `<0.50`, MEDIUM `<1.20`, HIGH `<2.20`.
- Quantize at exactly 0.10 m; if classes collide in one XY cell, retain the highest class.
- Site-map ordering and version must be deterministic.
- Serve cells through `GET /api/site-map`; do not repeat cells in 10 Hz WebSocket snapshots.
- Radar position comes from map-transform translation, never a JavaScript literal.
- “机器人” is fixed UI text beside the robot marker and as the right-panel title; do not add tracking `display_name`.
- Default viewport remains based on fence, radar, and robot; distant static cells do not expand it.
- Do not modify fence geometry, alarm thresholds, notification scope, authentication, or robot-control routes.
- Current dashboard live service may remain running until merge; restart it from main only after final validation.

---

### Task 1: Deterministic Height-Classified Site-Map Builder

**Files:**
- Create: `work/mid360_static_site_map.py`
- Create: `work/test_mid360_static_site_map.py`

**Interfaces:**
- Consumes: background model, ground transform, map rotation/translation, source artifact bytes, and `StaticSiteMapConfig`.
- Produces: `StaticSiteMapConfig`, `classify_and_quantize(points_ground, rotation, translation, config)`, `build_static_site_map(...)`, and `build_static_site_map_from_paths(...)`.

- [ ] **Step 1: Write failing classification, collision, radar, and version tests**

```python
def test_height_filters_and_classes_use_exact_boundaries(self):
    points = np.array([
        [0, 0, 0.149], [0, 0, 0.15], [1, 0, 0.50],
        [2, 0, 1.20], [3, 0, 2.199], [4, 0, 2.20],
    ])
    cells = classify_and_quantize(points, np.eye(2), np.zeros(2), config)
    self.assertEqual([cell["class"] for cell in cells], ["LOW", "MEDIUM", "HIGH", "HIGH"])

def test_same_xy_cell_retains_highest_structure_class(self):
    points = np.array([[0.01, 0.01, 0.2], [0.04, 0.03, 1.5]])
    self.assertEqual(classify_and_quantize(points, np.eye(2), np.zeros(2), config), [{"xy":[0.05,0.05],"class":"HIGH"}])

def test_radar_position_equals_map_translation_and_version_changes_with_source_bytes(self):
    first = build_static_site_map(... source_bytes=[b"a", b"b"])
    second = build_static_site_map(... source_bytes=[b"a", b"c"])
    self.assertEqual(first["sensor"]["training_xy"], [1.5, -1.0])
    self.assertNotEqual(first["version"], second["version"])
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_static_site_map -v`

- [ ] **Step 3: Implement builder and path loader**

Validate transforms, thresholds, resolution, finite points, and non-empty result. Quantize via floor indices and return cell centers `(index + 0.5) * resolution`. Class priority is `LOW=0`, `MEDIUM=1`, `HIGH=2`; sort by integer X then Y. Version is SHA-256 over all source byte digests plus canonical config JSON. The path loader uses existing background/ground loaders and `background_centers_world`.

- [ ] **Step 4: Run focused/full tests and build the real map once**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_static_site_map -v`

Run a bounded CLI/probe to print real class counts, bounds, version, and radar coordinates; require non-empty LOW/MEDIUM/HIGH classes.

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -q`

- [ ] **Step 5: Commit Task 1**

```powershell
git add work/mid360_static_site_map.py work/test_mid360_static_site_map.py
git commit -m "feat: build fixed lidar site map"
```

### Task 2: Cache Site Map in Demo/Live Engines and Serve `/api/site-map`

**Files:**
- Modify: `work/mid360_monitoring_engine.py`
- Modify: `work/test_mid360_monitoring_engine.py`
- Modify: `work/mid360_web_api.py`
- Modify: `work/test_mid360_web_api.py`

**Interfaces:**
- Consumes: site map builder and existing engine paths/transforms.
- Produces: `engine.site_map`, `engine.site_map_version`, snapshot `site_map_version`, tracking schema unchanged, and `GET /api/site-map`.

- [ ] **Step 1: Write failing demo/live/API contract tests**

```python
def test_demo_and_live_publish_version_without_repeating_cells(self):
    for engine in (demo, live):
        snapshot = engine.step_or_process(...)
        self.assertEqual(snapshot["site_map_version"], engine.site_map["version"])
        self.assertNotIn("site_map", snapshot)
        self.assertNotIn("display_name", snapshot["tracking"])

def test_site_map_api_returns_cached_map(self):
    response = TestClient(create_app(engine, web_dir)).get("/api/site-map")
    self.assertEqual(response.status_code, 200)
    self.assertEqual(response.json()["schema"], "mid360-static-site-map-v1")
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_monitoring_engine work.test_mid360_web_api -v`

- [ ] **Step 3: Implement engine cache and API route**

Demo builds a deterministic synthetic LOW/MEDIUM/HIGH map with a radar sensor. Live `from_paths` builds from real artifacts once before starting external sources. `create_app` serves a deep copy of `engine.site_map` or 503 when unavailable. Every snapshot includes only `site_map_version`.

- [ ] **Step 4: Run focused/full tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_monitoring_engine work.test_mid360_web_api -v`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -q`

- [ ] **Step 5: Commit Task 2**

```powershell
git add work/mid360_monitoring_engine.py work/test_mid360_monitoring_engine.py work/mid360_web_api.py work/test_mid360_web_api.py
git commit -m "feat: serve cached lidar site map"
```

### Task 3: Draw Static Scene, Radar Position, and Robot UI Labels

**Files:**
- Modify: `work/web/index.html`
- Modify: `work/web/styles.css`
- Modify: `work/web/app.js`
- Modify: `work/test_mid360_web_assets.py`

**Interfaces:**
- Consumes: `/api/site-map`, snapshot `site_map_version`, and existing live layers.
- Produces: static height-class cells, radar marker/readout, “机器人” marker label and panel title, version-aware reload, and no tracking contract changes.

- [ ] **Step 1: Write failing served-page/UI-scope tests**

```python
def test_page_has_robot_title_and_radar_readout_without_display_name_contract(self):
    parser = parse_served_page()
    self.assertIn("机器人", parser.headings)
    self.assertIn("radarX", parser.ids)
    self.assertIn("radarY", parser.ids)
    state = engine.store.latest()
    self.assertNotIn("display_name", state["tracking"])

def test_site_map_is_separate_from_websocket_payload(self):
    state = client.get("/api/state").json()
    site_map = client.get("/api/site-map").json()
    self.assertNotIn("cells", state)
    self.assertGreater(len(site_map["cells"]), 0)
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_web_assets -v`

- [ ] **Step 3: Implement site-map fetch/cache and Canvas layers**

Keep `state.siteMap` and fetch once on first page load or version change. Draw 10 cm square cells by class before live points. Add legend entries for static scene, radar, and robot. Draw radar as a cyan diamond plus two rings and text “雷达”; show radar X/Y in the side panel. Change heading “实时读数” to “机器人” and draw the fixed text “机器人” beside the current marker. Default bounds include raw fence, radar, and robot, but not all site cells.

- [ ] **Step 4: Run asset/API/full tests and JS syntax**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_web_assets work.test_mid360_web_api -v`

Run: `node --check work/web/app.js`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -q`

- [ ] **Step 5: Commit Task 3**

```powershell
git add work/web/index.html work/web/styles.css work/web/app.js work/test_mid360_web_assets.py
git commit -m "feat: render lidar site map and sensor markers"
```

### Task 4: Demo, Live, Browser, and Handoff Validation

**Files:**
- Create: `outputs/pointcloud/mount_v2_static_site_map_validation.json`
- Modify: `outputs/pointcloud/mount_v2_web_dashboard_validation.json`
- Modify: `PROJECT_STATUS.md`
- Modify: `task_plan.md`
- Modify: `findings.md`
- Modify: `progress.md`
- Modify: `work/README_RERUN_zh.md`

**Interfaces:**
- Consumes: committed builder/engine/API/assets, real mount-v2 artifacts, browser, and existing live server path.
- Produces: real map class/count/hash evidence, demo/live screenshots or visual evidence, radar/robot label checks, preserved fence/alarm behavior, final clean main, and restarted live service.

- [ ] **Step 1: Run offline gates and real site-map build**

Run all tests, Python compile, JavaScript syntax, JSON validation, builder determinism, and payload bounds. Write exact LOW/MEDIUM/HIGH counts, bounds, version, radar coordinates, input artifact hashes, and build time.

- [ ] **Step 2: Validate demo browser**

Start demo on a validation port. Require static scene cells visible beneath live demo layers, radar label/readout, robot label/title, once-only alarm notification, fence preview/save on a temporary config, and mobile layout.

- [ ] **Step 3: Validate live browser without robot motion**

Freshly verify robot stopped/safety clear and radar topic rate. Start live dashboard with real background, require `/api/site-map` real version/cells, ONLINE/FRESH/TRACKING, visible radar/robot markers, correct positions, no console errors, and unchanged production fence hash.

- [ ] **Step 4: Record evidence and verify the completed feature branch**

Update reports/docs, then run full tests, Python/JavaScript syntax, JSON/schema validation, route/alarm/secret scans, and Git diff checks on the completed feature branch.

- [ ] **Step 5: Commit Task 4**

```powershell
git add outputs/pointcloud/mount_v2_static_site_map_validation.json outputs/pointcloud/mount_v2_web_dashboard_validation.json PROJECT_STATUS.md task_plan.md findings.md progress.md work/README_RERUN_zh.md
git commit -m "docs: validate fixed lidar site map"
```

After Task 4 is committed and freshly verified, use the finishing-development workflow under the existing project convention: fast-forward to local main, rerun the full suite on main, clean the owned worktree/branch, and restart the main live service on `0.0.0.0:8766`.

## Final Self-Review Checklist

- Fixed map uses validated background only and never learns live objects.
- Height bounds/classes and 10 cm quantization match the spec exactly.
- Collision retains highest class and ordering/version are deterministic.
- Radar coordinates equal map-transform translation.
- Site cells are served once by API, not repeated in WebSocket frames.
- Demo/live site-map schemas match.
- Canvas default bounds ignore far site-map outliers.
- Radar and robot labels/readouts are visible.
- Tracking JSON contains no `display_name` addition.
- Fence editing, once-only alarm, LAN access, and no-control scope do not regress.
