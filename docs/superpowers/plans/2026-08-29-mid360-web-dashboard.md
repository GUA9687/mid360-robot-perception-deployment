# Mid-360 LAN Monitoring Dashboard Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Deliver a LAN-accessible FastAPI/Canvas dashboard that shows live or demo Mid-360 monitoring state, edits the virtual fence safely, and displays one in-page notification per alarm ID without exposing robot control routes.

**Architecture:** A thread-safe SnapshotStore separates point-cloud processing from HTTP. DemoMonitoringEngine and LiveMonitoringEngine publish the same bounded JSON snapshot contract. FastAPI serves same-origin API/WebSocket/static assets; Canvas renders the map and edits a draft fence, while the backend owns Shapely validation and atomic production-config replacement.

**Tech Stack:** Python 3.13.5, NumPy 2.5.2, FastAPI 0.141.1, Uvicorn 0.52.4, HTTPX 0.28.1, Stone Soup 1.9.1, Shapely 2.1.2, unittest, native HTML/CSS/JavaScript, Canvas 2D, WebSocket.

## Global Constraints

- Follow RED → GREEN → REFACTOR for every Python behavior change.
- Default bind is `0.0.0.0:8766`; no login, user, role, TLS, or arbitrary CORS in this development increment.
- Do not register any `/api/robot/*` route and do not send stop, goto, velocity, or other robot commands.
- The web MonitoringEngine must instantiate AlarmManager with a no-op sound callback.
- One browser notification card is shown once per non-empty alarm ID; there is no sound, acknowledge, mute, browser OS notification, email, webhook, or SMS.
- Point payloads are bounded to 2,000 scene points, 1,000 foreground points, and 500 trajectory positions.
- Fence preview never mutates the active config. Save revalidates, creates a backup, atomically replaces JSON, reloads successfully, and only then changes the engine config.
- Slow WebSocket clients receive only current snapshots; no unbounded per-client queues.
- Existing Rerun CLI behavior and the current 117-test baseline must not regress.
- Live field validation may move the robot only after demo/API/browser tests and a fresh robot/radar preflight pass.

---

### Task 1: Locked Web Dependencies, Snapshot Store, and Demo Engine

**Files:**
- Modify: `work/rerun_requirements.txt`
- Create: `work/mid360_monitoring_engine.py`
- Create: `work/test_mid360_monitoring_engine.py`

**Interfaces:**
- Consumes: `GeofenceMonitor`, `AlarmManager`, `SafetySnapshot`, and the production geofence JSON.
- Produces: `SnapshotStore.publish(snapshot)`, `SnapshotStore.latest()`, `SnapshotStore.wait_for_sequence(after, timeout)`, `bounded_xy(points, limit)`, and `DemoMonitoringEngine.start()/stop()`.

- [ ] **Step 1: Write failing snapshot and demo tests**

```python
def test_snapshot_store_returns_copy_and_waits_for_new_sequence(self):
    store = SnapshotStore()
    store.publish({"sequence": 1, "visual": {"points_xy": [[0, 0]]}})
    first = store.latest()
    first["visual"]["points_xy"][0][0] = 99
    self.assertEqual(store.latest()["visual"]["points_xy"], [[0, 0]])

def test_demo_snapshot_is_bounded_and_contains_no_control_contract(self):
    engine = DemoMonitoringEngine(config_path)
    snapshot = engine.step(0.0)
    self.assertLessEqual(len(snapshot["visual"]["points_xy"]), 2000)
    self.assertLessEqual(len(snapshot["visual"]["foreground_xy"]), 1000)
    self.assertNotIn("robot_command", snapshot)
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_monitoring_engine -v`

Expected: missing `mid360_monitoring_engine`.

- [ ] **Step 3: Lock dependencies and implement pure snapshot behavior**

Add exact pins `fastapi==0.141.1`, `uvicorn==0.52.4`, and `httpx==0.28.1`. SnapshotStore deep-copies at publish/read boundaries and uses a Condition for sequence waits. Demo engine produces a deterministic 20-second loop that traverses INSIDE, NEAR_BOUNDARY, OUTSIDE_PENDING, ALARM, and recovery using the real geofence/alarm classes and a no-op sound callback.

- [ ] **Step 4: Install and run focused/full tests**

Run: `work\.venv-rerun\Scripts\python.exe -m pip install -r work\rerun_requirements.txt`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_monitoring_engine -v`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -q`

- [ ] **Step 5: Commit Task 1**

```powershell
git add work/rerun_requirements.txt work/mid360_monitoring_engine.py work/test_mid360_monitoring_engine.py
git commit -m "feat: add dashboard snapshot engine"
```

### Task 2: FastAPI State, Static Assets, and Latest-Only WebSocket

**Files:**
- Create: `work/mid360_web_api.py`
- Create: `work/test_mid360_web_api.py`
- Create: `work/web/index.html`
- Create: `work/web/styles.css`
- Create: `work/web/app.js`

**Interfaces:**
- Consumes: a started engine with `store`, `start()`, `stop()`, and `events_path`.
- Produces: `create_app(engine, web_directory, config_manager=None) -> FastAPI`, `GET /api/health`, `GET /api/state`, `GET /api/events`, `WS /ws/monitor`, `/`, and `/static/*`.

- [ ] **Step 1: Write failing API and WebSocket tests**

```python
def test_api_serves_state_and_has_no_robot_routes(self):
    client = TestClient(create_app(fake_engine, web_dir))
    self.assertEqual(client.get("/api/state").json()["sequence"], 7)
    self.assertEqual(client.post("/api/robot/stop").status_code, 404)
    self.assertEqual(client.post("/api/robot/goto").status_code, 404)

def test_websocket_sends_current_then_newest_snapshot(self):
    with client.websocket_connect("/ws/monitor") as websocket:
        self.assertEqual(websocket.receive_json()["sequence"], 7)
        fake_engine.store.publish(snapshot(8))
        self.assertEqual(websocket.receive_json()["sequence"], 8)
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_web_api -v`

Expected: missing web API module.

- [ ] **Step 3: Implement same-origin API and WebSocket**

Use FastAPI lifespan to start/stop the engine. The WebSocket sends current state immediately, then uses `asyncio.to_thread(store.wait_for_sequence, sequence, 1.0)` and sends only the returned newest state. `GET /api/events?limit=N` reads the last 1–200 valid JSONL lines and reports log errors without crashing state endpoints.

- [ ] **Step 4: Run focused and full tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_web_api -v`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -q`

- [ ] **Step 5: Commit Task 2**

```powershell
git add work/mid360_web_api.py work/test_mid360_web_api.py work/web/index.html work/web/styles.css work/web/app.js
git commit -m "feat: serve dashboard state and websocket"
```

### Task 3: Fence Preview, Atomic Save, Backup, and Audit

**Files:**
- Create: `work/mid360_geofence_config_manager.py`
- Create: `work/test_mid360_geofence_config_manager.py`
- Modify: `work/mid360_web_api.py`
- Modify: `work/test_mid360_web_api.py`

**Interfaces:**
- Consumes: production config path, draft vertices, current trusted training XY, and source IP.
- Produces: `GeofenceConfigManager.preview(vertices, current_xy)`, `save(vertices, source_ip)`, `GET /api/geofence`, `POST /api/geofence/preview`, and `PUT /api/geofence`.

- [ ] **Step 1: Write failing preview/save/rollback tests**

```python
def test_preview_returns_effective_polygon_without_modifying_file(self):
    before = config_path.read_bytes()
    result = manager.preview(valid_vertices, current_xy=(-1.0, 0.0))
    self.assertIn("effective_polygon", result)
    self.assertEqual(config_path.read_bytes(), before)

def test_save_creates_backup_and_atomically_loads_new_version(self):
    result = manager.save(valid_vertices, source_ip="192.168.2.55")
    self.assertTrue(Path(result["backup_path"]).is_file())
    self.assertTrue(result["version"].startswith("mount-v2-web-"))

def test_reload_failure_preserves_original_file_and_active_config(self):
    manager = GeofenceConfigManager(config_path, loader=failing_second_load)
    with self.assertRaisesRegex(ValueError, "reload"):
        manager.save(valid_vertices, source_ip="127.0.0.1")
    self.assertEqual(config_path.read_bytes(), original)
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_geofence_config_manager -v`

- [ ] **Step 3: Implement manager and API routes**

Construct drafts with all non-polygon values copied from the active config. Save uses same-directory temporary bytes, flush + fsync, timestamped backup, `os.replace`, reload verification, and rollback on failure. Append a JSONL audit record containing timestamp, source IP, old/new versions, old/new polygon SHA-256, and outcome. On success call `engine.replace_geofence(config)`.

- [ ] **Step 4: Run manager/API/full tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_geofence_config_manager work.test_mid360_web_api -v`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -q`

- [ ] **Step 5: Commit Task 3**

```powershell
git add work/mid360_geofence_config_manager.py work/test_mid360_geofence_config_manager.py work/mid360_web_api.py work/test_mid360_web_api.py
git commit -m "feat: edit and atomically save dashboard fences"
```

### Task 4: Canvas Dashboard and One Notification per Alarm ID

**Files:**
- Modify: `work/web/index.html`
- Modify: `work/web/styles.css`
- Modify: `work/web/app.js`
- Create: `work/test_mid360_web_assets.py`

**Interfaces:**
- Consumes: `/ws/monitor`, `/api/geofence`, preview/save endpoints, and events endpoint.
- Produces: responsive meter-scale Canvas map, status rail, draft fence editor, and one in-page notification card per alarm ID.

- [ ] **Step 1: Write failing served-page behavior tests**

```python
def test_served_page_loads_assets_and_exposes_required_regions(self):
    client = TestClient(create_app(fake_engine, web_dir))
    response = client.get("/")
    parser = RegionCollectingHtmlParser()
    parser.feed(response.text)
    self.assertEqual(response.status_code, 200)
    self.assertTrue({"mapCanvas", "statusRail", "fenceEditor", "alarmNotice"} <= parser.ids)
    self.assertEqual(client.get("/static/app.js").status_code, 200)
    self.assertEqual(client.get("/static/styles.css").status_code, 200)

def test_application_route_table_contains_no_robot_or_alarm_action_routes(self):
    paths = {route.path for route in create_app(fake_engine, web_dir).routes}
    self.assertFalse(any(path.startswith("/api/robot/") for path in paths))
    self.assertNotIn("/api/alarm/acknowledge", paths)
    self.assertNotIn("/api/alarm/mute", paths)
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_web_assets -v`

- [ ] **Step 3: Implement intentional responsive UI**

Use a dark industrial-control visual language, a large map canvas, compact right rail, Chinese labels, visible meter grid, equal X/Y scale, status colors from the spec, and mobile stacking below 900 px. `seenAlarmIds` records IDs already notified; a new ID adds one card and the active alarm banner remains red. There are no sound, ack, mute, OS notification, or robot-control functions.

Fence editing keeps draft vertices in browser memory. Pointer hit-testing drags vertices; clicking a segment inserts; Delete removes selected vertices only when at least three remain. Preview and save call the backend and render raw/effective draft polygons distinctly.

- [ ] **Step 4: Run asset/API/full tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_web_assets work.test_mid360_web_api -v`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -q`

- [ ] **Step 5: Commit Task 4**

```powershell
git add work/web/index.html work/web/styles.css work/web/app.js work/test_mid360_web_assets.py
git commit -m "feat: build LAN monitoring dashboard UI"
```

### Task 5: Live Monitoring Engine and Server CLI

**Files:**
- Modify: `work/mid360_monitoring_engine.py`
- Modify: `work/test_mid360_monitoring_engine.py`
- Create: `work/mid360_web_server.py`
- Create: `work/test_mid360_web_server.py`
- Modify: `work/README_RERUN_zh.md`

**Interfaces:**
- Consumes: live `/livox/lidar`, strict SSH prior, mount-v2 background/ground/map transforms, and geofence config.
- Produces: `LiveMonitoringEngine`, CLI `--demo|--live`, `--host`, `--port`, access URL listing, and Uvicorn lifecycle.

- [ ] **Step 1: Write failing live-factory and CLI tests**

```python
def test_cli_defaults_to_lan_and_requires_exactly_one_mode(self):
    args = parse_args(["--demo"])
    self.assertEqual((args.host, args.port), ("0.0.0.0", 8766))
    with self.assertRaises(SystemExit):
        parse_args([])
    with self.assertRaises(SystemExit):
        parse_args(["--demo", "--live"])

def test_live_engine_auto_seeds_from_first_fresh_prior(self):
    engine = LiveMonitoringEngine(dependencies=fakes)
    snapshot = engine.process_frame(frame, receive_time=10.0, prior=fresh_prior)
    self.assertEqual(snapshot["tracking"]["state"], "TRACKING")
```

- [ ] **Step 2: Verify RED**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_web_server -v`

- [ ] **Step 3: Implement live pipeline and CLI**

Live engine uses existing ROS iterator, grid provider, IdentityAwareRobotTracker, RobotPriorBuffer/SshRobotPriorSource, ground/map transforms, GeofenceMonitor, and AlarmManager(no-op sound). It auto-creates tracker from the first valid prior, publishes TRACK_UNCERTAIN before that, samples points deterministically, and closes source/prior threads on stop. CLI prints loopback and all non-loopback IPv4 URLs, then runs Uvicorn.

- [ ] **Step 4: Run live/CLI/full tests**

Run: `work\.venv-rerun\Scripts\python.exe -m unittest work.test_mid360_monitoring_engine work.test_mid360_web_server -v`

Run: `work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -q`

- [ ] **Step 5: Commit Task 5**

```powershell
git add work/mid360_monitoring_engine.py work/test_mid360_monitoring_engine.py work/mid360_web_server.py work/test_mid360_web_server.py work/README_RERUN_zh.md
git commit -m "feat: run dashboard demo and live engines"
```

### Task 6: Browser, LAN, Demo Alarm, and Live Field Validation

**Files:**
- Create: `outputs/pointcloud/mount_v2_web_dashboard_validation.json`
- Modify: `PROJECT_STATUS.md`
- Modify: `task_plan.md`
- Modify: `findings.md`
- Modify: `progress.md`

**Interfaces:**
- Consumes: completed demo/live server, browser, existing radar/robot preflight paths, and production geofence.
- Produces: browser screenshots, HTTP/WebSocket evidence, demo alarm evidence, live tracking evidence, LAN URL evidence, and final project handoff.

- [ ] **Step 1: Run final offline gates**

Run full tests, compile all new Python modules, validate HTML/JS/CSS UTF-8, check no `/api/robot/` route, and require clean staged dependency pins before starting any server.

- [ ] **Step 2: Start bounded demo server and inspect in Chrome/browser**

Start `--demo --host 0.0.0.0 --port 8766`, open the page, verify desktop layout and mobile-width layout, Canvas content, state changes, reconnect status, and exactly one notification card for each demo alarm ID.

- [ ] **Step 3: Exercise fence preview and save using a temporary config copy**

Drag a vertex, preview raw/effective polygons, save the copy, confirm backup/audit, reject a self-intersecting draft, and verify the production `work/config/mount_v2_geofence.json` hash is unchanged.

- [ ] **Step 4: Verify LAN binding and two-client consistency**

Request `/api/health` through `127.0.0.1` and at least one discovered non-loopback IPv4 address. Open two WebSocket clients and confirm the same sequence/state within one update interval.

- [ ] **Step 5: Perform live preflight and bounded live dashboard validation**

Verify robot host key, fresh `/location`, score ≥0.80, Task/Standby, zero velocity, clear safety inputs, radar publisher/type/rate, and no stale dashboard process. Start live dashboard; move only between validated QR points if motion is needed. Confirm continuous page updates and finish with the robot stopped and production fence loaded.

- [ ] **Step 6: Record evidence and final verification**

Write exact versions, URLs, HTTP/WebSocket results, notification count, fence preview/save/rollback results, live frame/state summary, final robot state, screenshot paths, and hashes. Run the full suite again from committed state.

- [ ] **Step 7: Commit Task 6**

```powershell
git add outputs/pointcloud/mount_v2_web_dashboard_validation.json PROJECT_STATUS.md task_plan.md findings.md progress.md
git commit -m "docs: validate LAN monitoring dashboard"
```

## Final Self-Review Checklist

- Demo and live modes publish the same schema.
- Browser point arrays and trajectories are bounded.
- Map Canvas preserves equal meter scale.
- Fence preview is side-effect free.
- Save is backed up, atomic, audited, and rollback-safe.
- One notification card appears per alarm ID; no sound/ack/mute/OS notification exists.
- No robot-control route or frontend control request exists.
- Server defaults to `0.0.0.0:8766` and prints usable addresses.
- Slow WebSocket clients cannot grow queues.
- Existing Rerun behavior and all Python tests pass.
