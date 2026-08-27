# Mid-360 Rerun viewer prototype report

## Status

Implemented the approved, Windows-local Mid-360 Rerun viewer prototype. The implementation does not connect to a device during this task, does not publish ROS, call ROS services, open a native viewer, or open a web viewer. The only integration run was the allowed bounded five-frame offline RRD write.

## Delivered files

- `work/mid360_rerun_pipeline.py` — validated ground transform, dtype-preserving point transform, time-based dense-window, static-background centers, foreground/raw/dense frame preparation, and nominal-time offline iteration.
- `work/mid360_rerun_viewer.py` — lazy Rerun boundary, RRD/native/web modes, read-only live TCPROS source, JSON summary, and socket finalization.
- `work/test_mid360_rerun_pipeline.py` — eight pure pipeline contracts.
- `work/test_mid360_rerun_viewer.py` — CLI validation and lazy-import contracts.
- `work/README_RERUN_zh.md` — concise Chinese offline/native/web/live invocation guidance.
- `outputs/pointcloud/mid360_rerun_smoke_5frames.rrd` — bounded offline smoke artifact.

## TDD evidence

The new test modules were written before either production module existed. Targeted RED command:

```powershell
python -m unittest work/test_mid360_rerun_pipeline.py work/test_mid360_rerun_viewer.py -v
```

It ran 11 tests and failed all 11 for the expected reason: `pipeline module is missing` or `viewer CLI module is missing`.

After the minimal implementation, the targeted GREEN command completed successfully:

```powershell
python -m unittest work/test_mid360_rerun_pipeline.py work/test_mid360_rerun_viewer.py -v
```

It ran 11 tests with `OK`. A final venv recheck of those same 11 tests also returned `OK` (0.242 s).

## Verification evidence

System-Python full suite:

```powershell
python -m unittest discover -s work -p "test_*.py" -v
```

Result: 45 tests passed (`OK`, 1.042 s).

Venv full-suite command was run as required:

```powershell
work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -v
```

Result: 37 tests passed; 8 existing `test_mid360_matplotlib_viewer.py` tests errored because `work/.venv-rerun` does not contain `matplotlib` and the existing `mid360_matplotlib_viewer.py` imports it at module load. The Rerun viewer tests all passed in this venv. No dependency installation or unrelated file change was made.

Both new modules compiled successfully under system Python and `work/.venv-rerun/Scripts/python.exe`:

```powershell
python -m py_compile work\mid360_rerun_pipeline.py work\mid360_rerun_viewer.py
work\.venv-rerun\Scripts\python.exe -m py_compile work\mid360_rerun_pipeline.py work\mid360_rerun_viewer.py
```

Dependency evidence: `rerun-sdk=0.36.3` in `work/.venv-rerun`.

## Offline RRD smoke

Executed without opening native or web viewers:

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --sequence outputs\pointcloud\mid360_robot_moved_10s_frames.npz `
  --mode rrd `
  --output-rrd outputs\pointcloud\mid360_rerun_smoke_5frames.rrd `
  --max-frames 5
```

Final JSON summary reported offline/RRD mode, 5 processed frames, observed and nominal 10.0 Hz, final raw/dense/foreground counts of 18,096 / 90,232 / 3,660. The RRD was independently checked as present and non-empty: 1,648,912 bytes.

## Self-review and open concerns

- Rerun import remains lazy: system Python can run the entire suite without `rerun-sdk` installed.
- RRD mode calls `rr.save` before static or frame logging. The smoke produced a non-empty RRD with all required point layers, static world/background content, motion annotation, and diagnostics logging paths exercised.
- Live mode is intentionally limited to ROS `lookupNode`, `requestTopic`, and TCPROS point-message reads; its created socket is closed in the generator `finally` block.
- Native mode follows the brief and passes the sibling `rerun.exe` next to `sys.executable` to `rr.spawn`. No alternative executable override was added, and the separately supplied versioned Rerun binary was not touched.
- Visual correctness of the RRD/native/web rendering remains for the controller to inspect. This task intentionally did not open any viewer.
- The only incomplete verification is the unrelated venv Matplotlib suite failure described above; resolving it would require a separate decision to add Matplotlib to the Rerun virtual environment or make the old Matplotlib viewer import lazy.

## Fix round 1/5 — review findings corrected

### Changes made

- Replaced the misleading `web_uri` summary field with separate `grpc_uri`, `web_url`, and `web_port` fields. Web mode reports its Rerun gRPC connection URI separately from the local web URL `http://127.0.0.1:<web_port>`; RRD/native fields are `null` where they do not apply.
- `--mode rrd` with no `--sequence` now rejects `--max-frames 0` and requires an explicitly positive frame limit. Offline RRD remains allowed to replay all saved archive frames.
- Final JSON now includes `frame_limit` and `source_bound` (`max_frames`, `all_saved_frames`, or `unlimited_live` as applicable).
- Replaced the post-pull limit check with `bounded_frames`, backed by `itertools.islice`, so a positive live `--max-frames` limit does not read/decode one additional TCPROS message. The original generator is still closed in `finally`.
- Added parser, bounded-iterator, playback-bound, and endpoint-summary coverage. The Chinese README now documents RRD live limits, frame/source bounds, and the distinct gRPC versus browser endpoints.

### Fresh RED evidence

Before production changes, the new review tests were run with:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: 7 tests ran and 3 failed for the expected missing/incorrect behavior: `bounded_frames is missing`, live RRD with no explicit positive limit was accepted, and `visualization_summary is missing`. The initial fresh test version also established the missing APIs as assertion failures rather than test-loader errors.

### Fresh GREEN and verification evidence

Targeted post-fix command:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: 8/8 passed (`OK`, 0.202 s), including missing `--mode`, accepted live native/web routes, rejected unbounded live RRD, exact bounded-source consumption, playback-bound summary, and web/gRPC/RRD endpoint semantics.

System full suite:

```powershell
python -m unittest discover -s work -p "test_*.py" -v
```

Result: 50/50 passed (`OK`, 0.880 s).

Venv full suite was also re-run:

```powershell
work\.venv-rerun\Scripts\python.exe -m unittest discover -s work -p "test_*.py" -v
```

Result: all new Rerun tests passed; the same unrelated 8 existing Matplotlib-viewer tests errored because this venv still lacks `matplotlib`. No dependency was installed and no unrelated file was changed.

Both production modules passed `py_compile` under system Python and the Rerun venv.

### Fresh bounded RRD smoke

No native or web viewer was opened. The following local/offline command succeeded:

```powershell
work\.venv-rerun\Scripts\python.exe work\mid360_rerun_viewer.py `
  --sequence outputs\pointcloud\mid360_robot_moved_10s_frames.npz `
  --mode rrd `
  --output-rrd outputs\pointcloud\mid360_rerun_smoke_5frames.rrd `
  --max-frames 5
```

Its final JSON reported 5 processed frames, `frame_limit: 5`, `source_bound: "max_frames"`, RRD path, and `grpc_uri`, `web_url`, and `web_port` all `null` as required for RRD mode. The regenerated RRD exists and is non-empty: **1,648,911 bytes**.

## Fix round 2/5 — loopback-only Rerun service boundary

### Changes made

- Replaced Python `rr.spawn`, `rr.serve_grpc`, and `rr.serve_web_viewer` service startup with an owned external Rerun CLI subprocess for native/web modes. RRD mode continues to use `rr.save` locally and does not launch a service.
- Native/web CLI command construction is fixed to `--bind 127.0.0.1`; no public-bind CLI argument exists. The default executable is the verified project-local `work/tools/rerun-0.36.3/rerun.exe`, with optional, existing-file-validated `--rerun-exe PATH` override.
- Added `--grpc-port` (default `9876`). Native uses explicit port/bind/memory/server-memory/hidden-welcome/expected-data flags. Web uses the same loopback gRPC service plus `--web-viewer`, or `--serve-web` under `--no-open-browser`, and keeps `--web-port`.
- Added condition-based local TCP readiness polling before `rr.connect_grpc(rerun+http://127.0.0.1:<grpc_port>/proxy)`. It retries connection attempts until the deadline; it is not a fixed startup sleep.
- `run` owns the child process and calls `stop_owned_process` in its outer `finally`, after closing the source generator. This covers normal finite completion and exceptions/interrupt unwinding; a child that ignores terminate is escalated to kill.
- Native/web JSON summaries now include loopback `bind`, selected `rerun_exe`, `grpc_uri`, `web_url` where applicable, and `web_port`; RRD service fields are `null`. The Chinese README documents the loopback-only policy and endpoints.

### Fresh RED evidence

Before changing production code, the expanded native/web boundary tests were run:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: 13 tests ran with 5 assertion failures and 1 initially exposed parser API absence. The missing/incorrect behavior was explicit: `build_rerun_command is missing`, `wait_for_tcp_ready is missing`, `stop_owned_process is missing`, the legacy Python `rr.spawn` call remained present, and the old endpoint summary lacked bind/executable fields. The parser test was adjusted before implementation so the missing `--grpc-port` surfaced as an assertion failure (`--grpc-port is missing`) rather than a test error.

### Fresh GREEN and verification evidence

Targeted post-fix command:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: **13/13 passed** (`OK`, 0.229 s). New coverage proves:

- native/web commands always include loopback bind and the required CLI flags, with no `0.0.0.0` token;
- Web selects `--web-viewer` or `--serve-web` according to browser policy;
- parser offers `--grpc-port`, rejects the nonexistent public `--bind` option, and rejects a missing native/web executable path;
- readiness polling times out by attempted loopback connections, not fixed sleep;
- `_configure_rerun` contains no Python spawn/gRPC-server/web-server call path; and
- an owned running child receives terminate and wait cleanup.

System full suite:

```powershell
python -m unittest discover -s work -p "test_*.py" -v
```

Result: **55/55 passed** (`OK`, 0.897 s).

Venv full suite was re-run. All Rerun tests passed; the same unrelated eight existing Matplotlib-viewer tests still error because `work/.venv-rerun` lacks `matplotlib`. No dependency installation or unrelated code change was made.

Both production modules passed `py_compile` under system Python and the Rerun venv.

### Fresh offline RRD smoke

No native/web service or viewer was launched. The allowed five-frame offline RRD smoke was repeated successfully. Its final JSON reported RRD mode, 5 processed frames, `frame_limit: 5`, `source_bound: "max_frames"`, and `bind`, `rerun_exe`, `grpc_uri`, `web_url`, and `web_port` all `null`, as required when no service is started. The regenerated RRD is present and non-empty: **1,648,909 bytes**.

## Fix round 3/5 — bundled Rerun 0.36.3 CLI flag compatibility

### Changes made

- Replaced the invalid Rerun CLI `--expect-data` flag with the bundled 0.36.3-compatible `--expect-data-soon`.
- Kept the application-level `--web-port` option but map it to the bundled CLI's `--web-viewer-port` option, rather than the invalid CLI `--web-port` spelling.
- Updated command-flag tests and Chinese operator documentation with the exact 0.36.3 names.
- Added a non-viewer compatibility test: it builds the real default native and `--no-open-browser` web CLI commands, appends `--help`, and invokes the verified project `rerun.exe` parser with captured output and a timeout. It validates the full constructed argument vector without starting a service, viewer, browser, or device connection.

### Fresh RED evidence

Before production changes:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: 14 tests ran; 3 failures were expected. The command unit test lacked `--expect-data-soon`, and the new project-binary dry validation failed for native and web with exit code 2 and exact bundled CLI output:

```text
error: unexpected argument '--expect-data' found
tip: a similar argument exists: '--expect-data-soon'
```

No service was launched during this RED check: each invocation ended in CLI argument parsing/help handling.

### Fresh GREEN and verification evidence

Targeted post-fix command:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: **14/14 passed** (`OK`, 0.402 s), including both native and `--no-open-browser` web command vectors accepted by the actual project `rerun.exe` in help/dry mode.

System full suite:

```powershell
python -m unittest discover -s work -p "test_*.py" -v
```

Result: **56/56 passed** (`OK`, 1.060 s).

Both production modules passed `py_compile` under system Python and the Rerun venv.

### Fresh offline RRD smoke

No native/web service or viewer was launched. The bounded five-frame offline RRD smoke succeeded with the normal RRD-only command. Its final JSON reported 5 frames and all service-endpoint fields as `null`. The regenerated file is present and non-empty: **1,648,904 bytes**.

## Fix round 4/5 — gRPC flush-before-child-shutdown

### Changes made

- Added `cleanup_runtime(source, rr, process)` and use it from `run()`'s outer `finally`.
- Cleanup order is now fixed: source `close()` → `rr.disconnect()` → owned Rerun child termination/wait.
- `rr.disconnect()` exceptions are intentionally contained so the owned child is still terminated. Source-close exceptions still unwind normally, but nested `finally` blocks preserve disconnect and child cleanup.
- The Chinese README documents this ordering and its purpose: let the Rerun SDK close/flush its gRPC connection before its server process disappears.

### Fresh RED evidence

Before production changes:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: 15 tests ran; the new cleanup contract failed exactly because `cleanup_runtime is missing`.

### Fresh GREEN and verification evidence

Targeted post-fix command:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: **15/15 passed** (`OK`, 0.393 s). The new test records and requires source close, `rr.disconnect`, child terminate, and child wait in that exact order. It exercises both successful disconnect and a raised disconnect exception, confirming the child still terminates.

System full suite:

```powershell
python -m unittest discover -s work -p "test_*.py" -v
```

Result: **57/57 passed** (`OK`, 1.064 s).

Both production modules passed `py_compile` under system Python and the Rerun venv.

### Fresh offline RRD smoke

No native/web service or viewer was launched. The bounded five-frame offline RRD smoke succeeded. Its final JSON reported RRD mode and all service-endpoint fields as `null`; the regenerated RRD is present and non-empty: **1,648,913 bytes**.

## Fix round 5/5 — connect-failure child ownership closure

### Changes made

- Wrapped post-start `rr.connect_grpc(grpc_uri)` in `_configure_rerun()` with `try/except BaseException`.
- If SDK connection fails after the child has started and readiness succeeds, `_configure_rerun()` now calls `stop_owned_process(process)` before re-raising. This closes the ownership gap before the `(process, grpc_uri)` tuple reaches `run()`.
- Added a small README note describing this startup-failure cleanup path.

### Fresh RED evidence

Before production changes:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: 16 tests ran; the new injected-connect regression test failed exactly because its event trace ended after `rr.connect_grpc` and omitted `child.terminate`, `child.wait`.

### Fresh GREEN and final verification evidence

Targeted post-fix command:

```powershell
python -m unittest work/test_mid360_rerun_viewer.py -v
```

Result: **16/16 passed** (`OK`, 0.407 s). The regression test injects a `connect_grpc` failure after fake child start/readiness and verifies the exact event order: init → ready → connect failure → child terminate → child wait.

System full suite:

```powershell
python -m unittest discover -s work -p "test_*.py" -v
```

Result: **58/58 passed** (`OK`, 1.063 s).

Both production modules passed `py_compile` under system Python and the Rerun venv.

### Fresh offline RRD smoke

No native/web service or viewer was launched. The bounded five-frame offline RRD smoke succeeded, reporting all RRD service-endpoint fields as `null`. The regenerated RRD is present and non-empty: **1,647,005 bytes**.
