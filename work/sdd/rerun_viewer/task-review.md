# Mid-360 Rerun viewer prototype — independent read-only review

## Scope and method

Reviewed the complete files and existing interfaces named in `review-package.md`: task brief/report, both production modules, both new test modules, Chinese guide, ROS TCPROS/sequence/background/foreground interfaces, ground-transform JSON, motion JSON, and the metadata schema of the referenced NPZ inputs.  The RRD was only checked for presence and size; it was **not** opened.  No device/ROS connection, viewer launch, source modification, or repeat of the full test suites was performed.

Evidence used:

- Installed venv metadata identifies `rerun-sdk` as **0.36.3**.  Its inspected signatures match the called `serve_grpc` / `serve_web_viewer` parameters; its docs state that `serve_grpc` returns a gRPC connection URI, not a web-viewer URL.
- `outputs/pointcloud/mid360_rerun_smoke_5frames.rrd` exists and is non-empty: **1,648,912 bytes**.
- The input archive has 100 frames / 1,999,968 structured points; its per-point `timestamp` is `float64`.  The pipeline uses nominal frame times instead of interpreting that field as seconds.

## Spec compliance — ❌

### Satisfied contracts

- The ground transform is validated as finite, 3x3, orthogonal at `1e-8`, and proper (`det=+1`); the code implements the JSON convention `world = R * (lidar - origin)` correctly in row-vector NumPy form.  The actual calibration also declares a right-handed Z-up world frame.
- Structured transforms filter invalid/near-range lidar points before converting them, preserve the structured dtype/non-XYZ fields, and return finite world-space XYZ layers in metres.
- The dense window is time based, copy owning, uses the specified inclusive 500 ms boundary (`age <= window_seconds`), and is continuously maintained per frame while the visual dense entity is emitted every `dense_every` frames (default 5).
- Foreground masking is correctly performed in lidar coordinates before the ground transform.  Offline iteration preserves metadata and uses `frame_index / nominal_hz`, so it makes no per-point timestamp-unit assumption.
- Rerun remains lazily imported.  The RRD branch calls `rr.save()` after init and before `log_static()`/any frame logs.  Required world/background/raw/dense/foreground/motion/diagnostic entities and the integer `frame` timeline are represented.
- The CLI provides all required source/mode options, safe positive-value validation, the specified defaults, and a `finally` path that closes a created TCPROS socket.  Web startup order is gRPC first, then web viewer; finite offline web playback supports `--hold-seconds`.
- The supplied README accurately describes the read-only boundary and native/web/offline commands.  The local Rerun docs describe default gRPC connections as `localhost` and default CORS as localhost plus rerun.io; the reviewed code does not introduce an explicit public bind or relaxed CORS policy.

### Important finding

1. **`web_uri` is not web-viewer information.**  `mid360_rerun_viewer.py:202` stores the return from `rr.serve_grpc()` in `web_uri`, and lines 260–261 print it as `"web_uri"`.  Rerun 0.36.3 documents that return value as the **gRPC** server URI.  `serve_web_viewer()` returns `None` and is served on `web_port` (default 9090), but the final JSON omits both a web URL/port field and a correctly named gRPC field.  This fails the brief's required final `RRD/web information` summary in the web mode and can direct a consumer to the wrong endpoint.

Required correction: report separate, accurately named values, for example `grpc_uri` and a local `web_url`/`web_port` derived from the selected port, while keeping the actual bind policy explicit and documented.

## Code quality / correctness — Not approved

### Important finding

1. **Unbounded RRD capture can consume unbounded memory/disk in live mode.**  The CLI explicitly permits a live source when `--sequence` is omitted (`run`, lines 216–217), and `--max-frames 0` means unlimited live processing.  The RRD path uses `rr.save()` without a frame/size guard; Rerun then receives a new raw cloud every frame, plus foreground, diagnostics and periodic dense clouds.  This is especially material for this input class (the supplied 100-frame archive alone contains about 52 MB of raw structured points).  Native/web modes have Rerun memory limits, but RRD mode has no comparable bound.  A long-running live RRD invocation can therefore grow without a safe operational limit.

Required correction: for `--mode rrd` with live input, require an explicit positive `--max-frames` (or a clearly documented, enforced byte/frame cap), and include the imposed limit in the final summary.  For offline RRD, report the archive/frame bound and expected size behaviour.

### Minor findings

1. **Live `--max-frames` consumes one extra TCPROS message.**  The `for` statement advances `iter_live_sequence` before `run` checks `processed >= args.max_frames` (lines 224–226).  Thus a limit of five processes/logs five frames but still reads and decodes frame six before breaking.  Check the limit before advancing the iterator (or use an `islice`-style bounded source) so bounded live runs are exact and do not wait for an unnecessary next message.

2. **CLI coverage is narrower than the stated validation contract.**  The CLI tests cover missing RRD output, native/RRD-output conflict, non-positive window, and non-positive dense cadence, but do not cover a missing `--mode`, the no-sequence/live route, or the final-summary endpoint semantics.  Add small pure parser/summary tests; no device or viewer is needed.

## Counts and disposition

| Axis | Verdict | Critical | Important | Minor |
| --- | --- | ---: | ---: | ---: |
| Spec compliance | **❌** | 0 | 1 | 0 |
| Code quality / correctness | **Not approved** | 0 | 1 | 2 |
| Total | — | **0** | **2** | **2** |

The two Important findings should be addressed and independently rechecked before this prototype is accepted.  The review does not make a visual-rendering claim because no viewer was opened.

## Fix round 1/5 — scoped independent re-review

### Scope and fresh evidence

This is a scoped re-review of the four findings recorded above.  I re-read the updated production CLI, CLI tests, README, and implementer report.  I did not alter production code, connect ROS/devices, open a native/web viewer, or rerun a full suite.

Independent fresh verification ran `python -m unittest work/test_mid360_rerun_viewer.py -v`: **8 tests passed** in 0.185 s.  This imported no `rerun` module and started no viewer.  The smoke RRD was statically rechecked as present/non-empty at **1,648,911 bytes**.

### Previous findings

| Prior finding | Re-review evidence | Status |
| --- | --- | --- |
| Mislabelled gRPC URI as a web URI | `visualization_summary()` emits distinct `grpc_uri`, `web_url` (`http://127.0.0.1:<web_port>`), and `web_port`; the Web branch retains the actual `serve_grpc()` return as `grpc_uri`.  Endpoint-summary tests cover RRD, native, and web modes. | **Addressed** |
| Unbounded live RRD growth | Parser now rejects live `--mode rrd` when `--max-frames` is zero/missing; explicit positive limits pass.  `playback_bound_summary()` reports `frame_limit` and `source_bound`, and README documents the condition. | **Addressed** |
| One extra live message consumed at the cap | `run()` wraps the original source with `bounded_frames()`/`itertools.islice` before iteration, while the original generator is still closed in `finally`.  The independent generator-pull test verifies a limit of two consumes exactly two items. | **Addressed** |
| Incomplete parser/summary coverage | Tests now cover missing mode, live native/web routes, rejected unbounded live RRD, exact limiting, endpoint labelling, and source/frame-bound summaries. | **Addressed** |

### Re-review disposition

- **Spec compliance: ✅** The corrected final JSON now conveys accurately named RRD/gRPC/web information and the source/frame bound required for safe RRD use.
- **Code quality / correctness: Approved.** The live RRD growth path is bounded by contract, and the cap no longer advances the source beyond the requested frame count.
- **Addressed: 4; open: 0; new: 0.**

This approval remains limited to the reviewed contracts and non-visual behaviour.  It does not assert visual correctness of a native/web rendering, which was intentionally not opened.

## Fix round 2/5 — scoped independent re-review

### Scope and method

Re-read the updated production CLI, test module, README, and implementer report for the newly reported native `0.0.0.0:9876` listener.  I did not launch a viewer, Rerun service, device, or ROS connection.  I did inspect the project-owned binary using `rerun.exe --help` / `--version`; those commands only print metadata and quit.

Fresh, non-viewer evidence:

- The project default exists at `work/tools/rerun-0.36.3/rerun.exe`, identifies as Rerun CLI **0.36.3**, and its SHA-256 is the documented `5AC9FA4131C37F738DE3F7D292CF47E33E70A251C4B351866FFB59B2188812E2`.
- `python -m unittest work/test_mid360_rerun_viewer.py -v` completed **13/13**.  This result is not sufficient to accept the external process contract; the failing boundary is not exercised by those tests.
- The binary's own help says `--bind` defaults to `0.0.0.0`, confirms that the program's explicit `--bind 127.0.0.1` is the required loopback protection, and identifies the actual 0.36.3 option names below.

### Addressed implementation properties

- Native and web command construction includes `--bind 127.0.0.1` and exposes no Python `--bind` override.  Once the command uses valid options, the CLI's documented bind flag applies to its listener(s), avoiding the prior default-all-interface behaviour.
- `--rerun-exe` defaults to the project-local binary and native/web parsing requires an existing file.
- `start_loopback_rerun()` waits for a successful TCP connection to `127.0.0.1:<grpc_port>` before `_configure_rerun()` calls `rr.connect_grpc`; there is no fixed startup sleep.
- `_configure_rerun()` has no `rr.spawn`, `rr.serve_grpc`, or `rr.serve_web_viewer` path.  It instead owns the external child, and the outer `run()` `finally` closes the source then calls `stop_owned_process()`.  This `finally` also runs during exception and `KeyboardInterrupt` unwinding; a startup/readiness exception cleans up in `start_loopback_rerun()`.
- Endpoint summaries distinguish the loopback bind, selected executable, gRPC URI, and web URL/port.

### New Critical finding

1. **The constructed native and web commands use option names that the bundled Rerun 0.36.3 binary rejects, so neither mode can start.**

   - `build_rerun_command()` adds `--expect-data` (line 150), but the inspected binary rejects it with `unexpected argument '--expect-data'` (exit 2) and suggests the valid `--expect-data-soon`.
   - The web branch adds `--web-port` (line 153), but the same binary rejects it with `unexpected argument '--web-port'` (exit 2).  The valid option displayed by its help is `--web-viewer-port`.

   The child exits before binding; the readiness loop then times out and prevents `connect_grpc`, so this is fail-safe with respect to the reported public listener but it makes both user-facing native and web modes non-functional.  README lines 30, 37, and 42 and the report repeat the invalid names.  The tests also encode those invalid tokens as required strings, explaining why all 13 pass without catching the problem.

   Required correction: use `--expect-data-soon` and `--web-viewer-port`; update README/report and tests to validate against the actual 0.36.3 CLI surface (for example, a non-viewer `rerun.exe --help`/argument-parser compatibility test for the project-owned binary).  After the correction, independently verify a launched process's listening address remains exactly loopback before any SDK connection.

### Disposition

- **Spec compliance: ❌** Native and web modes cannot honour their invocation contract with the bundled binary.
- **Code quality / correctness: Not approved.** The loopback/readiness/cleanup design is sound in source, but a Critical executable-interface mismatch prevents it from functioning; current tests provide a false-positive green result for that boundary.
- **Addressed: 5; open: 1; new: 1.**  The open item is the original native/web service capability pending a valid command; the new item is the Critical option-name mismatch.
- **Severity in this round: Critical 1; Important 0; Minor 0.**

## Fix round 3/5 — scoped independent re-review

### Fresh evidence

Re-read the updated production CLI, CLI tests, README, and round-3 report section.  No viewer, Rerun service, device, or ROS connection was started.

- `build_rerun_command()` now emits the bundled 0.36.3 names `--expect-data-soon` and, for Web, `--web-viewer-port <args.web_port>`; the public application option remains `--web-port` and is mapped internally as required.
- The README and round-3 report now use those same names and document the mapping.
- Fresh independent `python -m unittest work/test_mid360_rerun_viewer.py -v` completed **14/14** in 0.404 s.  Its added actual-binary compatibility test builds the default native and no-browser Web vectors, appends `--help`, then executes the project-local binary with captured output and a timeout; this checks the actual parser without starting a service/viewer.
- I additionally checked the distinct default-Web vector (`--web-viewer`) with the project binary and appended `--help`; it returned **exit 0** without starting a service or viewer.  This closes the only branch not directly exercised by the new compatibility test.

### Re-review findings

The round-2 Critical mismatch is addressed: the bundled binary accepts the corrected native and Web command vectors in non-viewer parser mode.  The app-level `--web-port` is not forwarded as the invalid CLI spelling.  The real-binary compatibility test prevents recurrence of the exact mock/string-only false-green failure that exposed `--expect-data` and `--web-port`.

The previously-open native/web service capability is consequently no longer blocked at command parsing.  This review does not claim a running-listener result or visual rendering result, because both were intentionally outside the no-service/no-viewer scope.

### Disposition

- **Spec compliance: ✅** for the scoped 0.36.3 CLI compatibility correction.
- **Code quality / correctness: Approved** for this scoped round.
- **Addressed: 2; open: 0; new: 0.**  The two closed items are the prior Critical option mismatch and the service capability it blocked.

## Fix round 4/5 — scoped independent re-review

### Fresh evidence

Re-read the updated cleanup implementation, tests, README, and round-4 report.  No Rerun viewer/service, device, or ROS connection was launched.

- Fresh `python -m unittest work/test_mid360_rerun_viewer.py -v` completed **15/15** in 0.389 s.
- `cleanup_runtime()` is now invoked by the outer `run()` `finally` and uses nested `finally` blocks.  The source order is `source.close()` → `rr.disconnect()` → `stop_owned_process()`.
- Besides the supplied test's successful-disconnect and failing-disconnect cases, I independently exercised an in-memory fake where `source.close()` raises.  The recorded order was `source.close`, `rr.disconnect`, `child.terminate`, `child.wait`; the original source exception then propagated.  This confirms the required child cleanup for both specified cleanup-step error cases.

### Addressed finding

The reported normal-completion shutdown race is addressed in the implementation: the SDK disconnect/flush attempt occurs before termination of the owned gRPC child.  `rr.disconnect()` errors are contained, and a source-close error does not bypass the disconnect or child-cleanup finally blocks.  README and report describe the same order.

### New Important finding

1. **A `rr.connect_grpc()` failure after successful child readiness leaks the owned Rerun child.**

   `_configure_rerun()` stores the new child in its local `process` (line 319), then calls `rr.connect_grpc()` (line 321).  If that call raises, the function does not return.  Consequently the tuple assignment in `run()` (line 334) never assigns that local child to the outer `process`, which remains `None`; the outer `finally` then calls `cleanup_runtime(source=None, rr, process=None)` and cannot stop the child.

   I independently confirmed this without a process/service: a fake Popen child, a successful fake readiness waiter, and a fake `connect_grpc()` that raises recorded only `rr.init`, `ready`—no `child.terminate` or `child.wait`.

   Required correction: inside `_configure_rerun()`, wrap `rr.connect_grpc()` after process creation in `try/except BaseException`, call `stop_owned_process(process)` on failure, then re-raise; add a pure regression test asserting terminate/wait after the injected connect failure.  This is distinct from the now-correct cleanup-runtime source/disconnect paths.

### Disposition

- **Spec compliance: ❌** for this scoped cleanup contract: child cleanup still fails for a realistic post-readiness exception path.
- **Code quality / correctness: Not approved.**
- **Addressed: 1; open: 0; new: 1.**
- **Severity in this round: Critical 0; Important 1; Minor 0.**

## Fix round 5/5 — final scoped independent re-review

### Fresh evidence

Re-read the corrected `_configure_rerun()` branch, its regression test, the minimal README note, and the round-5 report section.  I did not launch a viewer, Rerun service, ROS connection, or device.

Fresh `python -m unittest work/test_mid360_rerun_viewer.py -v` completed **16/16** in 0.389 s.  The suite includes the injected post-readiness `connect_grpc()` failure: its exact verified event trace is `rr.init` → `ready` → `rr.connect_grpc` → `child.terminate` → `child.wait`.

### Re-review finding

The previous Important ownership leak is addressed.  After `start_loopback_rerun()` succeeds, `_configure_rerun()` now wraps `rr.connect_grpc(grpc_uri)` in `except BaseException`, calls `stop_owned_process(process)`, and re-raises.  This handles ordinary connection exceptions as well as interrupt-style exceptions before the child could otherwise be returned to `run()`.

The source-close/disconnect cleanup order from round 4 is unchanged, and README/report accurately describe only this newly fixed startup-failure ownership path.  No new issue was found in the scoped final re-review.

### Final disposition

- **Spec compliance: ✅** for all reviewed prototype and follow-up contract items.
- **Code quality / correctness: Approved.**
- **Addressed: 1; open: 0; new: 0.**

This is a non-visual, no-service approval.  It does not assert an actual native/Web rendering or live-listener run, which was explicitly outside this review scope.
