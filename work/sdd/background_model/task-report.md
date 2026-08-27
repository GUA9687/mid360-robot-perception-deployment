# Multi-frame empty-scene sequence and voxel background report

Status: DONE_WITH_CONCERNS

## Scope and safety boundary

Implemented only local, offline pure helpers plus an unexecuted read-only TCPROS CLI. No device connection, ROS topic request, ROS publication, ROS service call, live capture, remote filesystem write, or Livox runtime change was performed.

## Files created or modified

- Created `work/mid360_background.py`.
- Created `work/ros1_background_capture.py`.
- Created `work/test_mid360_background.py`.
- Created `work/test_ros1_background_capture.py`.
- Created this report: `work/sdd/background_model/task-report.md`.

## TDD evidence

### RED command

```powershell
python -m unittest work\test_mid360_background.py work\test_ros1_background_capture.py
```

Observed expected failure before any new implementation existed: test collection raised `FileNotFoundError` for `work/mid360_background.py`. The first test module could not load the required production module, so no background behavior could pass accidentally. The raw-sequence module was likewise absent at this point but was not reached because unittest stopped during the first import failure.

The test suite added before implementation covers the required concrete breaks: transient-voxel thresholding, duplicate points in one frame, NaN/Inf/near-origin filtering, invalid settings and empty input, background archive fidelity, and all seven raw Livox fields/frame boundaries/timestamps through the raw sequence archive.

### GREEN commands

```powershell
python -m unittest work\test_mid360_background.py work\test_ros1_background_capture.py
```

Result: `Ran 6 tests in 0.133s` — `OK`.

```powershell
python -m unittest discover -s work -p "test_*.py" -v
```

Result: `Ran 13 tests in 0.702s` — `OK`.

```powershell
python -m py_compile work\mid360_background.py work\ros1_background_capture.py
```

Result: successful, no compiler output.

## Implementation summary

- `build_voxel_background` validates the requested settings, filters non-finite XYZ and range below `min_range`, uses `floor(xyz / voxel_size)`, deduplicates each frame's voxel keys, applies `ceil(frame_count * min_presence_ratio)`, and emits lexicographically sorted `int32` keys/counts.
- Background NPZ archives use only numeric arrays and load with `allow_pickle=False`.
- Raw sequence packing concatenates same-dtype structured frames, stores `int64` frame offsets beginning at zero and ending at the concatenated length, normalizes per-frame metadata through JSON, and reconstructs copied frame slices exactly without pickle.
- The capture CLI accepts the requested five arguments, uses the existing TCPROS helpers to read exactly `SAMPLE_COUNT` messages, always closes a created socket in `finally`, saves the raw sequence before building/saving the default background, and prints the requested JSON summary. It was deliberately not executed.

## Self-review and concerns

- The capture path retains every decoded frame and then creates a concatenated `points` array to serialize the raw sequence. At the serialization peak, memory can therefore include the original frames plus a second uncompressed concatenation, in addition to NumPy temporaries and compressed-output buffers. A 300-frame capture needs capacity planning based on observed points per frame; raw structured Livox records are typically 26 bytes per point in the provided field layout before Python/NumPy and duplicate-buffer overhead. This is a memory concern, not a correctness failure.
- The model itself processes one frame at a time after receiving the frame list, but the live CLI intentionally retains all frames because the required raw sequence must be saved exactly. For high-density or long captures, a future streaming format/spool design would need explicit approval because it changes persistence behavior and scope.
- The live ROS negotiation and exact 300-frame behavior remain unverified by design. Controller review and a separately authorized read-only capture are still required.

## Review fix round 1 of 5

Status: DONE_WITH_CONCERNS

### Review findings addressed

- `build_voxel_background` now converts numerical settings once, rejects non-finite `voxel_size`, `min_range`, and ratio values before arithmetic, and rejects a quantized coordinate outside the signed `int32` range before conversion.
- `unpack_raw_sequence` now requires metadata to be a JSON-safe list with exactly one item for each reconstructed frame. `load_raw_sequence_npz` converts malformed JSON/archive structure failures to `ValueError`; direct packing remains validated as before.
- Added deterministic `preflight_capture_memory`. It models the retained frames, the required contiguous raw-sequence concatenation, and one additional equal-sized serialization/compression working buffer as three raw-data buffers. The fixed cap is 512 MiB. The CLI performs the default expected-density preflight before its first XML-RPC/topic action, repeats a conservative projected check as it observes denser frames, rejects an over-cap capture, and reports actual `raw_sequence_bytes` and `estimated_peak_bytes` in its JSON summary.

### Fresh strict TDD evidence for this review round

The original combined RED cannot be retroactively changed: it stopped at the first missing `mid360_background.py` import, so it did not separately establish the original raw-sequence RED. That historical limitation remains recorded above; no evidence was rewritten or fabricated.

The following newly added behaviors were tested before their production fixes. Each command was run before production edits and failed for the named missing validation/behavior.

```powershell
python -m unittest work.test_mid360_background.VoxelBackgroundTests.test_rejects_nonfinite_settings_and_voxel_keys_outside_int32_range
```

RED observed: `voxel_size=inf`, `min_range=nan`, and `min_range=inf` did not raise `ValueError`; `voxel_size=nan` and an extreme quantized coordinate reached unsafe casts and surfaced `OverflowError`/a runtime warning instead of the required `ValueError`.

```powershell
python -m unittest work.test_ros1_background_capture.RawSequenceTests.test_unpack_and_load_reject_non_list_or_mismatched_metadata
```

RED observed: dictionary, mismatched-list, non-JSON-safe metadata, and a malformed archive metadata JSON value all returned without the required `ValueError`.

```powershell
python -m unittest work.test_ros1_background_capture.RawSequenceTests.test_capture_memory_preflight_allows_expected_300_frame_layout_and_rejects_excess
```

RED observed: `preflight_capture_memory` was missing.

The exact post-fix GREEN commands for those behaviors were the same three commands above. Each returned `Ran 1 test` and `OK`.

### Review-round verification

```powershell
python -m unittest work\test_mid360_background.py work\test_ros1_background_capture.py
```

Result: `Ran 9 tests in 0.149s` — `OK`.

```powershell
python -m unittest discover -s work -p "test_*.py" -v
```

Result: `Ran 16 tests in 0.714s` — `OK`.

```powershell
python -m py_compile work\mid360_background.py work\ros1_background_capture.py
```

Result: successful, no compiler output.

### Budget calculation and self-review

- Required expected layout: `300 * 20,000 * 26 = 156,000,000` raw sequence bytes (about 148.8 MiB). The deterministic three-buffer estimate is `468,000,000` bytes (about 446.3 MiB), below the fixed `536,870,912` byte (512 MiB) cap, so the required layout is allowed by a pure scale test with no large point-array allocation.
- Excess test: `400 * 20,000 * 26 * 3 = 624,000,000` estimated bytes, which is rejected without allocating the excessive data.
- The estimate is deliberately conservative relative to the known retained-frame plus concatenation design but it is still a deterministic preflight rather than a measured process-RSS limit. NumPy allocation behavior, NPZ compression workspace, and other processes can make actual peak memory higher; a controller should leave host headroom and treat an over-cap rejection as a safe stop, not lower the cap without review.
- No live capture, TCPROS negotiation, XML-RPC topic request, or device connection was run in this review round.
