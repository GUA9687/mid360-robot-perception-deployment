# Foreground difference implementation report

## Status

DONE_WITH_CONCERNS

The requested offline, deterministic first voxel foreground difference is implemented.  No device, ROS, service, or robot-control operation was performed, and the controller-owned real point-cloud artifacts were not opened or changed.

## Files created

- `work/mid360_foreground.py`
- `work/test_mid360_foreground.py`
- `work/sdd/foreground_diff/task-report.md`

## Behaviour delivered

- Validates structured `x`, `y`, `z` input, background voxel model shape/type, voxel size, integer non-negative margin, and finite non-negative range cutoff.
- Treats non-finite and near-origin points as invalid (always `False` in the foreground mask).
- Uses floor voxel quantization and exact occupancy for zero margin.
- Applies the requested Chebyshev cube margin by probing only the `(2m+1)^3` local keys around each valid point; it does not materialize a globally dilated background array.
- Extracts with `points[mask].copy()` to retain the full original structured dtype and seven Livox fields.
- Produces JSON-safe summaries and pickle-free foreground NPZ provenance.
- Provides the requested local-file CLI. Its test uses temporary synthetic files only; it was not run with the robot/current real NPZ inputs.

## TDD evidence

### RED 1

Command:

```text
python -m unittest work/test_mid360_foreground.py -v
```

Observed expected failure: `FileNotFoundError` for the absent `work/mid360_foreground.py`. The test suite had already specified the required mask, extraction, summary, validation, and NPZ behaviours.

### GREEN 1

Command:

```text
python -m unittest work/test_mid360_foreground.py -v
```

Result: 7 tests ran, all passed after the minimal pure-interface implementation.

### RED 2 (CLI)

Command:

```text
python -m unittest work/test_mid360_foreground.py -v
```

Observed expected failure: `AttributeError: module 'mid360_foreground' has no attribute 'main'` after adding the CLI behaviour test against temporary synthetic NPZ files.

### GREEN 2 (CLI)

Command:

```text
python -m unittest work/test_mid360_foreground.py -v
```

Result: 8 tests ran, all passed after adding the small local-file CLI.

## Final verification

```text
python -m unittest discover -s work -p "test_*.py" -v
```

Result: 24 tests ran in 0.809 seconds; all passed.

```text
python -m py_compile work/mid360_foreground.py
```

Result: exit code 0; no compiler output.

## Self-review and concerns

- Expected `margin_voxels=1` work is approximately 27 hash lookups per valid point: around 540,000 membership tests for 20,000 points. The 5,838 background voxels are held once in a Python set. This avoids the larger memory cost of dilating all background voxels globally.
- Runtime grows cubically with caller-selected margins, so very large margins are intentionally supported but may be expensive. The normal/default margin is 1.
- Verification intentionally stops at synthetic local NPZs. The controller must separately review and run the CLI against the real snapshot/background artifacts before interpreting the foreground as a physical-scene result.

## Fix round 1: independent-review corrections

### Scope

This append addresses all three Important findings and the one Minor finding in `task-review.md`. No device, ROS, service, robot-control, real-artifact NPZ, or production CLI operation was performed.

### Fresh RED evidence

After first adding the four regression behaviours, this command was run before changing the implementation:

```text
python -m unittest work/test_mid360_foreground.py -v
```

Result: 12 tests ran; 5 failed for the expected pre-fix reasons:

- current quantized voxel coordinates just below/above the signed int32 bounds were accepted instead of rejected;
- an overflowing `uint64` background key was accepted instead of rejected;
- `summarize_foreground` reported all rows rather than only finite XYZ rows;
- `save_foreground_npz` accepted a structured object field.

The positive/negative int32 boundary case itself passed before and after the change; it proves that exact persisted-key limits remain usable with `margin_voxels=1`.

### Implementation corrections

- Background voxel coordinates are converted individually to Python integers and rejected unless every coordinate lies in the exact signed int32 range. This rejects unsafe signed or unsigned values before any narrowing conversion.
- Quantized current coordinates are checked for finiteness and exact signed int32 bounds before conversion. Accepted keys are converted to Python integer tuples.
- Margin neighbor additions use Python integers, so probing cannot wrap at a NumPy signed-integer boundary.
- Neighbor offsets are generated lazily through nested `range` loops per point. No `(2m+1)^3` offset tuple is materialized.
- `summarize_foreground` now counts only finite XYZ rows and returns `0` plus null vectors when every row is non-finite.
- `save_foreground_npz` rejects structured dtypes with `dtype.hasobject`, guaranteeing its `points` payload does not require pickle.

### GREEN and final verification

Targeted command:

```text
python -m unittest work/test_mid360_foreground.py -v
```

Result: 12 tests ran in 0.158 seconds; all passed.

Full-suite command:

```text
python -m unittest discover -s work -p "test_*.py" -v
```

Result: 28 tests ran in 0.699 seconds; all passed.

Compile command:

```text
python -m py_compile work/mid360_foreground.py
```

Result: exit code 0; no compiler output.

### Self-review

For the normal margin of 1, each valid point probes at most 27 set members. The background set stores the 5,838 persisted keys once. General margins retain cubic lookup time by definition, but now have O(1) additional offset-storage rather than allocating the full cube. The unchanged remaining boundary is deliberate: live-artifact CLI execution remains controller-owned and has not been performed.
