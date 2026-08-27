# Independent review: first Mid-360 foreground difference

## Scope and method

Read-only review of the current task brief, implementer report, production module,
unit tests, and the unchanged background, snapshot, and viewer interfaces.  No
device, ROS, service, robot, real point-cloud artifact, or production CLI was used.
The implementer's test commands were not repeated.  Two in-memory synthetic boundary
probes were used only to verify the integer-conversion and non-finite-summary findings.

## Spec compliance: ❌

The normal-path design satisfies several central requirements: it validates the basic
structured XYZ/model settings, uses `floor`, preserves the selected structured rows via
`points[mask].copy()`, implements the margin-1 Chebyshev cube correctly (including for
ordinary negative voxel coordinates), uses a local 27-key lookup rather than a global
background dilation, and emits the required NPZ/CLI fields for valid Livox inputs.

It is not spec-complete because the following required contracts are violated or not
enforced.

### Important — integer range validation can silently map a point to the wrong voxel

`foreground_mask` checks the floating quantized values against `np.iinfo(np.int64)` and
then casts them at [mid360_foreground.py:54](../../mid360_foreground.py:54)-[58](../../mid360_foreground.py:58).
At the positive boundary, `float(2**63)` compares equal to the float representation of
`int64.max`, so the `>` check does not reject it.  The subsequent `astype(np.int64)`
wraps it to `-9223372036854775808` (and emits a RuntimeWarning).  A synthetic point at
`x=2**63`, voxel size 1, was consequently reported as background when the background
contained the negative-minimum key, instead of raising the required range error.

The same unsafe signed conversion is applied to all accepted integer background keys at
[mid360_foreground.py:59](../../mid360_foreground.py:59).  For example, an allowed
`uint64` key of `2**64-1` becomes `-1` and suppresses a point in voxel `-1`.  With a
positive margin, the NumPy scalar additions at [mid360_foreground.py:65](../../mid360_foreground.py:65)
can overflow at either signed boundary as well.  This fails the brief's explicit
integer-key/range-validation requirement and can silently misclassify a point.

### Important — `summarize_foreground` does not fully ignore non-finite XYZ rows

The brief says that this independently callable API must ignore non-finite XYZ values.
The implementation filters such rows for median and bounds at
[mid360_foreground.py:80](../../mid360_foreground.py:81), but retains `len(points)` as
`point_count` at [mid360_foreground.py:83](../../mid360_foreground.py:83) and
[mid360_foreground.py:87](../../mid360_foreground.py:87).  A three-row synthetic input
with one finite row plus NaN and Inf rows reports `point_count: 3` while every geometric
field describes just one point.  The summary is therefore internally inconsistent and
does not consistently ignore the invalid rows.

### Important — the pickle-free NPZ guarantee is not enforced by the save API

`save_foreground_npz` accepts any structured dtype that happens to have XYZ fields
([mid360_foreground.py:95](../../mid360_foreground.py:105)); `_validate_xyz_points` has
no rejection of object-typed fields ([mid360_foreground.py:12](../../mid360_foreground.py:16)).
An in-memory structured array with float XYZ and an additional `object` field is
accepted, then `np.savez_compressed` stores object data that requires pickle to load.
That violates the required "no pickle/object arrays" output contract.  The Livox
seven-field dtype used by the normal path is safe, but a pure API must either reject an
object dtype before saving or otherwise guarantee a pickle-free artifact.

## Code quality/correctness: Not approved

The module is compact, readable, dependency-compliant (standard library plus NumPy),
and the normal margin-1 algorithm has the stated complexity: O(V + 27P) membership
work and O(V) background-set storage for V background keys and P valid points.  It also
avoids a global dilated-background allocation as required.

However, the correctness defects above are material at API boundaries.  They are not
covered by the current tests: no test exercises signed/unsigned conversion limits,
integer overflow during margin probing, a mixed finite/non-finite summary's point
count, or a structured object field through the NPZ writer.

### Minor — large margins materialize the entire offset cube

The requirement prohibits globally dilating the background, which the implementation
does avoid.  Nevertheless, [mid360_foreground.py:63](../../mid360_foreground.py:63)
materializes every local offset as a tuple.  Memory rises as O((2m+1)^3) before any
point lookup, so a caller-supplied large valid margin can fail from allocation rather
than merely incur the documented cubic lookup time.  This does not affect the required
default `margin_voxels=1` (27 offsets), but a generator or an explicit supported-margin
limit would make the general-margin contract more robust.

## Required disposition

Do not use the real-artifact CLI yet.  Correct the three Important API-contract issues,
add boundary tests for them, then rerun the specified targeted, full-suite, and
`py_compile` verification before a fresh independent review.

## Finding count

| Severity | Count |
| --- | ---: |
| Critical | 0 |
| Important | 3 |
| Minor | 1 |

## Fix round 1 re-review

### Scope and method

Read-only re-review of the updated implementation, regression tests, and implementation
report against the unchanged task brief and interfaces.  No device, ROS, service, robot,
real point-cloud artifact, or real-artifact CLI was used.  The implementer's test suite
was not repeated.  Independent in-memory probes verified the corrected boundaries and
serialization guard.

### Prior findings

| Prior finding | Result | Evidence |
| --- | --- | --- |
| Unsafe current/background integer conversion and margin overflow | Addressed | Keys are range-checked against exact `int32` bounds before conversion, stored as Python-integer tuples, and neighbor arithmetic is Python-integer arithmetic ([mid360_foreground.py:37](../../mid360_foreground.py:37)-[44](../../mid360_foreground.py:44), [60](../../mid360_foreground.py:60)-[80](../../mid360_foreground.py:80)). An in-memory probe suppressed the exact `int32.max` background endpoint and raised `ValueError` for `int32.max + 1` current coordinates and a `uint64.max` background key. |
| Non-finite rows counted in independent summaries | Addressed | The finite subset now controls both count and geometry; an all-NaN/Inf probe returned point count `0` and null vectors ([mid360_foreground.py:91](../../mid360_foreground.py:91)-[106](../../mid360_foreground.py:106)). |
| Object fields could create a pickle-requiring points payload | Addressed | `dtype.hasobject` is rejected before writing ([mid360_foreground.py:109](../../mid360_foreground.py:109)-[122](../../mid360_foreground.py:122)); an object-field structured input raised `ValueError` before the specified output path could be created. |
| Offset cube materialized for large margins | Addressed | Nested range iteration is lazy per membership probe ([mid360_foreground.py:73](../../mid360_foreground.py:80)). A margin of 1,000,000 completed on the first matching offset without allocating an offset cube. Margin-1 remains at most 27 membership probes per valid point. |

The revised tests cover each former API-boundary defect ([test_mid360_foreground.py:135](../../test_mid360_foreground.py:135)-[167](../../test_mid360_foreground.py:167)), and the report records the stated RED/GREEN/full-suite/compile evidence.  The fresh independent probes above agree with the repaired behavior.

### Updated verdicts

- Spec compliance: ✅
- Code quality/correctness: Approved

### Fix-round count

| Category | Count |
| --- | ---: |
| Prior findings addressed | 4 |
| Prior findings open | 0 |
| New Critical | 0 |
| New Important | 0 |
| New Minor | 0 |
