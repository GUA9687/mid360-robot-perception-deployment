# Independent review: Mid-360 multi-frame background model

Review scope: the task brief, implementation report, all four new production/test
files, and the listed existing TCPROS decoder/viewer interfaces.  This was a
static, read-only review.  I did not reconnect to the device, invoke the CLI, or
repeat the implementer's targeted/full test commands.

## Verdicts

- **Spec compliance: ❌**
- **Code quality: Not approved**

Finding counts: **Critical 0, Important 3, Minor 2**.

## Spec compliance

### Requirements confirmed

- `build_voxel_background` has the required signature and returns the required
  keys and scalar settings.  It filters finite/range-valid XYZ, applies
  `floor`, deduplicates per frame, uses `ceil`, and sorts keys
  ([`mid360_background.py`](../../mid360_background.py):15-53).  The empty
  result is correctly shaped `(0, 3)` because of `reshape(-1, 3)`.
- The background archive stores numeric arrays only, loads with
  `allow_pickle=False`, and restores the specified model data
  ([`mid360_background.py`](../../mid360_background.py):56-81).
- The raw-sequence helpers concatenate same-dtype structured frames, retain
  `int64` offsets beginning at zero, serialize metadata as JSON, use
  `allow_pickle=False`, and return copied frame slices
  ([`ros1_background_capture.py`](../../ros1_background_capture.py):26-80).
  This preserves the seven supplied Livox fields and timestamps rather than
  rebuilding a lossy dtype.
- The CLI accepts exactly the five positional inputs, uses the reused TCPROS
  header/exact-read/decoder helpers, reads exactly `SAMPLE_COUNT` payloads,
  writes the raw sequence before the default background, emits the requested
  summary fields, and closes the TCPROS socket in `finally`
  ([`ros1_background_capture.py`](../../ros1_background_capture.py):83-137).
  The code only performs the permitted `requestTopic` negotiation; it does not
  publish, register, call services, write remotely, or alter the Livox runtime.
- The tests exercise real pure functions and each names the concrete regression
  it is intended to catch ([`test_mid360_background.py`](../../test_mid360_background.py):32-104;
  [`test_ros1_background_capture.py`](../../test_ros1_background_capture.py):20-52).
  The report supplies an allowed status, exact GREEN/full-suite commands and
  counts, plus a memory self-review.

### Important finding — strict TDD evidence is incomplete

The brief requires each of the six new behaviours to be added, run, and
observed failing before implementation ([`task-brief.md`](task-brief.md):16,
66-75, 95-98).  The report records only one collection-time
`FileNotFoundError` for `mid360_background.py`; `unittest` stopped before it
loaded the raw-sequence test module, and it did not demonstrate the individual
behaviour failures ([`task-report.md`](task-report.md):19-27).  A missing module
does establish that no implementation test could pass, but it is not the
requested observed-red evidence for every behaviour, especially the raw
sequence test that was never reached.  The TDD/verification portion of the
spec is therefore not fully evidenced.

## Code quality and correctness

### Strengths

- The implementation is compact, deterministic, uses only the authorized
  standard-library/NumPy dependencies, and avoids a fragile second TCPROS
  decoder.  Importing the established decoder and header helpers preserves the
  point-field layout/transport contract.
- Per-frame set construction correctly prevents duplicate returns in one voxel
  from inflating frame presence ([`mid360_background.py`](../../mid360_background.py):30-44).
- `finally` cleanup covers all paths after TCPROS socket creation
  ([`ros1_background_capture.py`](../../ros1_background_capture.py):93-137).

### Important finding — no safe, realistic 300-frame memory envelope

The capture path retains every decoded frame in `frames` and then
`save_raw_sequence_npz` creates a complete second contiguous `points` array;
the compressed NPZ writer can add further large temporary buffers
([`ros1_background_capture.py`](../../ros1_background_capture.py):28-44,
112-122).  The report accurately describes this risk but leaves it as an
unbounded concern without an observed frame-size budget, a preflight/cap, a
streaming/spool design, or a 300-frame-scale test
([`task-report.md`](task-report.md):56-60).  This does not invalidate small
captures, but it leaves the requested realistic 300-frame operating behaviour
unverified and can exhaust memory before either archive is completed.

### Important finding — malformed non-finite settings produce invalid models

`voxel_size=float('nan')` and `min_range=float('nan')` pass the current
comparisons.  The former then quantizes with NaN and casts to integer; the
latter silently filters out every point instead of rejecting the malformed
setting ([`mid360_background.py`](../../mid360_background.py):19-24, 34-43).
Likewise, `voxel_size=inf` collapses every finite point into voxel `(0, 0, 0)`.
For a safety-sensitive background model these must be rejected explicitly with
`ValueError` by checking finite numeric settings before arithmetic.  Existing
validation tests cover zero and ratio bounds only
([`test_mid360_background.py`](../../test_mid360_background.py):75-85).

### Minor findings

1. Quantized keys are first represented as `int64` but saved as `int32` with no
   range check ([`mid360_background.py`](../../mid360_background.py):36, 43).
   An extreme but finite coordinate can silently wrap and create a false
   background voxel.  Validate the `int32` range before conversion.
2. `unpack_raw_sequence` validates offset shape/order/endpoints but not that
   metadata is a JSON-safe list with exactly one entry per reconstructed frame
   ([`ros1_background_capture.py`](../../ros1_background_capture.py):47-58).
   A malformed/corrupt archive can therefore return mismatched frame and
   metadata counts.  Validate this at unpack/load time and add a malformed
   archive test.

## Review boundary

This review does not claim live TCPROS compatibility or a successful
300-message capture.  Those remain intentionally unexecuted under the task's
read-only/no-live-capture boundary.

## Fix round 1 of 5 — scoped re-review

Scope: read-only re-review of the updated production files, tests, and appended
implementation report.  No TCPROS/XML-RPC request, device connection, live
capture, or duplicate execution of the implementer's test commands was made.

### Updated verdicts

- **Spec compliance: ✅ (functional readiness; historical TDD-evidence caveat)**
- **Code quality: Approved**

**Prior code findings addressed: 4.  Prior code findings open: 0.  New
Critical/Important/Minor findings: 0/0/0.**

### Verification of prior findings

1. **Non-finite settings — addressed.**  The builder normalizes settings once
   and rejects non-finite voxel size, range, and ratio before quantization
   ([`mid360_background.py`](../../mid360_background.py):19-32).  The added
   test covers NaN/Inf values and requires `ValueError`
   ([`test_mid360_background.py`](../../test_mid360_background.py):87-103).
   This removes the former NaN cast and `inf`-collapse paths.
2. **`int32` voxel-key overflow — addressed.**  Quantized coordinates are
   range-checked against `np.iinfo(np.int32)` before their `int32` conversion
   ([`mid360_background.py`](../../mid360_background.py):44-48), with an
   explicit extreme-coordinate regression case
   ([`test_mid360_background.py`](../../test_mid360_background.py):100-103).
3. **Metadata/frame-count integrity — addressed.**  Unpacking now requires a
   JSON-safe list whose length equals `len(offsets) - 1`; malformed archive
   decode/load failures are translated to `ValueError`
   ([`ros1_background_capture.py`](../../ros1_background_capture.py):79-124).
   The added test covers non-list, mismatched, non-JSON-safe and malformed-NPZ
   metadata cases ([`test_ros1_background_capture.py`](../../test_ros1_background_capture.py):54-75).
4. **Deterministic, realistic 300-frame memory boundary and summary —
   addressed.**  `preflight_capture_memory` calculates the three-buffer peak,
   rejects values above a fixed 512 MiB cap, is called before any XML-RPC/topic
   action and again after observing a denser frame, and publishes raw/estimated
   byte totals in the JSON summary
   ([`ros1_background_capture.py`](../../ros1_background_capture.py):25-55,
   127-185).  The test proves the required `300 × 20,000 × 26` structured-byte
   layout is allowed and the excess case is rejected without allocating the
   point arrays ([`test_ros1_background_capture.py`](../../test_ros1_background_capture.py):77-88).
   The report records the calculation and correctly keeps this as a deterministic
   capacity gate, not an assertion about host process RSS
   ([`task-report.md`](task-report.md):118-123).

### Historical TDD evidence

The original combined RED command remains a collection-time failure and did
not separately load the original raw-sequence test
([`task-report.md`](task-report.md):19-27).  That is a permanent historical
process-evidence limitation, not a current functional defect.  The report
neither rewrites nor fabricates it; it records targeted RED/GREEN evidence for
the newly introduced fix-round behaviours
([`task-report.md`](task-report.md):72-96).  Per the scoped re-review request,
this caveat does not block the current implementation's functional readiness.

### Remaining boundary

Approval covers the static implementation and its documented offline test
evidence only.  The required production capture remains appropriately subject
to separate physical-scene confirmation and an authorized read-only live run.
