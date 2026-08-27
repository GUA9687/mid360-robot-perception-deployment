# Review: viewer derived-metadata bugfix

## Review boundary

Read-only review of the current files named by `review-package.md`:

- `work/sdd/viewer_metadata_fix/task-brief.md`
- `work/sdd/viewer_metadata_fix/task-report.md`
- `work/mid360_matplotlib_viewer.py`
- `work/test_mid360_matplotlib_viewer.py`

No real NPZ or output artifact was opened.  No production or test source was modified.  This review also did not re-run the test suite or compilation because the requested read-only review must not create/import-cache artifacts; the implementation's historical command results in `task-report.md` are reported evidence, not independently re-executed evidence.

## Spec compliance — PASS WITH IMPORTANT TEST-COVERAGE FINDINGS

The current implementation satisfies the required production behavior:

- A small pure resolver exists (`resolve_frame_id`) and `main` uses it to build the title (production lines 9-21 and 81-83), satisfying brief line 19.
- A valid top-level string is selected before nested `source_metadata` (lines 11-19), providing flat-over-nested precedence and satisfying brief lines 20-21.
- Whitespace-only strings and non-string *field values* do not qualify; if both locations are invalid the function returns `"unknown"` (lines 12, 16-21), satisfying brief line 22 for dictionary metadata.
- Argument definitions and `prepare_plot_arrays`/plotting behavior remain unchanged in the reviewed current source (lines 24-108), consistent with brief line 23.  In particular, intensity still takes `filtered["intensity"]` after the finite-point filter (lines 29-37).

### Important findings

1. **[Important] Flat/nested precedence is implemented but not regression-tested.**  The tests prove a valid flat value alone (test lines 56-62) and a valid nested value alone (lines 64-72), but never pass both locations with distinct valid values.  They therefore would not detect a later change that incorrectly prefers nested metadata.  Add one case such as `{"frame_id": "flat", "source_metadata": {"frame_id": "nested"}}` and assert `"flat"`.

2. **[Important] Non-string fallback has no regression test, despite being claimed in the task report.**  The report says the fourth test covers "empty/non-string-valid values", but the actual test only supplies empty/whitespace strings (test lines 79-87).  The implementation currently handles non-string candidate values correctly through `isinstance(..., str)`, but that behavior has no test.  Add values such as `{"frame_id": 1, "source_metadata": {"frame_id": None}}` and assert `"unknown"`.  This is also the only way to substantiate the report's non-string test claim.

## Code quality — PASS

No Critical, Important, or Minor code-quality finding in the reviewed source.

- The resolver is cohesive, side-effect-free, plainly named, and contains only the two metadata paths required by the brief.
- The validity predicate is explicit and avoids accepting empty or whitespace-only display identifiers.
- The use-site changes only the title's frame-ID lookup; it does not alter CLI parsing, point filtering, color selection, rendering, saving, or display control.
- No repository coding-standard file was provided or present in the review package.  Under the baseline code-smell check, the focused helper introduces no material duplicated code, unnecessary abstraction, message chain, or other reportable smell.

## Counts and verdict

| Axis | Verdict | Critical | Important | Minor |
| --- | --- | ---: | ---: | ---: |
| Spec compliance | Pass with test-coverage findings | 0 | 2 | 0 |
| Code quality | Pass | 0 | 0 | 0 |

**Overall:** no production blocker found.  Address the two regression-test gaps before treating the review package's verification narrative as complete.

## Fix round 1/5 re-review

### Scope and method

Read-only review of the updated `task-report.md` and
`test_mid360_matplotlib_viewer.py`.  No real NPZ/output artifact or device was
accessed.  The production source was not re-read because this round was scoped
to test/report follow-up and the report explicitly states that production source
did not change; its stored historical verification results were not re-run.

### Prior finding disposition

1. **Addressed — flat-versus-nested precedence.**  The new
   `test_prefers_valid_flat_frame_id_over_valid_nested_frame_id` supplies two
   distinct valid IDs and asserts `flat_frame` (updated test lines 74-85).
   That directly protects the required top-level-precedence rule.

2. **Addressed — non-string fallback.**  The new
   `test_uses_unknown_for_non_string_frame_ids` supplies an integer at the flat
   path and `None` at the nested path, then asserts `unknown` (updated test
   lines 102-111).  The report's earlier over-broad coverage statement is now
   supported by the actual test suite.

The follow-up report accurately limits the change to two characterization
tests, notes that no honest RED phase applies to behavior already present, and
records the targeted, full-suite, and syntax commands.  Those command results
remain report-provided evidence rather than independently re-executed evidence
in this read-only re-review.

### Fix-round verdict and counts

| Axis | Verdict | Addressed | Open | New |
| --- | --- | ---: | ---: | ---: |
| Spec compliance | Pass | 2 | 0 | 0 |
| Code quality | Pass | 0 | 0 | 0 |

**Fix round 1/5 verdict:** both prior Important findings are addressed; no
open or new finding was identified in the scoped re-review.
