# Viewer metadata resolver bugfix report

## Scope

- Updated `work/mid360_matplotlib_viewer.py` only for the production fix.
- Updated `work/test_mid360_matplotlib_viewer.py` with resolver regression tests.
- No NPZ/output artifacts were opened or modified, and no device connection or viewer integration run was performed.

## Root cause

The viewer title accessed `metadata['frame_id']` directly. Flat snapshot metadata has that top-level key, but derived foreground metadata stores the original frame ID under `source_metadata['frame_id']`, so the foreground viewer path raised `KeyError: 'frame_id'`.

## TDD evidence

### RED

Added four tests covering flat metadata, derived `source_metadata`, missing metadata, and empty/non-string-valid values. Before the implementation existed, the targeted command:

```text
python -m unittest work.test_mid360_matplotlib_viewer -v
```

ran 6 tests with 4 errors. Each new test failed with the expected missing-API error:

```text
AttributeError: module 'mid360_viewer' has no attribute 'resolve_frame_id'
```

The two pre-existing plotting tests passed.

### GREEN

Added the pure `resolve_frame_id(metadata)` helper. It checks a non-empty string at the flat `frame_id` location, then at nested `source_metadata['frame_id']`, and returns `unknown` when neither is valid. The title now uses this resolver.

Targeted verification:

```text
python -m unittest work.test_mid360_matplotlib_viewer -v
```

Result: 6 tests passed (`OK`).

Syntax verification:

```text
python -m py_compile work/mid360_matplotlib_viewer.py
```

Result: exit code 0.

Full verification:

```text
python -m unittest discover -s work -p "test_*.py" -v
```

Result: 32 tests passed (`OK`), exit code 0.

## Change boundary

The CLI arguments, point filtering/color preparation, plotting, saving, and display behavior were preserved. Integration verification against real snapshots remains with the controller as requested.

## Review follow-up: test coverage only

Added exactly two regression cases requested by `task-review.md`:

- Distinct valid flat and nested frame IDs resolve to the flat ID.
- Non-string flat and nested frame IDs resolve to `unknown`.

No production source was changed in this follow-up. These are characterization tests for behavior already present in the resolver, so they passed immediately; there was no honest RED phase to report for them.

Follow-up verification:

```text
python -m unittest work.test_mid360_matplotlib_viewer -v
```

Result: 8 tests passed (`OK`), exit code 0.

```text
python -m unittest discover -s work -p "test_*.py" -v
```

Result: 34 tests passed (`OK`), exit code 0.

```text
python -m py_compile work/mid360_matplotlib_viewer.py
```

Result: exit code 0.
