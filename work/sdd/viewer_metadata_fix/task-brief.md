# Bugfix brief: viewer must accept derived foreground metadata

## Root cause evidence

- `work/mid360_matplotlib_viewer.py` reads `metadata['frame_id']` directly.
- Original snapshot NPZ metadata is flat and contains top-level `frame_id`.
- Foreground NPZ metadata intentionally contains `source_metadata` with the original `frame_id`, plus `summary`, `background_path`, and `margin_voxels`.
- Running the viewer on `mid360_robot_foreground_margin1.npz` consistently raises `KeyError: 'frame_id'` at the title construction.

## Scope

- Modify only `work/mid360_matplotlib_viewer.py` and `work/test_mid360_matplotlib_viewer.py`.
- Write full evidence to `work/sdd/viewer_metadata_fix/task-report.md`.
- Do not edit real NPZ/output artifacts, connect devices, or run the viewer against real files; controller will perform integration verification.
- Use apply_patch and strict RED→GREEN TDD.

## Required behavior

- Add a small pure resolver used by `main` to obtain the display frame ID.
- Flat metadata `{'frame_id':'livox_frame'}` resolves to `livox_frame`.
- Derived metadata `{'source_metadata':{'frame_id':'livox_frame'}}` resolves to `livox_frame`.
- If neither location contains a non-empty string frame ID, return `unknown` instead of crashing.
- Preserve all existing viewer behavior and CLI arguments.

## Tests and verification

- Add tests for flat, nested and missing/empty metadata; run and observe RED before implementation.
- Run targeted viewer tests GREEN.
- Run full `python -m unittest discover -s work -p "test_*.py" -v`.
- Run `python -m py_compile work/mid360_matplotlib_viewer.py`.
