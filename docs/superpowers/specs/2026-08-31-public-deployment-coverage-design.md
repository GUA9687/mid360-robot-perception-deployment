# Public Deployment Step 5: Robot Coverage Verification Design

## Commands

Live capture:

```powershell
python work\mid360_deploy.py verify-coverage --site my_site `
  --point center 0 0 `
  --point left_front -2 2 `
  --point right_front 2 2 `
  --point left_rear -2 -2 `
  --point right_rear 2 -2
```

Historical replay uses the same analysis path and adds one sequence for every point:

```powershell
python work\mid360_deploy.py verify-coverage --site my_site `
  --point qr13 0 0 --sequence qr13 path\qr13.npz `
  --point qr21 0 1 --sequence qr21 path\qr21.npz `
  --point qr17 -2 -2 --sequence qr17 path\qr17.npz
```

The command accepts either all-live points or one replay sequence for every point. Mixed live/replay input is rejected. At least three unique points are required.

## Analysis

Each live point captures 100 stationary frames. Replay sequences must also contain at least 100 frames; analysis uses the first 100.

For each point:

1. count valid returns in 10 cm voxels over 100 frames;
2. compare each voxel with its maximum count at every other point;
3. retain voxels present in at least 20 frames and ahead by at least 20 frames;
4. choose the largest 26-connected retained component;
5. count raw component returns in every frame;
6. transform the component center through `livox_frame -> mid360_ground -> training_map`.

This intentionally does not use single-frame background subtraction. Existing Mid-360 recordings proved that non-repetitive scanning turns that method into scene-wide false foreground.

## Pass Gates

```text
frames_with_robot >= 95 / 100
points_per_frame_median >= 50
position_error_m <= 0.20
all requested points pass
```

## Outputs

```text
coverage_<id>.npz
coverage_report.json
coverage_preview.png
```

The raw sequence is copied into the site directory for replay input and written directly there for live input. The report contains per-point frame count, detection rate, minimum/P10/median/P90 point counts, measured/expected map position, error, component size and verdict.

## Failures

```text
COVERAGE_POINT_COUNT_LOW
COVERAGE_POINT_ID_DUPLICATE
COVERAGE_INPUT_MIXED
COVERAGE_SEQUENCE_MISSING
COVERAGE_FRAME_COUNT_LOW
COVERAGE_TARGET_NOT_FOUND
COVERAGE_FAILED
```

A failed run must preserve the last accepted `coverage_report.json` and preview.

## Acceptance

- synthetic sequences prove the exact moving component and per-frame statistics;
- deployment tests cover live, replay, invalid/mixed input and no-overwrite behavior;
- the seven existing mount-v2 QR sequences pass through the public replay command;
- full project tests and syntax checks pass.

