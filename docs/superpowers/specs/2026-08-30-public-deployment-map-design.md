# Public Deployment Step 4: Training-Map Calibration Design

## Command

```powershell
python work\mid360_deploy.py calibrate-map --site my_site `
  --reference origin 0 0 `
  --reference x_axis 1 0 `
  --reference y_axis 0 1
```

Each reference prompts the user to place one lidar-visible target and press Enter. The command captures 100 frames per point, extracts the largest persistent foreground component, converts its center to `mid360_ground`, and fits a 2D rigid transform.

Replay adds one `--sequence ID NPZ` for every reference. Live and replay first collect all reference sequences, then use cross-position voxel-presence differences to remove shared static scenery before fitting. Partial live/replay mixtures are rejected.

## Outputs

```text
map_reference_<id>.npz
map_reference_samples.json
map_transform.json
map_report.json
map_preview.png
```

## Fit

```text
p_training = R_training_from_ground * p_ground + t_training_from_ground
```

Requirements:

```text
at least 3 unique references
target and measured points non-collinear
100 captured frames per reference
stable target component in at least 60 frames
RMSE <= 0.05 m
max error <= 0.08 m
```

Runtime transform keys:

```text
rotation_training_from_ground_rows
translation_training_from_ground_m
```

## Failures

```text
REFERENCE_COUNT_LOW
REFERENCE_ID_DUPLICATE
REFERENCE_POINTS_COLLINEAR
CALIBRATION_TARGET_NOT_FOUND
MAP_INPUT_MIXED
MAP_SEQUENCE_MISSING
MAP_FRAME_COUNT_LOW
MAP_CALIBRATION_POOR
MAP_TRANSFORM_INVALID
```

Failures must not replace an existing accepted map transform.

## Acceptance

- Synthetic known-transform tests recover rotation/translation and reject collinear data;
- Persistent foreground extraction rejects empty and ambiguous captures;
- Interactive deployment tests produce all outputs and runtime-loader compatible JSON;
- Existing mount-v2 reference data reproduces the current engineering transform metrics;
- Full project tests pass.
