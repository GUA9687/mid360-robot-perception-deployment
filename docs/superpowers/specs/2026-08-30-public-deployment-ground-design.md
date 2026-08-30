# Public Deployment Step 3: Ground Calibration Design

## Command

```powershell
python work\mid360_deploy.py calibrate-ground --site my_site
```

## Inputs

```text
outputs/sites/<site>/empty_sequence.npz
outputs/sites/<site>/background.npz
```

## Algorithm

1. Convert stable voxel keys to native-lidar XYZ centers;
2. Run deterministic seeded RANSAC on voxel centers;
3. Orient candidate normals so the lidar origin has positive signed height;
4. Select the plane with the largest one-sided inlier support;
5. Extract nearby valid raw points from all empty-scene frames;
6. Refine four times with covariance SVD/eigendecomposition;
7. Define Z as the refined upward normal, X as native +X projected onto the plane, and Y as Z cross X;
8. Compute the closest ground origin to the lidar origin and the rigid transform;
9. Validate height, residuals, determinant and orthogonality;
10. Write transform, report and preview through a staging directory, then update site.json.

Defaults:

```text
RANSAC seed: 20260830
RANSAC iterations: 4000
background inlier threshold: 0.08 m
raw refinement thresholds: 0.08, 0.06, 0.05, 0.05 m
PASS median error: <= 0.01 m
PASS P95 error: <= 0.03 m
```

## Outputs

```text
ground_transform.json
ground_report.json
ground_preview.png
```

The transform must retain the current runtime keys:

```text
ground_origin_in_lidar
rotation_world_from_lidar_rows
```

## Failures

```text
BACKGROUND_NOT_FOUND
GROUND_PLANE_NOT_FOUND
GROUND_HEIGHT_INVALID
GROUND_FIT_POOR
GROUND_TRANSFORM_INVALID
GROUND_WRITE_FAILED
```

Failures must not replace an existing accepted transform.

## Acceptance

- Synthetic tilted-floor tests recover normal, height and Z=0;
- Wall/outlier points do not displace the selected floor;
- Existing mount-v2 300-frame empty data produces a transform close to the current accepted transform and passes residual gates;
- Existing runtime loader accepts the new transform;
- Full project tests pass.
