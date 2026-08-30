# Public Deployment Step 6: Multi-View Robot Samples

## Live Command

```powershell
python work\mid360_deploy.py capture-robot-samples --site my_site `
  --point qr13 --point qr12 --point qr21 --point qr18
```

The point IDs come from the accepted Step 5 coverage report. For each point the command requests eight relative views at 45 degree intervals. It prints the desired absolute robot yaw, asks the operator to enter the measured yaw, captures 60 stationary frames and saves the raw sequence.

## Replay Command

```powershell
python work\mid360_deploy.py capture-robot-samples --site my_site `
  --replay-manifest path\robot_samples_manifest.json
```

Replay reads all sequence paths, point IDs and measured yaw values from the manifest and never connects to ROS.

## Extraction and Features

- reuse the accepted background, ground transform, map transform and GRID candidate provider;
- select the candidate nearest the expected coverage point within 0.60 m;
- require at least 57 candidate frames out of 60;
- compute robust extent XYZ, center Z, log point count, XY covariance eigenvalues and ratio, 10 cm voxel count and point density;
- index templates by `view_angle = robot_yaw - bearing(lidar -> robot)` and NEAR/MID/FAR distance;
- reserve view bins 2 and 6 at every point as holdout windows;
- store median and MAD per template feature; do not update templates online.

## Required Matrix

```text
4 accepted coverage points
8 relative view bins per point
60 frames per window
32 windows total
```

Incomplete matrices produce a report but must not produce a production-ready model.

## Outputs

```text
robot_samples/<window_id>.npz
robot_samples_manifest.json
robot_identity_model.json
tracking_config.json
robot_samples_report.json
robot_samples_preview.png
```

## Acceptance

- angle wrapping, view bins, distance bins and robust features have pure tests;
- live/replay use the same extraction and model builder;
- replay performs no ROS discovery or capture;
- a complete synthetic 32-window matrix produces `production_ready=true`;
- missing windows, sparse candidate frames and invalid yaw do not produce a production-ready model;
- full project tests and syntax checks pass.

