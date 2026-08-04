# Pose-only Feature/State bridge milestone

This milestone maps real OpenVINS objects into the already validated
pose-only feature builder.

## Reads

- `Feature::uvs`
- `Feature::uvs_norm`
- `Feature::timestamps`
- `State::_clones_IMU`
- `State::_calib_IMUtoCAM`
- `State::_cam_intrinsics_cameras`
- `StateOptions::do_fej`

## Produces

- `PoseOnlyFeatureMeasurement`
- `x_order` matching the six-column clone blocks in `H_clones`

## Explicitly not implemented yet

- chi-square gating;
- measurement compression;
- `StateHelper::EKFUpdate`;
- feature deletion;
- `UpdaterMSCKF` routing;
- online camera extrinsic or intrinsic calibration.

The bridge rejects camera calibration modes rather than silently omitting
their Jacobian columns.

## Test coverage

- actual `Feature` and `State` objects;
- same-timestamp stereo observation preservation;
- one clone block shared by same-timestamp stereo cameras;
- current pose for residuals;
- FEJ pose for Jacobians;
- non-FEJ fallback to current pose;
- exact `x_order` and Jacobian-column agreement;
- missing clone, invalid camera, mismatched arrays, and calibration-mode
  rejection;
- state and feature invariance.

Do not register the bridge source in CMake or commit it until the
standalone test passes.
