# Pose-only updater milestone

This milestone implements the first complete pose-only EKF update class
without routing live OpenVINS execution through it.

## Pipeline

```text
Feature track
  -> PoseOnlyFeatureBridge
  -> direct pose-only residual and clone Jacobian
  -> chi-square gating using residual.rows() degrees of freedom
  -> global state-column assembly
  -> UpdaterHelper::measurement_compress_inplace
  -> StateHelper::EKFUpdate
```

## Removed from the measurement path

- explicit 3D feature triangulation;
- feature-position Jacobian;
- landmark null-space projection.

## Preserved

- original OpenVINS state vector;
- conventional lost/marginalized/max-track feature lifecycle;
- pixel-domain isotropic noise model `sigma_pix^2 I`;
- existing measurement compression;
- existing EKF update implementation;
- current-state residual and FEJ Jacobian policy.

## Statistics

The updater exposes:

- features input and retained after cleaning;
- too-short tracks;
- bridge/build rejection;
- numerical rejection;
- chi-square rejection;
- accepted tracks;
- raw and compressed residual rows;
- active state columns;
- whether an EKF update was applied.

## Deliberately not implemented yet

- VioManager routing;
- `use_pose_only` configuration switch;
- immediate feature-update cadence;
- correlated base-bearing noise;
- online camera extrinsic/intrinsic calibration Jacobians;
- final dataset evaluation.

Do not register this updater in CMake or commit it until the standalone
test passes.
