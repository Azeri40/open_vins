# Pose-only feature-builder milestone

This bundle implements only the pure multi-observation builder.

It intentionally does **not**:
- read `Feature` or `State` directly;
- perform chi-square gating;
- modify the EKF state;
- delete features;
- perform null-space projection;
- perform measurement compression;
- estimate camera calibration.

The next bridge milestone will translate the real OpenVINS
`Feature` and `State` objects into `POFeatureObservation` records and map
`clone_timestamps` to `x_order`.

## Expected tests

- `3 -> 2`, `4 -> 4`, and `7 -> 10` residual rows;
- omission of both base-view rows;
- exact noise-free pixel residual;
- same-timestamp stereo observations remain separate;
- same-timestamp camera terms accumulate into one clone block;
- degenerate and non-finite inputs are rejected.

## Install and test

Extract at the OpenVINS repository root, then run:

```bash
chmod +x ov_msckf/tests/run_pose_only_feature_builder_test.sh

ROOT="$HOME/po_openvins" \
OPENVINS="$HOME/po_openvins/catkin_ws/src/open_vins" \
  ov_msckf/tests/run_pose_only_feature_builder_test.sh
```

Do not register the source in CMake or commit it until the standalone test passes.
