# PO-MSCKF live integration milestone

This milestone connects the validated `UpdaterPOMSCKF` to `VioManager`
behind an opt-in switch.

## Safety property

`use_pose_only` defaults to `false`.

Existing YAML files and launch commands therefore continue to execute the
original `UpdaterMSCKF` path unless pose-only mode is explicitly enabled.

## Routing

```text
use_pose_only = false -> UpdaterMSCKF
use_pose_only = true  -> UpdaterPOMSCKF
```

Only the MSCKF visual update is selected. Propagation, SLAM updates, state
marginalization, feature lifecycle, and the state vector are unchanged.

## Visualization

The conventional updater triangulates `Feature::p_FinG`, so those points are
published for visualization. The pose-only updater deliberately does not
construct a global landmark. In pose-only mode, consumed feature tracks are
deleted normally but are not added to the triangulated MSCKF point cloud.

## Validation order

1. Apply the guarded patch.
2. Run static integration checks.
3. Full OpenVINS build.
4. Run `use_pose_only=false` and require byte-identical V1_01 output.
5. Commit the integration source.
6. Run a separate V1_01 pose-only smoke test with `use_pose_only=true`.
7. Do not claim accuracy until the smoke trajectory is evaluated.
