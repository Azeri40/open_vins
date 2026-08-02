# Phase 4 — Pose-Only Equation-to-Code Design

## 1. Scope

Initial implementation changes only the measurement model.

Held constant:
- feature tracking;
- feature lifecycle and selected feature set;
- update cadence;
- propagation;
- clone augmentation and marginalization;
- state vector;
- EKF update implementation.

## 2. Equation map

| Paper equation | Quantity | Frames | Dimensions | Code symbol | Estimate used for residual | Estimate used for Jacobian |
|---|---|---|---|---|---|---|
| | Base bearing 1 | | | Feature::uvs_norm | | |
| | Base bearing 2 | | | Feature::uvs_norm | | |
| | Depth expression | | | PoseOnlyGeometry | | |
| | PO residual | | | PoseOnlyGeometry | | |
| | Clone-pose Jacobian | | | PoseOnlyGeometry | | |
| | Residual covariance | | | UpdaterPOMSCKF | | |

## 3. Coordinate conventions

Document explicitly:
- JPL quaternion convention;
- global-to-IMU rotation direction;
- IMU-to-camera extrinsics;
- clone pose definition;
- normalized bearing definition;
- residual sign: measured minus predicted or predicted minus measured.

## 4. Base-view selection

Initial paper-faithful strategy:
- maximum-parallax pair.

Later ablations:
- earliest valid pair;
- same-time stereo pair;
- information-based pair, if fully derived.

Required guards:
- distinct observations;
- sufficient parallax/baseline;
- finite depth;
- nonzero denominators;
- valid camera models.

## 5. Informative residual rows

Determine from the derivation:
- whether the two base observations produce identically zero rows;
- whether they should be omitted;
- residual dimension per feature;
- chi-square degrees of freedom after row removal/compression.

## 6. Noise model

Do not assume R = sigma_pix^2 I until derived.

Evaluate:
1. normalized-plane residual with covariance propagated from pixel noise;
2. contribution of both noisy base bearings;
3. correlation between residual rows sharing the same base observations;
4. optional pixel-domain residual through distortion Jacobians.

## 7. FEJ policy

Specify separately:
- estimate used to evaluate the nonlinear residual;
- estimate used for each pose Jacobian;
- treatment when StateOptions::do_fej is true.

## 8. Update cadence

Initial implementation:
- reuse featsup_MSCKF and the existing lost/marginalized/max-track cadence.

Later ablation:
- immediate features_containing(timestamp) updates.

A feature must not enter both updaters during one timestep.

## 9. State invariance

Evidence required:
- no new ov_type;
- no new state block;
- same state ordering;
- same covariance dimension at matched clone/SLAM-state counts;
- original path unchanged when use_pose_only=false.

## 10. Numerical validation gates

Before dataset evaluation:
- synthetic residual-zero test;
- analytical versus finite-difference Jacobian test;
- global-frame invariance test;
- degenerate-baseline rejection test;
- finite-value assertions;
- state-dimension equality test;
- conventional-path regression test.
