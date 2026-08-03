# Phase 1 — Pose-Only Mathematical Derivation

## 1. Source papers

Primary:
- PO-MSCKF

Supplementary:
- PO-KF

All equation numbers below must be verified directly against the PDFs.

## 2. OpenVINS coordinate conventions

| Quantity | Meaning | Frame direction | Dimension | OpenVINS symbol |
|---|---|---|---|---|
| Normalized bearing | | | 2 or 3 | Feature::uvs_norm |
| Clone rotation | | | 3x3 | |
| Clone position | | | 3x1 | |
| IMU-camera extrinsic | | | | |
| Relative camera pose | | | | |

## 3. Observation indexing

Each observation is identified by:

- timestamp
- camera ID
- normalized bearing

Define:

- first base observation
- second base observation
- target observation

## 4. Bearing-to-depth derivation

Derive the depth/scale relation from two base views.

For every expression record:

- source equation
- coordinate frame
- vector or matrix dimension
- denominator
- degeneracy condition
- sign convention

## 5. Pose-only residual

Define explicitly:

- measured quantity
- predicted quantity
- residual sign
- residual domain: normalized plane or pixels
- residual dimension per non-base observation
- whether base-view residuals are omitted

## 6. Jacobian chain

For each involved pose:

| Factor | Expression | Dimension |
|---|---|---|
| Residual wrt predicted normalized point | | |
| Predicted point wrt depth vector | | |
| Depth vector wrt base pose 1 | | |
| Depth vector wrt base pose 2 | | |
| Predicted point wrt target pose | | |
| Final state Jacobian | | |

## 7. Noise and innovation covariance

Derive or define:

- target-observation noise
- first base-bearing noise
- second base-bearing noise
- correlations between residual rows sharing the same bases
- normalized-plane covariance
- optional pixel-domain covariance
- final R matrix

## 8. Informative dimension and gating

Determine:

- number of raw observations
- number of base observations
- number of informative residual rows
- residual rank
- chi-square degrees of freedom
- effect of measurement compression

## 9. FEJ policy

Document separately:

- estimate used for nonlinear residual
- estimate used for each Jacobian
- treatment of current versus FEJ clone poses
- treatment of camera extrinsics

## 10. Base-view selection

Strategies:

- maximum parallax
- earliest valid pair
- same-time stereo pair
- information-based strategy, if derived

For each strategy define:

- score
- minimum geometry threshold
- fallback
- computational complexity

## 11. Update cadence

Initial controlled implementation:

- reuse the conventional MSCKF feature set
- reuse lost/marginalized/max-track update timing

Later ablation:

- immediate features_containing(timestamp) updates

## 12. Numerical guards

Define thresholds for:

- small parallax
- small baseline
- denominator near zero
- invalid depth
- negative depth
- NaN or Inf
- poorly conditioned Jacobian

## 13. Tests required before updater integration

- zero residual on perfect synthetic geometry
- analytical versus finite-difference Jacobians
- global-frame invariance
- degenerate-geometry rejection
- state-dimension equality
- conventional-path regression
