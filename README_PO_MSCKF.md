# Pose-Only MSCKF in OpenVINS

Implementation and evaluation of the pose-only (PO) visual measurement model
from **PO-KF** (Wang et al., *A Pose-Only Representation-based Kalman Filter
for Visual Inertial Odometry*, IEEE Internet of Things Journal, 2025) inside
[OpenVINS](https://github.com/rpng/open_vins).

The pose-only update replaces the conventional MSCKF visual update. It
eliminates explicit 3D feature reconstruction and null-space projection while
leaving the OpenVINS state vector unchanged.

## Start here

| Document | Contents |
|---|---|
| [`docs/po_msckf/technical_report.md`](docs/po_msckf/technical_report.md) | Full technical report — analysis, implementation, results, limitations, reproduction |
| [`docs/po_msckf/technical_report.html`](docs/po_msckf/technical_report.html) | Same, print-ready (open in a browser → print to PDF) |
| [`docs/po_msckf/slides.md`](docs/po_msckf/slides.md) | 21-slide summary deck |
| [`docs/po_msckf/slides.html`](docs/po_msckf/slides.html) | Same, self-contained with figures embedded |

## Results at a glance

Five sequences, two datasets, 30 benchmark runs under a matched
configuration. Baseline is MSCKF-only OpenVINS (`max_slam: 0`) — the correct
control for a change to the MSCKF visual update.

| Sequence | Orientation RMSE | Position RMSE |
|---|---|---|
| V1_01_easy | 0.810° → **0.658°** (−18.8%) | 0.055 → **0.033 m** (−40.0%) |
| V1_02_medium | 1.971° → 1.971° (0%) | 0.070 → **0.053 m** (−24.3%) |
| MH_03_medium | 1.414° → **1.299°** (−8.1%) | 0.141 → 0.143 m (+1.7%) |
| outdoor_45_1 \* | 2.548° → **1.305°** (−48.8%) | 0.623 → 0.860 m (+38.0%) |
| outdoor_forward_1 \* | 1.706° → **1.146°** (−32.8%) | 0.661 → 0.705 m (+6.7%) |

\* UZH-FPV ground truth covers 27% and 53% of these flights; those rows
describe the opening seconds only. See report §9.1.

Relative orientation error — the metric PO-KF reports — improves by
**33.6–44.1% at 40 m segments**, growing with segment length.

Runtime is at parity: 6.6–9.1 ms per frame in both arms against a 20 Hz
camera, memory unchanged within 1%.

**This does not reproduce a claim of uniform improvement in both rotation and
position.** The most likely cause is identified in report §8.2: PO-KF's
information-matrix base-frame selection was not implemented, and a
maximum-parallax heuristic is used instead.

## Implementation

Selected at runtime by `use_pose_only` (default `false`); the conventional
path is untouched, so one binary runs both arms.

| Module | Responsibility |
|---|---|
| `ov_msckf/src/update/PoseOnlyGeometry` | Forward geometry, base/target pose Jacobians |
| `ov_msckf/src/update/PoseOnlyPixelModel` | Projection and pixel-space Jacobians |
| `ov_msckf/src/update/PoseOnlyFeatureBuilder` | Base-pair selection, residual and Jacobian assembly |
| `ov_msckf/src/update/PoseOnlyFeatureBridge` | Adapts OpenVINS feature/state objects |
| `ov_msckf/src/update/PoseOnlyNumericalSafety` | Numerical backstops |
| `ov_msckf/src/update/UpdaterPOMSCKF` | Stacking, chi-squared gating, EKF update |

3,011 lines of unit tests in `ov_msckf/tests/test_pose_only_*`.

Verifiable properties:

```bash
# state vector unchanged
git diff po-challenge-baseline..HEAD -- ov_msckf/src/state/     # empty

# no reconstruction, no null-space projection in the PO path
grep -cE 'nullspace|triangulat|p_FinG' ov_msckf/src/update/UpdaterPOMSCKF.cpp   # 0
grep -cE 'nullspace' ov_msckf/src/update/UpdaterMSCKF.cpp                       # 2
```

## Running it

```bash
roslaunch ov_msckf serial.launch config:=euroc_mav dataset:=V1_01_easy \
  bag:=/path/to/V1_01_easy.bag use_pose_only:=true max_slam:=0
```

Parameters added by this work, all no-ops at their defaults:

| Parameter | Default | Effect |
|---|---|---|
| `use_pose_only` | `false` | select the pose-only updater |
| `num_pts` | `0` | override the config feature budget (0 = use config) |
| `max_clones` | `0` | override the config sliding-window size (0 = use config) |
| `po_min_observations` | `0` | minimum track length before a PO update (0 = built-in 3) |

## Tooling

`tools/` holds the benchmark and analysis harness. Every number in the report
is regenerated from raw artifacts by these scripts rather than transcribed.

| Script | Purpose |
|---|---|
| `run_final_benchmark_matrix.sh` | The 30-run benchmark; enforces branch, clean tree and matched config before running |
| `verify_package_final_results.sh` | Verifies artifacts, builds tables, packages the archive |
| `run_parameter_study.sh` | Objective-7 sweeps and the combined configuration |
| `summarize_parameter_study.py` | Sweep tables, divergence detection, recommendation |
| `build_report_tables.py` | Accuracy, RPE, NEES and runtime tables |
| `build_report_figures.sh` | Baseline-vs-PO comparison figures |
| `summarize_benchmark_caveats.py` | Ground-truth coverage and determinism |
| `audit_gpu_usage.sh` | Confirms the benchmark container had no GPU |
| `render_report.py`, `build_slides.py` | Report and deck rendering |

## Development history

Milestone tags, in order:

`po-geometry-jacobians-v1` · `po-pixel-model-v1` · `po-feature-builder-v1` ·
`po-feature-bridge-v1` · `po-updater-v1` · `po-integration-v1` ·
`po-functional-v1` · `po-quality-diagnostics-v1` · `po-numerical-safety-v1/v2` ·
`po-uzh-fpv-pilot-v1` · `po-final-benchmark-config-v1` ·
`po-final-benchmark-results-v1` · `po-benchmark-integrity-v1` ·
`po-parameter-study-v1` · `po-technical-report-v1`

`po-functional-v1` marks the corrected EKF Jacobian sign — the point at which
the updater became functionally correct.

Earlier development notes: [`README_PO_EKF_SIGN_FIX.md`](README_PO_EKF_SIGN_FIX.md),
[`README_PO_QUALITY_DIAGNOSTICS.md`](README_PO_QUALITY_DIAGNOSTICS.md),
[`README_PO_FUNCTIONAL_DIAGNOSTICS.md`](README_PO_FUNCTIONAL_DIAGNOSTICS.md).

## Upstream

Forked from [rpng/open_vins](https://github.com/rpng/open_vins). Upstream
documentation is in [`ReadMe.md`](ReadMe.md); upstream licence is unchanged.
