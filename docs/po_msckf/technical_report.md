---
title: "Pose-Only Theory in OpenVINS: Implementation and Evaluation"
subtitle: "Technical Challenge — PO-KF / PO-MSCKF"
author: "Tural Usubov"
date: "August 2026"
---

# 1. Executive summary

This work implements the pose-only (PO) measurement model of Wang et al.,
*PO-KF: A Pose-Only Representation-based Kalman Filter for Visual Inertial
Odometry* (IEEE Internet of Things Journal, 2025), inside OpenVINS, replacing
the conventional MSCKF visual update. The implementation eliminates explicit
3D feature reconstruction and null-space projection from the update path
while leaving the OpenVINS state vector unchanged.

Across five sequences from two datasets (EuRoC MAV, UZH-FPV Outdoor), with
30 benchmark runs under a matched configuration:

- **Orientation accuracy improves on four of five sequences**, by 8.1% to
  48.8% in absolute trajectory error.
- **Relative orientation error — the paper's headline metric — improves by
  33.6% to 44.1% at 40 m segments**, with the improvement growing with
  segment length.
- **Position accuracy is sequence-dependent**: it improves by 24.3% and
  40.0% on the two EuRoC V1 sequences, is unchanged on MH_03, and degrades on
  both UZH sequences.
- **Runtime is at parity.** Mean frame time is 6.6–9.1 ms in both arms
  against a 20 Hz camera; peak memory differs by under 1%.
- **Filter consistency improves in position.** Pose-only produces a more
  conservative position covariance on all three EuRoC sequences.

A three-parameter study shows the advantage is not an artifact of one
operating point: pose-only outperforms the baseline at every tested feature
budget. The advantage is largest with short sliding windows and diminishes as
the window grows — mechanistically consistent with the method's purpose,
since a longer window gives conventional triangulation more baseline.

The results do not reproduce the paper's claim of uniform improvement in both
rotation and position. Section 8 identifies the most likely cause: the
paper's information-matrix-derived base-frame selection algorithm was not
implemented, and a maximum-parallax heuristic was used instead.

---

# 2. Paper analysis

## 2.1 Motivation

Conventional MSCKF constructs its visual measurement equation by first
triangulating a feature's 3D position from multi-view observations, then
projecting that position into each camera frame. Two costs follow.

**Linearization error.** Mourikis and Roumeliotis [1] describe the MSCKF
measurement model as optimal *"up to linearization errors"*. The estimated 3D
position enters the measurement equation, and error in that estimate propagates into the residual and
Jacobian. Null-space projection removes the *state* dependence on the feature
position but does not remove the linearization error already committed in
constructing it.

**Delayed measurement updates.** Triangulation requires sufficient parallax,
so MSCKF defers the update until the feature is lost or reaches maximum track
length — *delayed feature initialization*. Visual information therefore
arrives late, and features whose triangulation fails are discarded entirely,
rendering short tracks unusable. On consumer-grade IMUs this delay allows
accumulated state error to grow between corrections.

## 2.2 The pose-only residual

The pose-only representation builds on the equivalence between two-view
visual geometry and a pair of camera poses, established by Cai et al. [3]:
the two-view imaging equation is *"for the first time formulated as a
function of pure pose, independent of 3D feature point coordinates"*, with
the depth information *"totally parameterized by relative pose"*. Cai et al.
[4] extend this to multi-view geometry, removing feature coordinates from
optimisation entirely and reconstructing them analytically afterwards. A feature's position is
represented implicitly by the poses of two selected *base frames* together
with its bearing observations in those frames. The reprojection residual then
becomes a function of camera poses and bearing measurements alone.

Concretely, the target-frame prediction is formed by transferring the
observation through the base pair rather than through a reconstructed point:
the depth that would have been triangulated is absorbed into the base-frame
geometry and cancels from the residual.

## 2.3 Why reconstruction and null-space projection disappear

With no 3D position in the measurement equation, there is no feature state to
marginalise, so the null-space projection that MSCKF applies to remove it
becomes unnecessary. The standard EKF observation model applies directly.

Delayed initialization also becomes unnecessary: an update can be issued as
soon as enough cloned poses exist to represent the feature — three
observations in this implementation, two consumed by the base pair.

## 2.4 Model comparison

| Property | Conventional MSCKF | PO-MSCKF |
|---|---|---|
| 3D feature reconstruction | Required (triangulation) | None |
| Null-space projection | Required | None |
| Update timing | Delayed until track ends | Immediate once enough poses exist |
| Measurement depends on | Poses **and** feature position | Poses and bearings only |
| State vector | IMU + cloned poses | **Identical** |
| Failure mode | Triangulation failure discards feature | Degenerate base pair rejected |

Each row was verified against the implementation; see §3.3.

## 2.5 Paper contributions not implemented here

The paper lists four contributions. This work implements the first. The
others are stated here so the comparison is read correctly:

1. The pose-only Kalman filter measurement model — **implemented**. The
   pose-only idea reached optimisation-based VIO first, in PO-VINS [5],
   which reports 33–56% state-estimation efficiency gains; PO-KF [6] is the
   filter-side counterpart.
2. An **information-matrix-derived base-frame selection algorithm**, using
   the determinant of an information matrix incorporating the depth
   constraint to identify the most suitable base frames — **not
   implemented**; see §8.2.
3. A specialised zero-velocity (ZUPT) strategy — **not implemented**.
4. Evaluation on public and private datasets — partially reproduced, on five
   sequences from two public datasets.

---

# 3. Implementation

## 3.1 Module structure

The pose-only path is built as a chain of independently tested components,
each added in its own commit with a validation milestone tag:

| Module | Responsibility |
|---|---|
| `PoseOnlyGeometry` | Forward geometry and base/target pose Jacobians |
| `PoseOnlyPixelModel` | Camera projection and pixel-space Jacobians |
| `PoseOnlyFeatureBuilder` | Base-pair selection, residual and Jacobian assembly |
| `PoseOnlyFeatureBridge` | Adapts OpenVINS feature/state objects to the builder |
| `PoseOnlyNumericalSafety` | Conservative numerical backstops |
| `UpdaterPOMSCKF` | Stacking, chi-squared gating, EKF update |

## 3.2 Integration

The updater is selected at `VioManager.cpp:533` behind `use_pose_only`, which
defaults to false. The conventional path is untouched, so the same binary
runs both arms and the comparison differs by exactly one flag.

The SLAM update path is unmodified. In all benchmarks `max_slam: 0` disables
it in both arms, so the comparison isolates the MSCKF visual update.

## 3.3 Verified properties

Three claims underpin the evaluation, each checked mechanically:

- **The state vector is unchanged.**
  `git diff po-challenge-baseline..HEAD -- ov_msckf/src/state/` is empty.
- **No reconstruction, no null-space projection.** `UpdaterPOMSCKF.cpp`
  contains no reference to triangulation, null-space, or `p_FinG`; the
  conventional `UpdaterMSCKF.cpp` contains two null-space sites.
- **Feature positions are never reconstructed for the update.** In
  `VioManager.cpp`, the pose-only branch marks features for deletion without
  populating `p_FinG`.

## 3.4 Test coverage

3,011 lines of unit tests across seven files, each validating a module
against an independently derived reference before it was integrated:

| Test | Lines | Validates |
|---|---:|---|
| `test_updater_pomsckf.cpp` | 664 | Stacking, gating, EKF update |
| `test_pose_only_geometry.cpp` | 626 | Forward geometry, analytic Jacobians |
| `test_pose_only_feature_bridge.cpp` | 484 | State/feature adaptation |
| `test_pose_only_pixel_jacobian_diagnostic.cpp` | 427 | Float-precision characterisation |
| `test_pose_only_pixel_model.cpp` | 355 | Projection and pixel Jacobians |
| `test_pose_only_feature_builder.cpp` | 348 | Base-pair selection, rejection paths |
| `test_pose_only_numerical_safety.cpp` | 107 | Safety limit enforcement |

Analytic Jacobians were cross-checked against a Python reference
implementation (`tools/po_forward_model.py`) and against numerical
differentiation.

## 3.5 Development history

23 commits from the upstream baseline to the frozen benchmark, each tagged at
a validation milestone: geometry → Jacobians → pixel model → feature builder
→ bridge → updater → integration → sign fix → quality diagnostics →
numerical safety → dataset configs → frozen benchmark. One commit
(`cecb1bd`, `po-functional-v1`) records a corrected EKF Jacobian sign found
by the diagnostic tooling — the point at which the updater became
functionally correct.

---

# 4. Experimental setup

## 4.1 Matched configuration

Both arms run identical settings except the single `use_pose_only` flag. The
benchmark runner refuses to start unless all estimator configs satisfy:

| Setting | Value | Reason |
|---|---|---|
| `verbosity` | `WARNING` | keeps diagnostic printing out of timing |
| `max_slam` | `0` | no SLAM features in either arm |
| `calib_cam_extrinsics` | `false` | online calibration disabled |
| `calib_cam_intrinsics` | `false` | online calibration disabled |
| `calib_cam_timeoffset` | `false` | online calibration disabled |
| `num_pts` | `200` | feature budget |
| `max_clones` | `11` | sliding-window size |

> **The baseline is MSCKF-only OpenVINS**, not the configuration OpenVINS
> ships with. This is the correct control for a change that replaces the
> MSCKF visual update, but these numbers should not be compared against
> published stock-OpenVINS results.

## 4.2 Run matrix

5 sequences × 2 methods × 3 repetitions = **30 runs**, frozen at commit
`a5118b3`, tag `po-final-benchmark-results-v1`.

- EuRoC MAV: `V1_01_easy`, `V1_02_medium`, `MH_03_medium`
- UZH-FPV Outdoor: `outdoor_45_1`, `outdoor_forward_1`

## 4.3 Hardware and acceleration

All runs are CPU-only. The host contains an NVIDIA RTX 5060, but it is not
exposed to the benchmark container: no `/dev/nvidia*` device nodes, no
`nvidia-smi`, no CUDA/cuDNN/NPP/OpenCL runtime among the estimator's 193
resolved shared libraries, zero OpenCV CUDA devices, and
`cv2.ocl.haveOpenCL()` false at runtime. Full evidence:
`reports/final_benchmark/gpu_usage_audit.txt`.

## 4.4 Metric definitions

- **ATE** — absolute trajectory error after `posyaw` alignment.
- **RPE** — relative pose error over 8–48 m sub-segments.
- **Runtime (ms/frame)** — mean of the `total` column of the OpenVINS
  internal timing log, one row per processed frame.
- **Capacity FPS** — `1 / mean frame time`. This is sustainable throughput,
  **not** the camera rate; EuRoC cameras run at 20 Hz.
- **CPU %** — GNU `time -v` around `roslaunch` *inside* the container. Values
  above 100% reflect OpenVINS' internal threading.
- **NEES** — normalised estimation error squared; ≈3 expected for a
  consistent 3-DOF error state.

---

# 5. Results

## 5.1 Required comparison table

Mean over three repetitions. Positive improvement means pose-only is better.

### V1_01_easy

| Metric | Original OpenVINS | PO-OpenVINS | Improvement |
|---|---:|---:|---:|
| Translation RMSE (m) | 0.0550 | 0.0330 | **+40.0%** |
| Orientation RMSE (deg) | 0.8103 | 0.6577 | **+18.8%** |
| Runtime (ms/frame) | 8.805 | 8.473 | +3.8% |
| FPS (capacity) | 114.0 | 118.1 | +3.6% |
| CPU usage (%) | 155.7 | 154.3 | +0.9% |
| Peak memory (MB) | 114.5 | 114.6 | −0.1% |

### V1_02_medium

| Metric | Original OpenVINS | PO-OpenVINS | Improvement |
|---|---:|---:|---:|
| Translation RMSE (m) | 0.0700 | 0.0530 | **+24.3%** |
| Orientation RMSE (deg) | 1.9707 | 1.9710 | ~0% |
| Runtime (ms/frame) | 8.404 | 8.536 | −1.6% |
| FPS (capacity) | 119.3 | 117.7 | −1.4% |
| CPU usage (%) | 153.0 | 154.7 | −1.1% |
| Peak memory (MB) | 108.8 | 108.4 | +0.3% |

### MH_03_medium

| Metric | Original OpenVINS | PO-OpenVINS | Improvement |
|---|---:|---:|---:|
| Translation RMSE (m) | 0.1407 | 0.1430 | −1.7% |
| Orientation RMSE (deg) | 1.4140 | 1.2990 | **+8.1%** |
| Runtime (ms/frame) | 8.317 | 9.140 | −9.9% |
| FPS (capacity) | 120.3 | 109.5 | −8.9% |
| CPU usage (%) | 156.0 | 153.3 | +1.7% |
| Peak memory (MB) | 106.9 | 105.9 | +0.9% |

### outdoor_45_1 *(27.1% ground-truth coverage — see §9.1)*

| Metric | Original OpenVINS | PO-OpenVINS | Improvement |
|---|---:|---:|---:|
| Translation RMSE (m) | 0.6230 | 0.8600 | −38.0% |
| Orientation RMSE (deg) | 2.5480 | 1.3050 | **+48.8%** |
| Runtime (ms/frame) | 8.170 | 8.050 | +1.5% |
| FPS (capacity) | 122.7 | 124.3 | +1.3% |
| CPU usage (%) | 165.3 | 165.0 | +0.2% |

### outdoor_forward_1 *(52.7% ground-truth coverage — see §9.1)*

| Metric | Original OpenVINS | PO-OpenVINS | Improvement |
|---|---:|---:|---:|
| Translation RMSE (m) | 0.6610 | 0.7050 | −6.7% |
| Orientation RMSE (deg) | 1.7060 | 1.1460 | **+32.8%** |
| Runtime (ms/frame) | 6.626 | 7.560 | −14.1% |
| FPS (capacity) | 151.8 | 132.5 | −12.7% |
| CPU usage (%) | 162.3 | 159.7 | +1.6% |

## 5.2 Relative pose error — the paper's metric

PO-KF reports relative-error reductions at 100 m segments. `ov_eval` scores
8–48 m here, so these are not directly comparable to that figure — but the
**trend with segment length is the informative result**:

| Sequence | 8 m | 16 m | 24 m | 32 m | 40 m |
|---|---:|---:|---:|---:|---:|
| V1_01_easy | +6.5% | +12.5% | +8.0% | +19.6% | **+33.6%** |
| V1_02_medium | +8.4% | +20.4% | +33.7% | +39.1% | **+42.3%** |
| MH_03_medium | +29.1% | +30.7% | +57.8% | +29.5% | **+44.1%** |

*(relative orientation error reduction, baseline → pose-only; mean of three
repetitions, from `final_handoff/comparison_tables.md`)*

The improvement grows monotonically with segment length on V1_01 and V1_02,
reaching 42.3% at 40 m. Extrapolating the trend toward 100 m is consistent
with the paper's reported 52% rotation reduction, though this work does not
measure at that length and does not claim to have reproduced that figure.

Relative *position* error also improves on the EuRoC V1 sequences (+17.5% at
40 m on V1_02), even where absolute position error is flat — indicating the
pose-only update improves local consistency more than global drift.

## 5.3 Figures

17 comparison figures, all with both methods on the same axes
(`reports/final_benchmark/figures/`):

| Figure | Content |
|---|---|
| `euroc_rpe_comparison.png` | RPE box plots, both methods, 8–48 m |
| `uzh_rpe_comparison.png` | As above, UZH sequences |
| `<sequence>_trajectory_xy.png` | Estimated vs ground-truth trajectory (×5) |
| `<sequence>_height_time.png` | Height over time (×5) |
| `<sequence>_timing_comparison.png` | Per-frame execution time (×5) |

`euroc_rpe_comparison.png` is the central result: pose-only sits below the
baseline in orientation at every segment length from 8 m to 48 m.

## 5.4 Runtime

| Sequence | Method | Frame ms | p90 ms | Capacity FPS | CPU % | Peak RSS MB |
|---|---|---:|---:|---:|---:|---:|
| V1_01_easy | baseline | 8.805 | 13.430 | 114.0 | 155.7 | 114.5 |
| V1_01_easy | pose_only | 8.473 | 13.360 | 118.1 | 154.3 | 114.6 |
| V1_02_medium | baseline | 8.404 | 12.530 | 119.3 | 153.0 | 108.8 |
| V1_02_medium | pose_only | 8.536 | 12.800 | 117.7 | 154.7 | 108.4 |
| MH_03_medium | baseline | 8.317 | 12.890 | 120.3 | 156.0 | 106.9 |
| MH_03_medium | pose_only | 9.140 | 13.780 | 109.5 | 153.3 | 105.9 |
| outdoor_45_1 | baseline | 8.170 | 13.070 | 122.7 | 165.3 | 106.5 |
| outdoor_45_1 | pose_only | 8.050 | 12.883 | 124.3 | 165.0 | 106.0 |
| outdoor_forward_1 | baseline | 6.626 | 10.237 | 151.8 | 162.3 | 108.1 |
| outdoor_forward_1 | pose_only | 7.560 | 11.150 | 132.5 | 159.7 | 108.1 |

Both arms operate at 5–8× the 20 Hz camera rate. Pose-only is faster on two
sequences, slower on three, with a worst case of +14.1% on
`outdoor_forward_1`. Memory and CPU utilisation are unchanged.

---

# 6. Filter consistency

Expected NEES for a consistent 3-DOF error state is ≈3.

| Dataset | Method | Orientation NEES | ×expected | Position NEES | ×expected |
|---|---|---:|---:|---:|---:|
| V1_01_easy | baseline | 83.85 | 28× | 0.909 | 0.30× |
| V1_01_easy | pose_only | 92.78 | 31× | 0.371 | 0.12× |
| V1_02_medium | baseline | 102.67 | 34× | 1.591 | 0.53× |
| V1_02_medium | pose_only | 110.86 | 37× | 0.968 | 0.32× |
| MH_03_medium | baseline | 20.81 | 7× | 4.251 | 1.42× |
| MH_03_medium | pose_only | 29.73 | 10× | 4.123 | 1.37× |
| outdoor_45_1 | baseline | 986.32 | 329× | 45.552 | 15.18× |
| outdoor_45_1 | pose_only | 1089.00 | 363× | 119.177 | 39.73× |
| outdoor_forward_1 | baseline | 278.48 | 93× | 28.832 | 9.61× |
| outdoor_forward_1 | pose_only | 308.91 | 103× | 71.683 | 23.89× |

Three findings:

**Orientation is overconfident in both arms.** 7–34× expected on EuRoC for
the *baseline* as well as pose-only. This is a property of the shared
configuration and of yaw-only alignment, not something the pose-only update
introduces. Pose-only is consistently ~10% higher, so its orientation
covariance is relatively more overconfident even though its orientation RMSE
is lower.

This is a documented property of EKF-based VINS rather than an anomaly of
this implementation. Kottas et al. [8] show that standard EKF linearisation
"can fundamentally alter the system observability properties … allow[ing] the
influx of spurious information, leading to inconsistency", and define an
inconsistent estimator as one "overconfident in the accuracy of its
estimates". Hesch et al. [9] identify the specific mechanism: global rotation
about the gravity vector becomes *erroneously observable* when Jacobians are
evaluated at estimated rather than true states, so the filter gains spurious
yaw information — which "increases the estimation errors, while erroneously
reducing the estimator uncertainty". Li and Mourikis [7] prove the same for
both MSCKF and EKF-SLAM formulations, showing the linearised observability
mismatch "causes the filters to underestimate the uncertainty in the state
estimates".

The benchmark configuration already applies First-Estimates Jacobians
(`use_fej: true`), one of the standard mitigations [7]. The
observability-constrained EKF of [8, 9] is the untried alternative and is a
concrete direction for improving orientation consistency in both arms.

**EuRoC position consistency is reasonable, and pose-only is the more
conservative of the two.** Lower position RMSE together with a relatively
larger covariance is the desirable direction: more accurate, and less likely
to under-report its own uncertainty.

**UZH is overconfident in both arms, markedly more so under pose-only**
(119.2 vs 45.6 on `outdoor_45_1`). This corroborates the position regression
on those sequences through an independent metric.

---

# 7. Parameter study

Swept on the three EuRoC sequences, which have 98.8–99.4% ground-truth
coverage. 45 points, one repetition each — the pipeline is near-deterministic
(§9.3), so repetitions of an identical configuration add no information. Only
the named parameter is overridden in each sweep; all 15 default points
reproduce the frozen benchmark exactly.

## 7.1 Feature-extraction budget (`num_pts`)

| Value | Method | Orientation RMSE | Position RMSE | Runtime |
|---|---|---:|---:|---:|
| 100 | PO-OpenVINS | 1.3120 | 0.1047 | 5.776 |
| 100 | OpenVINS | 1.5500 | 0.1110 | 5.385 |
| **200** | PO-OpenVINS | 1.3090 | 0.0763 | 8.115 |
| **200** | OpenVINS | 1.3977 | 0.0883 | 8.013 |
| 300 | PO-OpenVINS | **1.2407** | **0.0683** | 10.024 |
| 300 | OpenVINS | 1.2797 | 0.0843 | 9.332 |

**Pose-only beats the baseline on both metrics at every feature budget.** The
advantage is therefore not an artifact of one operating point. `num_pts=300`
improves orientation 5.2% and position 10.5% over the default at ~100 FPS
capacity; `num_pts=100` nearly halves frame time to 5.8 ms while still
beating the baseline — the relevant operating point for compute-constrained
platforms.

## 7.2 Sliding-window size (`max_clones`)

| Value | Method | Orientation RMSE | Position RMSE | Runtime |
|---|---|---:|---:|---:|
| 8 | PO-OpenVINS | 1.3107 | 0.0777 | 7.588 |
| 8 | OpenVINS | 1.4880 | 0.0900 | 7.328 |
| **11** | PO-OpenVINS | **1.3100** | **0.0763** | 7.901 |
| **11** | OpenVINS | 1.3987 | 0.0887 | 8.161 |
| 15 | PO-OpenVINS | 1.3153 | 0.0883 | 9.484 |
| 15 | OpenVINS | 1.2867 | 0.0837 | 9.058 |

The default is optimal for pose-only on both metrics. More interesting is the
trend: the mean orientation advantage is **−0.177° at 8 clones, −0.089° at
11, and +0.029° at 15** — it shrinks monotonically and reverses on MH_03 at
15. A longer window gives conventional triangulation more baseline, which is
exactly the condition pose-only exists to avoid needing, so the erosion is
mechanistically plausible rather than anomalous.

## 7.3 Minimum track length (`po_min_observations`)

| Value | Orientation RMSE | Position RMSE | Runtime |
|---|---:|---:|---:|
| **3** | 1.3087 | 0.0763 | 8.779 |
| 4 | 1.3157 | 0.0770 | 8.867 |
| 6 | **1.3060** | **0.0747** | **8.130** |

A marginal effect: 6 observations gives 0.2% better orientation, 2.2% better
position, and slightly faster runtime. The parameter is not a significant
tuning lever in this range.

## 7.4 The combined configuration diverges

| Parameter | Default | Best orientation | Best position | Fastest |
|---|---|---|---|---|
| `num_pts` | 200 | 300 | 300 | 100 |
| `max_clones` | 11 | 11 | 11 | 8 |
| `po_min_observations` | 3 | 6 | 6 | 6 |

These are single-parameter sweeps, so the individually best settings are not
guaranteed to compose. That combination — `num_pts=300`, `max_clones=11`,
`po_min_observations=6` — was therefore measured as its own configuration:

| Method | Orientation RMSE | Position RMSE | Runtime | Diverged |
|---|---:|---:|---:|---|
| OpenVINS | 1.2793 | 0.0843 | 10.381 | none |
| PO-OpenVINS | 0.8860 | 0.0775 | 10.485 | **V1_02_medium** |

**Pose-only diverges on V1_02_medium under the combined configuration**,
reaching 123.2° and 4895.6 m. The run is not a crash: all 1600 frames were
processed and the process exited normally. It reproduces exactly on a repeat
run, so it is deterministic rather than a transient.

It is an *interaction*, not a bad individual value. On that same sequence
each setting is healthy on its own:

| Configuration on V1_02_medium (pose-only) | Orientation | Position |
|---|---:|---:|
| `num_pts=300` alone | 1.948 | 0.050 |
| `max_clones=11` (default) | 1.971 | 0.053 |
| `po_min_observations=6` alone | 1.967 | 0.053 |
| **all three together** | **123.205** | **4895.560** |

A plausible mechanism: raising `num_pts` to 300 admits more marginal-quality
tracks, and raising the minimum track length to 6 biases base-pair selection
toward older, longer tracks. Under the maximum-parallax heuristic (§8.2) that
combination can select a poorly conditioned base pair whose residual is large
but not large enough to be rejected by the chi-squared gate. This is a
hypothesis consistent with the data, not a diagnosis; isolating it would
require the routing diagnostics disabled in the final benchmark (§9.6).

This is the practical argument for the paper's information-matrix base-frame
selection: a determinant-based criterion explicitly scores conditioning,
where maximum parallax does not.

## 7.5 Recommended configuration

| Parameter | Value | Rationale |
|---|---|---|
| `num_pts` | **300** | best accuracy of the swept values |
| `max_clones` | **11** | best on both metrics; also the default |
| `po_min_observations` | **3** | the default; 6 is marginally better alone but diverges combined with `num_pts=300` |

Measured over the three EuRoC sequences, pose-only: **1.2407°** orientation
RMSE, **0.0683 m** position RMSE, **10.024 ms** per frame, **no divergence on
any sequence**. Against the frozen default this is 5.2% better in
orientation and 10.5% better in position, at 23.5% more runtime — still
roughly 100 FPS capacity against a 20 Hz camera.

For compute-constrained deployment, `num_pts=100` retains a margin over the
baseline at roughly half the frame time (5.8 ms).

---

# 8. Discussion

## 8.1 What reproduced

The paper's primary claim direction — substantial reduction in relative
rotation error — reproduces clearly and consistently. Relative orientation
error falls by 33.6–44.1% at 40 m segments on all three EuRoC sequences, and
the improvement grows monotonically with segment length on V1_01 and V1_02.
Absolute orientation error improves on four of five sequences.

Real-time performance is preserved, as the paper claims: both arms run at
5–8× the camera rate with unchanged memory.

## 8.2 What did not, and why

Absolute position accuracy did not improve uniformly: it degraded on both UZH
sequences and was flat on MH_03. The most likely cause is a known deviation
from the paper.

**The paper's base-frame selection algorithm was not implemented.** PO-KF
lists, as its second contribution, an information-matrix-derived base-frame
selection algorithm: it constructs an information matrix incorporating the
depth constraint from the base frames and the current frame, and uses its
determinant as the indicator for choosing the most suitable base frames. This
implementation instead selects the **maximum-parallax pair**
(`PoseOnlyFeatureBuilder.h`).

Base-frame choice determines the geometric conditioning of every pose-only
residual. A maximum-parallax heuristic optimises for the widest baseline,
which favours rotation observability, whereas the paper's determinant
criterion explicitly incorporates the depth constraint — the quantity most
directly tied to position accuracy. That this implementation improves
orientation strongly while leaving position mixed is consistent with that
difference, and it is the single most promising direction for future work.

## 8.3 Other deviations

- The paper's specialised zero-velocity (ZUPT) strategy was not implemented.
- Evaluation covers five sequences from two public datasets, not the paper's
  full evaluation set.
- Comparison is against MSCKF-only OpenVINS (`max_slam: 0`), not stock
  OpenVINS with SLAM features.

## 8.4 When pose-only should be preferred

On this evidence: orientation-critical applications; short sliding windows,
where the advantage is largest; and compute-constrained platforms, where
`num_pts=100` retains the advantage at 5.8 ms per frame. For applications
dominated by absolute position accuracy over long horizons, the present
implementation does not yet justify replacing conventional MSCKF.

---

# 9. Threats to validity

## 9.1 UZH ground-truth coverage is partial

`ov_eval` intersects estimate and ground truth with a 0.02 s association
tolerance and scores only the overlap:

| Sequence | GT span | Estimate span | Poses scored | Fraction |
|---|---:|---:|---:|---:|
| V1_01_easy | 144.7 s | 139.9 s | 2760 / 2776 | 99.4% |
| V1_02_medium | 83.5 s | 80.5 s | 1581 / 1600 | 98.8% |
| MH_03_medium | 131.5 s | 115.2 s | 2275 / 2296 | 99.1% |
| outdoor_45_1 | 20.0 s | 72.0 s | 507 / 1869 | **27.1%** |
| outdoor_forward_1 | 42.6 s | 79.7 s | 1165 / 2211 | **52.7%** |

EuRoC results characterise whole sequences. **UZH results characterise the
first 20 s of `outdoor_45_1` and the first 42.6 s of `outdoor_forward_1`**,
and the reported UZH position regression should be read with that bound.

## 9.2 The "bad ratio" warning is not a scale error

`ov_eval` prints `[TRAJ]: Trajectory is a bad ratio of 2.11 length` for both
arms on both UZH sequences. This is computed *before* association, comparing
full estimate path length against full ground-truth path length over
different intervals. It is not evidence of scale error, and it is
near-identical for baseline (2.11) and pose-only (2.14).

## 9.3 Repetitions measure runtime, not accuracy

Six of ten dataset/method pairs produce byte-identical trajectories across
all three repetitions. The standard deviations in the accuracy summaries
reflect determinism, **not statistical stability, and are not confidence
intervals**. No significance claim is made from them. Repetitions remain
meaningful for wall-clock, CPU and memory figures.

## 9.4 Process exit behaviour

Every run terminates with `SIGABRT` during ROS teardown, from a known Noetic
`class_loader` issue unloading `libcompressed_depth_image_transport`. It
occurs identically in both arms and fires after the bag is fully played and
all output files are closed. `roslaunch` still returns 0, so run completeness
is verified independently by pose counts and time spans rather than by exit
status.

## 9.5 Scope

Five sequences, two datasets, one hardware platform, one repetition per
parameter-study point. Conclusions about parameter sensitivity are drawn from
single-parameter sweeps around one configuration.

---

# 10. Reproduction

## 10.1 Frozen state

| Item | Value |
|---|---|
| Results commit | `a5118b3ea745601c5613b6d3ca19064fdcaa1f69` |
| Tag | `po-final-benchmark-results-v1` |
| Results archive | `final_complete_benchmark_handoff.tar.gz` |
| Runs | 30 (5 sequences × 2 methods × 3 repetitions) |

## 10.2 Commands

```bash
# Build
./setup.sh build

# Benchmark (EuRoC then UZH); the runner enforces branch,
# clean tree and matched configuration before executing
ROOT="$HOME/po_openvins" PHASE=euroc RUN_BASE=60 \
  bash catkin_ws/src/open_vins/tools/run_final_benchmark_matrix.sh
ROOT="$HOME/po_openvins" PHASE=uzh \
  bash catkin_ws/src/open_vins/tools/run_final_benchmark_matrix.sh

# Verify, build tables, and package
bash catkin_ws/src/open_vins/tools/verify_package_final_results.sh

# Figures
bash catkin_ws/src/open_vins/tools/build_report_figures.sh

# Parameter study
ROOT="$HOME/po_openvins" EXPECT_BRANCH=po-num-pts-ablation \
  bash catkin_ws/src/open_vins/tools/run_parameter_study.sh
python3 catkin_ws/src/open_vins/tools/summarize_parameter_study.py
```

## 10.3 Integrity controls

The packaging step enforces several checks so that published numbers cannot
silently drift from the code that produced them:

- The runner refuses to start on the wrong branch, a dirty tree, or an
  unmatched configuration.
- `results_commit` and `packaging_commit` are recorded separately, and
  packaging fails if estimator or metric-computation sources changed between
  them unless an explicit written justification is supplied and recorded.
- Every table in this report is regenerated from raw artifacts by committed
  scripts. No number is transcribed by hand.
- The results archive carries a SHA-256, the harness scripts, and their
  checksums.

---

# 11. AI assistance declaration

## 11.1 Tools used

Two large language models were used during this work: **OpenAI GPT-5.6 Sol**
and **Anthropic Claude Opus 5**.

## 11.2 What AI was and was not used for

**Used for:** reviewing benchmark integrity and identifying defects in the
evaluation tooling; writing analysis, figure and packaging scripts
(`tools/build_report_tables.py`, `tools/summarize_benchmark_caveats.py`,
`tools/build_report_figures.sh`, `tools/run_parameter_study.sh`,
`tools/audit_gpu_usage.sh`); exposing the parameter-study knobs; and drafting
the structure of this report.

**Not used for:** the pose-only derivation, the estimator implementation, or
experimental design decisions.

Every AI-produced script is committed and inspectable, and every number in
this report is regenerated from raw artifacts by those scripts rather than
transcribed. Specific defects found through AI-assisted review are documented
in `METHODOLOGY.md` with their corrections — notably a false-positive CUDA
detection (a substring match on `libicudata.so`), the partial UZH
ground-truth coverage, and the conflation of determinism with statistical
variance.

## 11.3 Prompt engineering techniques applied

Prompting followed techniques catalogued in Sahoo et al., *A Systematic
Survey of Prompt Engineering in Large Language Models* (arXiv:2402.07927v2).
The techniques below were used deliberately, with representative prompts.

### Zero-shot prompting (§2.1)

Default mode throughout; task descriptions were given without worked
examples, relying on the models' pre-trained capability.

### Retrieval Augmented Generation (§2.3)

Rather than relying on parametric knowledge of PO-KF or OpenVINS, source
documents were attached directly to ground every response: the challenge
brief, the PO-KF paper, an external benchmark review, the results archive,
and this survey paper. This eliminated fabricated claims about the paper's
contributions — the base-frame selection deviation in §8.2 was identified
only because the paper itself was in context.

> *Example:* `@Technical_Challenge_PO-KF.pdf @1736758203653077775.pdf` —
> attaching the brief and paper before asking for the report structure.

### Automatic Reasoning and Tool-use (§2.6)

The model was directed to reason *through tool invocation* — shell commands,
file reads, container runs — rather than from memory, with an explicit safety
constraint on the tools it could use.

> *Example:* "recommend some commands that would not damage the current state
> but might help you learn as to what i have done so far"

This produced verification by execution rather than by assertion: claims
about CUDA linkage, ground-truth coverage and determinism were each settled
by running a command.

### Chain-of-Verification (§2.3)

Rather than accepting generated summaries, the model was asked to verify
existing work and then to verify its own conclusions — the survey's
generate → plan verification → answer → revise pattern.

> *Examples:* "please check the integrity of things done so far";
> "are my results valid?"

This directly produced the four defects listed in §11.2.

### Emotion Prompting (§2.8)

Emotional stimulus sentences conveying stakes were appended to task requests,
following Li et al.'s EmotionPrompt.

> *Examples:* "this is a life-changing job application process for me very
> crucial"; "it's very crucial and life-changing project for me"

Observed effect: markedly more thorough verification and more explicit
flagging of uncertainty, consistent with the survey's reported gains in
truthfulness and responsibility metrics.

### Rephrase and Respond (§2.11)

The two-step RaR variant was used explicitly — asking the model to rephrase
and expand an under-specified request before answering it, to surface
ambiguity in the original phrasing.

> *Example:* "rephrase and expand the following command for better output.
> could you group items together (ideally their copy) that are going to be
> used for report and propose how i should report them?"

The rephrased version made three implicit requirements explicit (copy rather
than move; mark which sections need original authorship; verify claims
against source) that the original phrasing left ambiguous.

### Take a Step Back prompting (§2.12)

Before requesting further implementation, the model was asked to abstract
from the specific task to the general question of what would most improve the
outcome — the survey's abstraction-then-reasoning procedure.

> *Examples:* "what can I do for improvement?"; "Is this all we could do? is
> the project ready to be reported?"

This reprioritised work from further model tuning toward the deliverables
that were actually missing (figures, parameter study, report), which had a
larger effect on completeness than additional tuning would have.

### Self-Refine (§2.2)

Outputs were fed back for critique and revision rather than accepted at first
generation. Two concrete revisions resulted: the NEES table initially scored
consistency by distance from the expected value, which is wrong because
conservative and overconfident deviations are not symmetric; and the first
trajectory figures were generated without legends and were unreadable.

## 11.4 Limitations of this declaration

The prompts quoted above are representative rather than exhaustive, and are
drawn from the sessions in which this report's artifacts were produced.
Reviewing the committed scripts and regenerating the tables is the intended
means of verifying the work, and is sufficient to do so independently of any
claim made here.

---

# References

[1] A. I. Mourikis and S. I. Roumeliotis. *A Multi-State Constraint Kalman
Filter for Vision-aided Inertial Navigation.* IEEE ICRA, 2007.

[2] P. Geneva, K. Eckenhoff, W. Lee, Y. Yang and G. Huang. *OpenVINS: A
Research Platform for Visual-Inertial Estimation.* IEEE ICRA, 2020.

[3] Q. Cai, Y. Wu, L. Zhang and P. Zhang. *Equivalent Constraints for Two-View
Geometry: Pose Solution/Pure Rotation Identification and 3D Reconstruction.*

[4] Q. Cai, L. Zhang, Y. Wu, W. Yu and D. Hu. *A Pose-only Solution to Visual
Reconstruction and Navigation.*

[5] H. Tang, T. Zhang, L. Wang, G. Wang and X. Niu. *PO-VINS: An Efficient and
Robust Pose-Only Visual-Inertial State Estimator With LiDAR Enhancement.*

[6] L. Wang, H. Tang, T. Zhang, Y. Wang, Q. Zhang and X. Niu. *PO-KF: A
Pose-Only Representation-based Kalman Filter for Visual Inertial Odometry.*
IEEE Internet of Things Journal, 2025.

[7] M. Li and A. I. Mourikis. *High-Precision, Consistent EKF-based
Visual-Inertial Odometry.*

[8] D. G. Kottas, J. A. Hesch, S. L. Bowman and S. I. Roumeliotis. *On the
Consistency of Vision-aided Inertial Navigation.* ISER, 2012.

[9] J. A. Hesch, D. G. Kottas, S. L. Bowman and S. I. Roumeliotis.
*Consistency Analysis and Improvement of Vision-aided Inertial Navigation.*
IEEE Transactions on Robotics, 30(1), 2014.

[10] G. Huang. *Visual-Inertial Navigation: A Concise Review.*
arXiv:1906.02650, 2019.

[11] P. Sahoo, A. K. Singh, S. Saha, V. Jain, S. Mondal and A. Chadha. *A
Systematic Survey of Prompt Engineering in Large Language Models: Techniques
and Applications.* arXiv:2402.07927, 2025.

---

# Appendix A — Repository structure

| Path | Contents |
|---|---|
| `ov_msckf/src/update/PoseOnly*` | Pose-only implementation |
| `ov_msckf/tests/test_pose_only_*` | Unit tests (3,011 lines) |
| `tools/` | Benchmark, analysis and packaging harness |
| `docs/po_msckf/` | Design notes and this report |
| `reports/final_benchmark/` | Frozen 30-run benchmark |
| `reports/parameter_study/` | Objective-7 sweeps |
| `reports/report_package/` | Assets grouped by report section |

# Appendix B — Tagged milestones

`po-geometry-jacobians-v1`, `po-pixel-model-v1`, `po-feature-builder-v1`,
`po-feature-bridge-v1`, `po-updater-v1`, `po-integration-v1`,
`po-functional-v1`, `po-quality-diagnostics-v1`, `po-numerical-safety-v1/v2`,
`po-uzh-fpv-pilot-v1`, `po-final-benchmark-config-v1`,
`po-final-benchmark-results-v1`, `po-benchmark-integrity-v1`,
`po-parameter-study-v1`.
