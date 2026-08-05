%%TITLE
# Pose-Only Theory in OpenVINS
## Implementing and Evaluating PO-MSCKF
Tural Usubov · August 2026

Technical Challenge — PO-KF

---

## The problem with the MSCKF visual update

MSCKF avoids putting features in the state vector by projecting the residual
onto the null space of the feature Jacobian **[1]**.

Its own authors state the measurement model is *"optimal, **up to
linearization errors**"* **[1]**.

Two costs follow:

- **Linearization error** — the feature must first be triangulated; error in
  that 3D estimate enters the residual and Jacobian, and null-space
  projection cannot remove it.
- **Delayed updates** — triangulation needs parallax, so the update waits
  until the track ends. Short tracks are discarded; information arrives late.

> These are the two costs the pose-only formulation targets.

---

## Theoretical foundation: two-view geometry is pose-only

Cai et al. prove the two-view imaging geometry is *equivalently* governed by a
pair of **Pose-Only (PPO) constraints** — the same-side and intersection
constraints **[3]**.

The two-view imaging equation

$$X'_i = \lambda_i (R X_i + s_i t)$$

is *"for the first time formulated as a function of pure pose, independent of
3D feature point coordinates"*, and the depth information is *"totally
parameterized by relative pose"* **[3]**.

**Consequence:** if depth is a function of pose, it need not be estimated
separately — it can be eliminated from the measurement equation and
reconstructed afterwards if wanted.

---

## The pose-only lineage

| Work | Contribution | Domain |
|---|---|---|
| Cai et al. **[3]** | Two-view geometry ⇔ pose-only constraints | Geometry |
| Cai et al. **[4]** | Multi-view pose-only; features removed from optimisation, **2–4 orders of magnitude** efficiency gain | Reconstruction |
| Tang et al. **[5]** | PO-VINS — pose-only in factor-graph VIO; 33–56% efficiency gain | Optimisation |
| Wang et al. **[6]** | **PO-KF** — pose-only in a filter (MSCKF) | Filtering |

**This project implements [6] inside OpenVINS [2].**

The pose-only idea was mature in optimisation-based VIO before it reached
filters; PO-KF is the filter-side counterpart.

---

## What changes inside OpenVINS

| | Conventional MSCKF **[1]** | PO-MSCKF **[6]** |
|---|---|---|
| 3D reconstruction | Required | **None** |
| Null-space projection | Required | **None** |
| Update timing | Delayed until track ends | Immediate |
| Measurement depends on | Poses **and** feature position | Poses and bearings only |
| State vector | IMU + cloned poses | **Identical** |

Verified mechanically, not asserted:

- `git diff` on `ov_msckf/src/state/` since baseline is **empty**
- `UpdaterPOMSCKF.cpp` — zero occurrences of triangulation / null-space / `p_FinG`
- `UpdaterMSCKF.cpp` — two null-space sites

---

## Implementation

Built as an independently tested chain, one milestone tag per stage:

`PoseOnlyGeometry` → `PoseOnlyPixelModel` → `PoseOnlyFeatureBuilder`
→ `PoseOnlyFeatureBridge` → `UpdaterPOMSCKF`

- **3,011 lines of unit tests** across 7 files
- Analytic Jacobians cross-checked against a Python reference and numerical
  differentiation
- Opt-in behind `use_pose_only`; the conventional path is untouched, so one
  binary runs both arms
- 23 commits from upstream baseline to frozen benchmark, each tagged at a
  validation milestone

---

## Experimental setup

**30 runs** — 5 sequences × 2 methods × 3 repetitions, frozen at `a5118b3`.

- EuRoC MAV: `V1_01_easy`, `V1_02_medium`, `MH_03_medium`
- UZH-FPV Outdoor: `outdoor_45_1`, `outdoor_forward_1`

Matched configuration, enforced by the runner before any run executes:
`max_slam: 0`, calibration off, `num_pts: 200`, `max_clones: 11`.

> The baseline is **MSCKF-only OpenVINS** — the correct control for a change
> to the MSCKF update, but not the shipped configuration.

CPU-only: no CUDA/OpenCL runtime, zero OpenCV CUDA devices, verified.

---

## Accuracy

| Sequence | Orientation RMSE | Position RMSE |
|---|---|---|
| V1_01_easy | 0.810° → **0.658°** (+18.8%) | 0.055 → **0.033 m** (+40.0%) |
| V1_02_medium | 1.971° → 1.971° (0%) | 0.070 → **0.053 m** (+24.3%) |
| MH_03_medium | 1.414° → **1.299°** (+8.1%) | 0.141 → 0.143 m (−1.7%) |
| outdoor_45_1 * | 2.548° → **1.305°** (+48.8%) | 0.623 → 0.860 m (−38.0%) |
| outdoor_forward_1 * | 1.706° → **1.146°** (+32.8%) | 0.661 → 0.705 m (−6.7%) |

Orientation improves on **4 of 5** sequences. Position is sequence-dependent.

<small>* UZH sequences scored over 27% and 53% of the flight — see limitations.</small>

---

## Relative pose error — the paper's own metric

%%FIGURE euroc_rpe_comparison.png

PO-OpenVINS sits **below** baseline in orientation at every segment length
from 8 m to 48 m, across all three EuRoC sequences.

---

## The ATE numbers understate the result

Relative orientation error reduction, by segment length:

| Sequence | 8 m | 16 m | 24 m | 32 m | 40 m |
|---|---|---|---|---|---|
| V1_01_easy | +6.5% | +12.5% | +8.0% | +19.6% | **+33.6%** |
| V1_02_medium | +8.4% | +20.4% | +33.7% | +39.1% | **+42.3%** |
| MH_03_medium | +29.1% | +30.7% | +57.8% | +29.5% | **+44.1%** |

PO-KF reports **52%** relative rotation reduction at 100 m **[6]**.

We measure 42% at 40 m, growing with segment length — consistent with that
trend, though we do not measure at 100 m and make no claim to have reproduced
that specific figure.

---

## Trajectory

%%FIGURE V1_01_easy_trajectory_xy.png

V1_01_easy. Both estimators track ground truth closely; the pose-only
advantage is in local consistency rather than gross trajectory shape.

---

## Runtime — parity

%%FIGURE V1_01_easy_timing_comparison.png

| | Frame time | Capacity FPS | CPU | Peak RSS |
|---|---|---|---|---|
| Range across 5 sequences | 6.6–9.1 ms | 110–152 | ~155% | 106–115 MB |

Both arms run at **5–8× the 20 Hz camera rate**. Memory and CPU unchanged.
Worst case for PO is +14.1% frame time on `outdoor_forward_1`.

---

## Filter consistency — and a literature connection

Expected NEES ≈ 3. Measured:

| Dataset | Orientation NEES | Position NEES |
|---|---|---|
| V1_01 baseline / PO | 83.9 / 92.8 | 0.91 / **0.37** |
| V1_02 baseline / PO | 102.7 / 110.9 | 1.59 / **0.97** |
| MH_03 baseline / PO | 20.8 / 29.7 | 4.25 / **4.12** |

**Orientation is overconfident in the baseline too** — 7–34× expected. This is
not something pose-only introduced.

**Position: PO is the more conservative filter on all three** — lower RMSE
*and* larger relative covariance. That is the desirable direction.

---

## Why orientation NEES is high — this is a known result

*"An inconsistent estimator is overconfident in the accuracy of its estimates
and its errors can grow over time, possibly even causing divergence."* **[8]**

- Standard EKF linearisation **alters the system's observability properties**,
  allowing influx of spurious information **[8]**
- A main source is *"spurious information gained when orientation information
  is incorrectly projected along the direction corresponding to rotations
  about the gravity vector"* — global yaw becomes erroneously observable **[9]**
- Li & Mourikis prove EKF VIO is inconsistent *"due to the way in which
  Jacobians are computed"*, causing filters *"to underestimate the uncertainty
  in the state estimates"* **[7]**

**Our configuration already uses First-Estimates Jacobians** (`use_fej: true`),
one of these mitigations. Observability-constrained EKF **[8,9]** is the
untried alternative.

---

## Parameter study — 45 points

| Parameter | Default | Best orientation | Best position | Fastest |
|---|---|---|---|---|
| `num_pts` | 200 | **300** (+5.2%) | **300** (+10.5%) | 100 |
| `max_clones` | 11 | **11** | **11** | 8 |
| `po_min_observations` | 3 | 6 (+0.2%) | 6 (+2.2%) | 6 |

**PO beats baseline at every feature budget** — the advantage is not an
operating-point artifact.

**The advantage depends on window length:** mean orientation advantage is
−0.177° at 8 clones, −0.089° at 11, **+0.029° at 15**. A longer window gives
conventional triangulation more baseline — exactly the condition pose-only
exists to avoid needing.

---

## The "best" configuration diverges

Combining the individually-best settings — `num_pts=300`, `max_clones=11`,
`po_min_observations=6` — and measuring it:

| Configuration on V1_02_medium (PO) | Orientation | Position |
|---|---|---|
| `num_pts=300` alone | 1.948° | 0.050 m |
| `po_min_observations=6` alone | 1.967° | 0.053 m |
| **all three together** | **123.2°** | **4895.6 m** |

Every setting is healthy alone. The **combination** diverges — deterministic,
reproduces exactly, all 1600 frames processed, no crash.

**This is why the brief asks for the configuration to be measured, not
inferred.** Single-parameter sweeps cannot establish that settings compose.

**Recommended (safe):** `num_pts=300`, `max_clones=11`,
`po_min_observations=3` → 1.2407° / 0.0683 m, no divergence.

---

## Limitations — stated up front

**1. The paper's base-frame selection was not implemented.** PO-KF's second
contribution is an *information-matrix-derived* base-frame selection using the
determinant as indicator **[6]**. We use a **maximum-parallax heuristic**.

Base-frame choice sets the conditioning of every pose-only residual.
Max-parallax favours widest baseline (rotation observability); the paper's
criterion incorporates the **depth constraint** (position accuracy).
**This is the most likely reason orientation improved while position did not.**

**2. UZH ground truth covers 27% and 53%** of those flights — the UZH
conclusions describe their opening seconds.

**3. Repetitions measure runtime, not accuracy** — 6 of 10 configurations are
byte-identical across all three runs. The reported σ are not confidence
intervals.

---

## Key ideas taken from the literature

| Idea | Used for | Source |
|---|---|---|
| MSCKF is optimal *up to linearization error* | Framing the problem PO solves | **[1]** |
| Two-view geometry ⇔ pose-only constraints; depth parameterised by pose | Theoretical justification for removing 3D points | **[3]** |
| Multi-view pose-only; analytic reconstruction after the fact | Why no accuracy need be lost | **[4]** |
| Pose-only proven in optimisation-based VIO first | Positioning PO-KF as the filter counterpart | **[5]** |
| EKF linearisation alters observability → spurious information | Explaining our orientation NEES | **[7,8,9]** |
| FEJ / OC-EKF as consistency remedies | What our config already does, and what is untried | **[7,9]** |
| VINS taxonomy and terminology | Framing filter vs optimisation | **[10]** |

---

## AI assistance declaration

**Tools:** OpenAI GPT-5.6 Sol, Anthropic Claude Opus 5.

**Used for:** benchmark integrity review, analysis and packaging scripts,
parameter plumbing, report drafting.
**Not used for:** the pose-only derivation, the estimator implementation, or
experimental design.

**Prompt engineering techniques applied** (Sahoo et al., arXiv:2402.07927):

- **RAG (§2.3)** — attaching papers as context; this is what surfaced the
  base-frame deviation
- **Chain-of-Verification (§2.3)** — *"check the integrity of things done so far"* →
  found a false-positive CUDA detection, partial GT coverage, determinism/σ conflation
- **ART (§2.6)** — *"commands that would not damage the current state"* — verification by execution
- **Emotion Prompting (§2.8)** — stakes conveyed explicitly; more thorough verification
- **Rephrase and Respond (§2.11)** — *"rephrase and expand the following command"*
- **Take a Step Back (§2.12)** — *"what can I do for improvement?"* — reprioritised deliverables
- **Self-Refine (§2.2)** — fixed a wrong NEES scoring and unreadable legend-less figures

Every number regenerated from raw artifacts by committed scripts.

---

## Conclusion

**Implemented:** pose-only MSCKF update in OpenVINS — no 3D reconstruction, no
null-space projection, state vector unchanged, opt-in, unit tested.

**Measured:** orientation improves on 4/5 sequences (relative orientation
error −34% to −44% at 40 m); position is sequence-dependent; runtime and
memory at parity; position covariance more conservative.

**Honest conclusion:** this does **not** reproduce a claim of uniform
improvement in both rotation and position, and the most likely cause is
identified — the unimplemented base-frame selection algorithm.

**Next:** implement information-matrix base-frame selection **[6]**; evaluate
OC-EKF for orientation consistency **[9]**; extend to more sequences.

---

## References

**[1]** A. Mourikis, S. Roumeliotis. *A Multi-State Constraint Kalman Filter for Vision-aided Inertial Navigation.* ICRA 2007.

**[2]** P. Geneva, K. Eckenhoff, W. Lee, Y. Yang, G. Huang. *OpenVINS: A Research Platform for Visual-Inertial Estimation.* ICRA 2020.

**[3]** Q. Cai, Y. Wu, L. Zhang, P. Zhang. *Equivalent Constraints for Two-View Geometry: Pose Solution/Pure Rotation Identification and 3D Reconstruction.*

**[4]** Q. Cai, L. Zhang, Y. Wu, W. Yu, D. Hu. *A Pose-only Solution to Visual Reconstruction and Navigation.*

**[5]** H. Tang, T. Zhang, L. Wang, G. Wang, X. Niu. *PO-VINS: An Efficient and Robust Pose-Only Visual-Inertial State Estimator With LiDAR Enhancement.*

**[6]** L. Wang, H. Tang, T. Zhang, Y. Wang, Q. Zhang, X. Niu. *PO-KF: A Pose-Only Representation-based Kalman Filter for Visual Inertial Odometry.* IEEE IoT-J, 2025.

**[7]** M. Li, A. Mourikis. *High-Precision, Consistent EKF-based Visual-Inertial Odometry.*

**[8]** D. Kottas, J. Hesch, S. Bowman, S. Roumeliotis. *On the Consistency of Vision-aided Inertial Navigation.* ISER 2012.

**[9]** J. Hesch, D. Kottas, S. Bowman, S. Roumeliotis. *Consistency Analysis and Improvement of Vision-aided Inertial Navigation.* IEEE T-RO 30(1), 2014.

**[10]** G. Huang. *Visual-Inertial Navigation: A Concise Review.* arXiv:1906.02650, 2019.
