# PO-MSCKF functional diagnostic milestone

The existing V1_01 trajectory is stable, but the runtime logs do not prove
that the pose-only updater applied an EKF correction.

This milestone separates:

1. no MSCKF tracks supplied;
2. tracks removed for insufficient observations;
3. bridge/build rejection;
4. numerical rejection;
5. chi-square rejection;
6. successful pose-only EKF updates.

It also exposes `max_slam` so the functional run can disable landmark SLAM
updates.

## Decisive command

```bash
POSE_ONLY=1 \
MAX_SLAM=0 \
VERBOSITY=ALL \
  ./setup.sh run V1_01_easy <unused-run-id>
```

## Required evidence

At least one pair of lines must show:

```text
[PO-ROUTING]: supplied=<positive> remaining=<positive> ekf=1
[PO-MSCKF]: stage=ekf_update ... accepted=<positive> ... ekf=1
```

## Interpretation

- `supplied=0`: no MSCKF tracks reached the updater.
- `after_cleaning_empty` with `too_short>0`: fewer than three active observations.
- `no_accepted_rows` with `build_reject>0`: bridge or builder rejection.
- `no_accepted_rows` with `chi2_reject>0`: gating or residual/noise scale.
- `no_accepted_rows` with `numerical_reject>0`: invalid dimensions or covariance.
- `ekf_update`: a real PO correction reached `StateHelper::EKFUpdate`.
