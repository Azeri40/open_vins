# PO-MSCKF EKF Jacobian-sign fix

## Diagnosis

The geometry tests finite-difference the function

```text
r(x) = z_measured - h(x)
```

and therefore validate `dr/dx`.

OpenVINS `StateHelper::EKFUpdate` uses the innovation `r = z - h(x)` together
with the measurement Jacobian `H = dh/dx`, then applies `dx = K r`.

Therefore the builder's residual Jacobian must be negated once before
chi-square gating and EKF update:

```cpp
H = -measurement.H_clones;
```

The global sign does not change `H P H^T`, the chi-square value, or the
covariance update. It changes only the direction of the state correction.

## Regression test

The prior updater test only checked that the state changed. A wrong-sign EKF
also changes the state. The strengthened test rebuilds the same measurement
after the update and requires the innovation norm to decrease.

## Decisive runtime test

Run V1_01 with:

```bash
POSE_ONLY=1 \
MAX_SLAM=0 \
VERBOSITY=ALL \
  ./setup.sh run V1_01_easy <unused-run-id>
```

Success requires:

- at least one `stage=ekf_update`;
- a finite trajectory;
- no rapid position growth;
- the maximum displacement remains physically plausible for V1_01.
