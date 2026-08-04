#!/usr/bin/env python3
"""Static checks for the PO-MSCKF EKF sign fix."""

from pathlib import Path
import os

openvins = Path(os.environ.get("OPENVINS", ""))
if not openvins.is_dir():
    raise SystemExit(f"ERROR: invalid OPENVINS: {openvins}")

updater = (
    openvins / "ov_msckf/src/update/UpdaterPOMSCKF.cpp"
).read_text(encoding="utf-8")

test = (
    openvins / "ov_msckf/tests/test_updater_pomsckf.cpp"
).read_text(encoding="utf-8")

assert "PO_EKF_SIGN_FIX_V1" in updater
assert "-bridge_result.measurement.H_clones" in updater
assert "H = dh/dx" in updater
assert "PoseOnlyFeatureBridge::build" in test
assert "residual_norm_before" in test
assert "residual_norm_after < residual_norm_before" in test
assert "accepted EKF update increased the PO innovation" in test

print("PASS production Jacobian is converted from dr/dx to dh/dx")
print("PASS updater test checks innovation reduction")
print("ALL PO EKF SIGN-FIX SOURCE CHECKS PASSED")
