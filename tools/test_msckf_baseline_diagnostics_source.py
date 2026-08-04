#!/usr/bin/env python3
from __future__ import annotations

import argparse
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--openvins", type=Path, required=True)
    args = parser.parse_args()

    updater = (
        args.openvins
        / "ov_msckf/src/update/UpdaterMSCKF.cpp"
    ).read_text(encoding="utf-8")
    updater_h = (
        args.openvins
        / "ov_msckf/src/update/UpdaterMSCKF.h"
    ).read_text(encoding="utf-8")
    initializer = (
        args.openvins
        / "ov_core/src/feat/FeatureInitializer.cpp"
    ).read_text(encoding="utf-8")
    initializer_h = (
        args.openvins
        / "ov_core/src/feat/FeatureInitializer.h"
    ).read_text(encoding="utf-8")

    required = {
        "per-feature terminal records": "[MSCKF-QUALITY]" in updater,
        "per-update accounting records": "[MSCKF-DIAG]" in updater,
        "observation signature": "featureObservationSignature" in updater,
        "triangulation decision": '"triangulation_fail"' in updater,
        "refinement decision": '"refinement_fail"' in updater,
        "chi-square decision": '"chi2_reject"' in updater,
        "accepted decision": '"accepted"' in updater,
        "accounting invariant": "accounting_delta" in updater,
        "initializer reasons": "FeatureInitializerFailureReason" in initializer_h,
        "initializer reason tokens": "featureInitializerFailureReasonToken" in initializer,
        "update counter": "diagnostic_update_counter" in updater_h,
        "linear triangulation retained": "single_triangulation(*it1, clones_cam)" in updater,
        "Gauss-Newton retained": "single_gaussnewton(*it1, clones_cam)" in updater,
        "null-space projection retained": "nullspace_project_inplace" in updater,
        "original chi-square gate retained": "chi2 > diagnostic_threshold" in updater,
        "measurement compression retained": "measurement_compress_inplace" in updater,
        "EKF update retained": "StateHelper::EKFUpdate" in updater,
    }

    failed = False
    for label, passed in required.items():
        print(f"{'PASS' if passed else 'FAIL'}: {label}")
        failed = failed or not passed

    if failed:
        return 1

    print("ALL CONVENTIONAL MSCKF DIAGNOSTIC SOURCE CHECKS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
