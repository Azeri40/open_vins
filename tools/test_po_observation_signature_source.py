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
        / "ov_msckf/src/update/UpdaterPOMSCKF.cpp"
    ).read_text(encoding="utf-8")
    header = (
        args.openvins
        / "ov_msckf/src/update/UpdaterPOMSCKF.h"
    ).read_text(encoding="utf-8")
    analyzer = (
        args.openvins
        / "tools/analyze_po_quality_log.py"
    ).read_text(encoding="utf-8")

    checks = {
        "signature milestone marker":
            "PO_OBSERVATION_SIGNATURE_V1" in updater,
        "baseline-compatible FNV offset":
            "1469598103934665603ULL" in updater,
        "baseline-compatible FNV prime":
            "1099511628211ULL" in updater,
        "camera and timestamp hashing":
            "timestamp_bits" in updater and "hash ^= camera" in updater,
        "update identifier":
            "update=%llu timestamp=%.9f" in updater,
        "feature signature field":
            "signature=%llu" in updater,
        "too-short terminal record":
            "decision=too_short" in updater,
        "persistent update counter":
            "_diagnostic_update_counter" in header,
        "exact integer signature parsing":
            '"signature",' in analyzer and "INTEGER_FIELDS" in analyzer,
        "sign correction retained":
            "PO_EKF_SIGN_FIX_V1" in updater,
        "numerical safety retained":
            "countNumericalReason" in updater,
        "chi-square gate retained":
            "chi2_multipler * threshold" in updater,
        "measurement compression retained":
            "measurement_compress_inplace" in updater,
        "EKF update retained":
            "StateHelper::EKFUpdate" in updater,
    }

    failed = False
    for label, passed in checks.items():
        print(f"{'PASS' if passed else 'FAIL'}: {label}")
        failed = failed or not passed

    if failed:
        return 1

    print("ALL PO OBSERVATION SIGNATURE SOURCE CHECKS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
