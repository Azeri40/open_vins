#!/usr/bin/env python3
"""Static verification for the PO quality diagnostic instrumentation."""
from __future__ import annotations

import argparse
from pathlib import Path

REQUIRED = [
    "PO_QUALITY_DIAGNOSTICS_V1",
    "[PO-QUALITY]",
    "feature->featid",
    "decision=build_reject",
    "emit_feature_quality(",
    '"chi2_reject"',
    '"accepted"',
    "residual_rms",
    "chi2_per_dof",
    "gate_limit",
]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--openvins", type=Path, required=True)
    args = parser.parse_args()
    path = args.openvins / "ov_msckf/src/update/UpdaterPOMSCKF.cpp"
    text = path.read_text(encoding="utf-8")

    missing = [token for token in REQUIRED if token not in text]
    if missing:
        for token in missing:
            print(f"MISSING: {token}")
        return 1

    if "StateHelper::EKFUpdate(" not in text:
        print("MISSING: existing EKF update")
        return 1
    if "UpdaterHelper::measurement_compress_inplace(" not in text:
        print("MISSING: existing measurement compression")
        return 1

    print("PASS: PO quality diagnostics are present")
    print("PASS: EKF update and compression anchors remain present")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
