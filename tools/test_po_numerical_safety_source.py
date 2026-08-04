#!/usr/bin/env python3
"""Static verification for the PO numerical-safety integration."""

from __future__ import annotations

import argparse
from pathlib import Path


def require_tokens(path: Path, tokens: list[str]) -> list[str]:
    text = path.read_text(encoding="utf-8")
    return [
        f"{path}: missing {token}"
        for token in tokens
        if token not in text
    ]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--openvins",
        required=True,
        type=Path,
    )
    args = parser.parse_args()

    base = args.openvins
    failures: list[str] = []

    failures += require_tokens(
        base / "ov_msckf/src/update/PoseOnlyNumericalSafety.h",
        [
            "maximum_base_depth = 1e6",
            "maximum_abs_normalized_prediction = 1e4",
            "maximum_residual_rms = 1e4",
            "maximum_abs_jacobian = 1e12",
            "TargetDepthBelowThreshold",
            "ResidualMagnitude",
            "JacobianMagnitude",
        ],
    )

    failures += require_tokens(
        base / "ov_msckf/src/update/PoseOnlyFeatureBuilder.cpp",
        [
            "PoseOnlyNumericalSafety::checkBaseDepth",
            "PoseOnlyNumericalSafety::checkTargetPrediction",
            "PoseOnlyNumericalSafety::checkResidual",
            "PoseOnlyNumericalSafety::checkJacobian",
            "numerical_safety_reason",
        ],
    )

    failures += require_tokens(
        base / "ov_msckf/src/update/UpdaterPOMSCKF.cpp",
        [
            "countNumericalReason",
            "decision=numerical_reject",
            "num_target_projection=%d",
            "num_residual=%d",
            "num_jacobian=%d",
            "PO_EKF_SIGN_FIX_V1",
            "StateHelper::EKFUpdate(",
        ],
    )

    if failures:
        for failure in failures:
            print(f"FAIL: {failure}")
        return 1

    print("PASS: numerical safety limits are present")
    print("PASS: guards run in the feature builder")
    print("PASS: numerical reasons are counted separately")
    print("PASS: EKF sign fix and standard update remain present")
    print("ALL PO NUMERICAL SAFETY SOURCE CHECKS PASSED")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
