#!/usr/bin/env python3
"""Summarize PO numerical-safety and gate decisions from a verbose log."""

from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path
import re


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("log", type=Path)
    args = parser.parse_args()

    text = args.log.read_text(
        encoding="utf-8",
        errors="replace",
    )

    decisions: Counter[str] = Counter()
    reasons: Counter[str] = Counter()
    summary = Counter()

    for line in text.splitlines():
        if "[PO-QUALITY]" in line:
            decision_match = re.search(
                r"\bdecision=([^\s]+)", line
            )
            reason_match = re.search(
                r"\bnumerical_reason=([^\s]+)", line
            )

            if decision_match:
                decisions[decision_match.group(1)] += 1

            if reason_match:
                reasons[reason_match.group(1)] += 1

        if (
            "[PO-MSCKF]" in line
            and "stage=ekf_update" in line
        ):
            for key, value in re.findall(
                r"\b("
                r"accepted|build_reject|numerical_reject|"
                r"num_base_depth|num_target_projection|"
                r"num_residual|num_jacobian|chi2_reject"
                r")=([0-9]+)",
                line,
            ):
                summary[key] += int(value)

    print(f"log: {args.log}")
    print()
    print("AGGREGATE UPDATE COUNTERS")
    print("-------------------------")

    for key in (
        "accepted",
        "build_reject",
        "numerical_reject",
        "num_base_depth",
        "num_target_projection",
        "num_residual",
        "num_jacobian",
        "chi2_reject",
    ):
        print(f"{key}: {summary[key]}")

    print()
    print("FEATURE DECISIONS")
    print("-----------------")
    for key, value in sorted(decisions.items()):
        print(f"{key}: {value}")

    print()
    print("NUMERICAL REASONS")
    print("-----------------")
    if not reasons:
        print("none")
    else:
        for key, value in sorted(reasons.items()):
            print(f"{key}: {value}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
