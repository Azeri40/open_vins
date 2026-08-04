#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import math
import re
from collections import Counter
from pathlib import Path

TOKEN_RE = re.compile(r"([A-Za-z_][A-Za-z0-9_]*)=([^\s]+)")


def parse_value(value: str):
    lower = value.lower()
    if lower in {"nan", "+nan", "-nan"}:
        return math.nan
    if lower in {"inf", "+inf", "infinity", "+infinity"}:
        return math.inf
    if lower in {"-inf", "-infinity"}:
        return -math.inf
    try:
        if any(ch in value for ch in ".eE"):
            return float(value)
        return int(value)
    except ValueError:
        return value


def parse_tokens(line: str) -> dict[str, object]:
    return {
        key: parse_value(value.rstrip(","))
        for key, value in TOKEN_RE.findall(line)
    }


def quantile(values: list[float], q: float) -> float:
    values = sorted(v for v in values if math.isfinite(v))
    if not values:
        return math.nan
    if len(values) == 1:
        return values[0]
    position = (len(values) - 1) * q
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return values[lower]
    weight = position - lower
    return values[lower] * (1.0 - weight) + values[upper] * weight


def describe(records: list[dict[str, object]], field: str) -> str:
    values = []
    for record in records:
        value = record.get(field)
        if isinstance(value, (int, float)) and math.isfinite(float(value)):
            values.append(float(value))
    if not values:
        return f"{field}: n=0"
    return (
        f"{field}: n={len(values)} "
        f"p10={quantile(values, 0.10):.6g} "
        f"median={quantile(values, 0.50):.6g} "
        f"p90={quantile(values, 0.90):.6g} "
        f"p99={quantile(values, 0.99):.6g} "
        f"max={max(values):.6g}"
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("log", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()

    text = args.log.read_text(encoding="utf-8", errors="replace")
    features: list[dict[str, object]] = []
    updates: list[dict[str, object]] = []

    for line in text.splitlines():
        if "[MSCKF-QUALITY]" in line:
            features.append(parse_tokens(line))
        elif "[MSCKF-DIAG]" in line:
            updates.append(parse_tokens(line))

    args.output_dir.mkdir(parents=True, exist_ok=True)

    feature_fields = [
        "update", "timestamp", "feature", "decision", "reason",
        "observations", "cameras", "first_ts", "last_ts", "signature",
        "depth", "residual_rms", "chi2", "dof", "chi2_per_dof",
        "threshold",
    ]
    with (args.output_dir / "msckf_feature_decisions.csv").open(
        "w", newline="", encoding="utf-8"
    ) as handle:
        writer = csv.DictWriter(handle, fieldnames=feature_fields)
        writer.writeheader()
        for record in features:
            writer.writerow({field: record.get(field, "") for field in feature_fields})

    update_fields = [
        "update", "timestamp", "stage", "input", "too_short",
        "triangulation_fail", "refinement_fail", "chi2_reject",
        "accepted", "raw_rows", "compressed_rows", "accounting_delta",
        "accounting_ok", "ekf",
    ]
    with (args.output_dir / "msckf_update_summaries.csv").open(
        "w", newline="", encoding="utf-8"
    ) as handle:
        writer = csv.DictWriter(handle, fieldnames=update_fields)
        writer.writeheader()
        for record in updates:
            writer.writerow({field: record.get(field, "") for field in update_fields})

    decisions = Counter(str(record.get("decision", "missing")) for record in features)
    reasons = Counter(str(record.get("reason", "missing")) for record in features)
    accounting_failures = [
        record for record in updates
        if int(record.get("accounting_ok", 0)) != 1
    ]

    lines = [
        f"log: {args.log}",
        f"feature records: {len(features)}",
        f"update summaries: {len(updates)}",
        "",
        "TERMINAL DECISIONS",
        "------------------",
    ]
    for key, value in sorted(decisions.items()):
        lines.append(f"{key}: {value}")

    lines.extend(["", "FAILURE/DECISION REASONS", "------------------------"])
    for key, value in sorted(reasons.items()):
        lines.append(f"{key}: {value}")

    lines.extend([
        "",
        "ACCOUNTING",
        "----------",
        f"updates with accounting failure: {len(accounting_failures)}",
    ])
    if accounting_failures:
        for record in accounting_failures[:20]:
            lines.append(
                f"update={record.get('update')} "
                f"timestamp={record.get('timestamp')} "
                f"delta={record.get('accounting_delta')}"
            )

    for decision in (
        "accepted", "chi2_reject", "triangulation_fail", "refinement_fail"
    ):
        subset = [record for record in features if record.get("decision") == decision]
        lines.extend([
            "",
            decision.upper(),
            "-" * len(decision),
            f"records: {len(subset)}",
            describe(subset, "observations"),
            describe(subset, "depth"),
            describe(subset, "residual_rms"),
            describe(subset, "chi2_per_dof"),
        ])

    summary = "\n".join(lines) + "\n"
    (args.output_dir / "msckf_diagnostic_summary.txt").write_text(
        summary, encoding="utf-8"
    )
    print(summary, end="")
    print(f"CSV features: {args.output_dir / 'msckf_feature_decisions.csv'}")
    print(f"CSV updates:  {args.output_dir / 'msckf_update_summaries.csv'}")
    print(f"Summary:      {args.output_dir / 'msckf_diagnostic_summary.txt'}")

    return 1 if accounting_failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
