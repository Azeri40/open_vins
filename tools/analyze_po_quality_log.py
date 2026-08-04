#!/usr/bin/env python3
"""Parse [PO-QUALITY] records and summarize feature geometry and gating."""
from __future__ import annotations

import argparse
import csv
import math
import re
import statistics
from collections import Counter
from pathlib import Path
from typing import Iterable

TOKEN = re.compile(r"([A-Za-z0-9_]+)=([^\s]+)")
INTEGER_FIELDS = {
    "update",
    "feature",
    "observations",
    "cameras",
    "signature",
    "targets",
    "base_i",
    "base_j",
    "base_i_cam",
    "base_j_cam",
    "dof",
}

NUMERIC_FIELDS = {
    "update",
    "timestamp",
    "feature",
    "observations",
    "cameras",
    "first_ts",
    "last_ts",
    "signature",
    "targets",
    "base_i",
    "base_j",
    "base_i_time",
    "base_j_time",
    "base_i_cam",
    "base_j_cam",
    "baseline",
    "parallax",
    "depth",
    "residual_rms",
    "chi2",
    "dof",
    "chi2_per_dof",
    "threshold",
    "gate_limit",
}


def parse_number(value: str):
    try:
        number = float(value)
    except ValueError:
        return value
    if number.is_integer() and not any(c in value.lower() for c in ".e"):
        return int(number)
    return number


def percentile(values: list[float], fraction: float) -> float:
    if not values:
        return math.nan
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    position = fraction * (len(ordered) - 1)
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def finite_values(rows: Iterable[dict], key: str) -> list[float]:
    values: list[float] = []
    for row in rows:
        value = row.get(key)
        if isinstance(value, (int, float)) and math.isfinite(float(value)):
            values.append(float(value))
    return values


def pearson(x: list[float], y: list[float]) -> float:
    if len(x) != len(y) or len(x) < 3:
        return math.nan
    mx = statistics.fmean(x)
    my = statistics.fmean(y)
    dx = [v - mx for v in x]
    dy = [v - my for v in y]
    denominator = math.sqrt(
        sum(v * v for v in dx) * sum(v * v for v in dy)
    )
    if denominator == 0.0:
        return math.nan
    return sum(a * b for a, b in zip(dx, dy)) / denominator


def describe(rows: list[dict], key: str) -> str:
    values = finite_values(rows, key)
    if not values:
        return f"{key}: no finite values"
    return (
        f"{key}: n={len(values)} mean={statistics.fmean(values):.6g} "
        f"p10={percentile(values, 0.10):.6g} "
        f"median={statistics.median(values):.6g} "
        f"p90={percentile(values, 0.90):.6g} "
        f"max={max(values):.6g}"
    )


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("log", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()

    if not args.log.is_file():
        raise SystemExit(f"Log does not exist: {args.log}")

    rows: list[dict] = []
    for line_number, line in enumerate(
        args.log.read_text(encoding="utf-8", errors="replace").splitlines(),
        start=1,
    ):
        if "[PO-QUALITY]" not in line:
            continue
        row: dict = {"line": line_number}
        for key, value in TOKEN.findall(line):
            if key in INTEGER_FIELDS:
                try:
                    row[key] = int(value)
                except ValueError:
                    row[key] = value
            elif key in NUMERIC_FIELDS:
                row[key] = parse_number(value)
            else:
                row[key] = value
        if "decision" in row:
            rows.append(row)

    if not rows:
        raise SystemExit(
            "No [PO-QUALITY] rows found. Run with VERBOSITY=ALL and the "
            "instrumented updater."
        )

    args.output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = args.output_dir / "po_quality_features.csv"
    summary_path = args.output_dir / "po_quality_summary.txt"

    fieldnames = sorted({key for row in rows for key in row})
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    counts = Counter(str(row.get("decision", "unknown")) for row in rows)
    built = [
        row for row in rows
        if row.get("decision") in {"accepted", "chi2_reject", "numerical_reject"}
        and "parallax" in row
    ]
    accepted = [row for row in rows if row.get("decision") == "accepted"]
    chi2_rejected = [row for row in rows if row.get("decision") == "chi2_reject"]

    lines: list[str] = []
    lines.append(f"log: {args.log}")
    lines.append(f"quality records: {len(rows)}")
    lines.append("decision counts:")
    for decision, count in sorted(counts.items()):
        lines.append(f"  {decision}: {count}")

    for label, subset in (
        ("ALL BUILT FEATURES", built),
        ("ACCEPTED", accepted),
        ("CHI2 REJECTED", chi2_rejected),
    ):
        lines.append("")
        lines.append(label)
        lines.append("-" * len(label))
        lines.append(f"records: {len(subset)}")
        for key in (
            "observations",
            "targets",
            "baseline",
            "parallax",
            "depth",
            "residual_rms",
            "chi2_per_dof",
        ):
            lines.append(describe(subset, key))

    correlation_rows = [
        row for row in built
        if all(
            isinstance(row.get(key), (int, float))
            and math.isfinite(float(row[key]))
            and float(row[key]) > 0.0
            for key in ("parallax", "baseline", "depth", "residual_rms", "chi2_per_dof")
        )
    ]
    lines.append("")
    lines.append("LOG-SCALE CORRELATIONS WITH CHI2/DOF")
    lines.append("------------------------------------")
    y = [math.log10(float(row["chi2_per_dof"])) for row in correlation_rows]
    for key in ("parallax", "baseline", "depth", "residual_rms"):
        x = [math.log10(float(row[key])) for row in correlation_rows]
        lines.append(f"corr(log10({key}), log10(chi2_per_dof)) = {pearson(x, y):.6f}")

    summary = "\n".join(lines) + "\n"
    summary_path.write_text(summary, encoding="utf-8")
    print(summary, end="")
    print(f"CSV:     {csv_path}")
    print(f"Summary: {summary_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
