#!/usr/bin/env python3
"""Compare conventional MSCKF and PO decisions on exact common tracks."""
from __future__ import annotations

import argparse
import csv
from collections import Counter, defaultdict
from pathlib import Path


def load_rows(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def key(row: dict[str, str]) -> tuple[str, str]:
    return row.get("feature", ""), row.get("signature", "")


def count_duplicates(rows: list[dict[str, str]]) -> int:
    counts = Counter(key(row) for row in rows)
    return sum(1 for value in counts.values() if value > 1)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("msckf_csv", type=Path)
    parser.add_argument("po_csv", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()

    msckf_rows = load_rows(args.msckf_csv)
    po_rows = load_rows(args.po_csv)

    msckf_duplicates = count_duplicates(msckf_rows)
    po_duplicates = count_duplicates(po_rows)

    if msckf_duplicates or po_duplicates:
        raise SystemExit(
            "Duplicate (feature, signature) keys detected: "
            f"MSCKF={msckf_duplicates}, PO={po_duplicates}"
        )

    msckf = {key(row): row for row in msckf_rows}
    po = {key(row): row for row in po_rows}
    common_keys = sorted(set(msckf) & set(po))

    cross = Counter(
        (
            msckf[item].get("decision", "missing"),
            po[item].get("decision", "missing"),
        )
        for item in common_keys
    )

    msckf_decisions = sorted({decision[0] for decision in cross})
    po_decisions = sorted({decision[1] for decision in cross})

    args.output_dir.mkdir(parents=True, exist_ok=True)

    common_csv = args.output_dir / "common_track_decisions.csv"
    fields = [
        "feature", "signature",
        "msckf_decision", "msckf_reason",
        "po_decision", "po_reason", "po_numerical_reason",
        "msckf_observations", "po_observations",
        "msckf_first_ts", "msckf_last_ts",
        "po_first_ts", "po_last_ts",
        "msckf_depth", "po_depth",
        "msckf_residual_rms", "po_residual_rms",
        "msckf_chi2_per_dof", "po_chi2_per_dof",
    ]

    with common_csv.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for item in common_keys:
            base = msckf[item]
            pose = po[item]
            writer.writerow({
                "feature": item[0],
                "signature": item[1],
                "msckf_decision": base.get("decision", ""),
                "msckf_reason": base.get("reason", ""),
                "po_decision": pose.get("decision", ""),
                "po_reason": pose.get("reason", ""),
                "po_numerical_reason": pose.get("numerical_reason", ""),
                "msckf_observations": base.get("observations", ""),
                "po_observations": pose.get("observations", ""),
                "msckf_first_ts": base.get("first_ts", ""),
                "msckf_last_ts": base.get("last_ts", ""),
                "po_first_ts": pose.get("first_ts", ""),
                "po_last_ts": pose.get("last_ts", ""),
                "msckf_depth": base.get("depth", ""),
                "po_depth": pose.get("depth", ""),
                "msckf_residual_rms": base.get("residual_rms", ""),
                "po_residual_rms": pose.get("residual_rms", ""),
                "msckf_chi2_per_dof": base.get("chi2_per_dof", ""),
                "po_chi2_per_dof": pose.get("chi2_per_dof", ""),
            })

    lines: list[str] = []
    lines.append(f"MSCKF rows: {len(msckf_rows)}")
    lines.append(f"PO rows: {len(po_rows)}")
    lines.append(f"Exact common (feature, signature) tracks: {len(common_keys)}")
    lines.append(
        "MSCKF exact-match coverage: "
        f"{100.0 * len(common_keys) / len(msckf_rows):.2f}%"
        if msckf_rows else "MSCKF exact-match coverage: n/a"
    )
    lines.append(
        "PO exact-match coverage: "
        f"{100.0 * len(common_keys) / len(po_rows):.2f}%"
        if po_rows else "PO exact-match coverage: n/a"
    )
    lines.append("")
    lines.append("CONVENTIONAL DECISION x PO DECISION")
    lines.append("-----------------------------------")

    header = ["MSCKF \\ PO", *po_decisions, "row_total"]
    widths = [max(12, len(value)) for value in header]

    table_rows: list[list[str]] = []
    for msckf_decision in msckf_decisions:
        values = [
            str(cross[(msckf_decision, po_decision)])
            for po_decision in po_decisions
        ]
        total = sum(int(value) for value in values)
        row = [msckf_decision, *values, str(total)]
        table_rows.append(row)
        widths = [
            max(width, len(value))
            for width, value in zip(widths, row)
        ]

    column_totals = [
        sum(cross[(msckf_decision, po_decision)]
            for msckf_decision in msckf_decisions)
        for po_decision in po_decisions
    ]
    total_row = ["column_total", *map(str, column_totals), str(len(common_keys))]
    widths = [max(width, len(value)) for width, value in zip(widths, total_row)]

    def format_row(values: list[str]) -> str:
        return " | ".join(value.rjust(width) for value, width in zip(values, widths))

    lines.append(format_row(header))
    lines.append("-+-".join("-" * width for width in widths))
    for row in table_rows:
        lines.append(format_row(row))
    lines.append("-+-".join("-" * width for width in widths))
    lines.append(format_row(total_row))

    lines.append("")
    lines.append("KEY INTERSECTIONS")
    lines.append("-----------------")
    requested = [
        ("triangulation_fail", "accepted"),
        ("triangulation_fail", "chi2_reject"),
        ("triangulation_fail", "numerical_reject"),
        ("refinement_fail", "accepted"),
        ("refinement_fail", "chi2_reject"),
        ("chi2_reject", "chi2_reject"),
        ("accepted", "accepted"),
        ("accepted", "chi2_reject"),
        ("accepted", "numerical_reject"),
    ]
    for pair in requested:
        lines.append(f"{pair[0]} -> {pair[1]}: {cross[pair]}")

    summary = "\n".join(lines) + "\n"
    summary_path = args.output_dir / "common_track_summary.txt"
    summary_path.write_text(summary, encoding="utf-8")
    print(summary, end="")
    print(f"CSV: {common_csv}")
    print(f"Summary: {summary_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
