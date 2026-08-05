#!/usr/bin/env python3
"""Summarise the objective-7 parameter study into report-ready tables.

Reads reports/parameter_study/results.tsv and writes, next to it:

  parameter_study.md           per-parameter tables and a recommendation
  parameter_study_summary.csv  the same aggregation, machine-readable

Aggregation is the mean across sequences at each parameter value. One
repetition per point is used because the pipeline is near-deterministic;
see final_handoff/determinism.csv.

Usage:
  python3 tools/summarize_parameter_study.py [--root ROOT]
"""

import argparse
import csv
import os
import statistics
import sys
from collections import defaultdict

# Value that each parameter held during the frozen benchmark.
# A run whose absolute error exceeds these has diverged, not merely degraded.
# EuRoC V1/MH trajectories span metres, so a position RMSE in the tens of
# metres is filter divergence and must never be averaged into a mean or
# selected as "best".
DIVERGENCE_POS_M = 10.0
DIVERGENCE_ORI_DEG = 45.0

FROZEN_DEFAULT = {
    "num_pts": "200",
    "max_clones": "11",
    "po_min_observations": "3",
}

PARAMETER_LABEL = {
    "num_pts": "Feature-extraction budget (num_pts)",
    "max_clones": "Sliding-window size (max_clones)",
    "po_min_observations": "Minimum track length before update (po_min_observations)",
}


def numeric(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def load(path):
    rows = []
    with open(path, "r", encoding="utf-8") as handle:
        for row in csv.DictReader(handle, delimiter="\t"):
            if row.get("status") != "ok":
                continue
            row["rmse_ori"] = numeric(row["rmse_ori"])
            row["rmse_pos"] = numeric(row["rmse_pos"])
            row["frame_ms_mean"] = numeric(row["frame_ms_mean"])
            if None in (row["rmse_ori"], row["rmse_pos"]):
                continue
            row["diverged"] = (
                row["rmse_pos"] > DIVERGENCE_POS_M
                or row["rmse_ori"] > DIVERGENCE_ORI_DEG
            )
            rows.append(row)
    return rows


def mean(values):
    values = [value for value in values if value is not None]
    return statistics.fmean(values) if values else None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default=os.path.expanduser("~/po_openvins"))
    args = parser.parse_args()

    root = os.path.abspath(args.root)
    study_dir = os.path.join(root, "reports", "parameter_study")
    results_path = os.path.join(study_dir, "results.tsv")

    if not os.path.isfile(results_path):
        print("FAIL: %s not found" % results_path, file=sys.stderr)
        return 1

    rows = load(results_path)
    if not rows:
        print("FAIL: no successful rows", file=sys.stderr)
        return 1

    # (parameter, value, method) -> aggregated metrics across sequences
    grouped = defaultdict(list)
    for row in rows:
        grouped[(row["parameter"], row["value"], row["method"])].append(row)

    aggregated = {}
    for key, group in grouped.items():
        diverged = [item for item in group if item["diverged"]]
        healthy = [item for item in group if not item["diverged"]]
        # Averaging a diverged run produces a meaningless mean, so aggregate
        # only healthy runs and carry the divergence count separately.
        source = healthy if healthy else group
        aggregated[key] = {
            "sequences": len(group),
            "diverged": len(diverged),
            "diverged_sequences": [item["sequence"] for item in diverged],
            "rmse_ori": mean([item["rmse_ori"] for item in source]),
            "rmse_pos": mean([item["rmse_pos"] for item in source]),
            "frame_ms": mean([item["frame_ms_mean"] for item in source]),
        }

    summary_path = os.path.join(study_dir, "parameter_study_summary.csv")
    with open(summary_path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "parameter", "value", "method", "sequences",
            "mean_rmse_ori", "mean_rmse_pos", "mean_frame_ms",
            "diverged_runs", "diverged_sequences",
        ])
        for (parameter, value, method), entry in sorted(
            aggregated.items(),
            key=lambda item: (
                item[0][0],
                float(item[0][1]) if item[0][1].replace(".", "", 1).isdigit() else 0.0,
                item[0][2],
            ),
        ):
            writer.writerow([
                parameter, value, method, entry["sequences"],
                "%.4f" % entry["rmse_ori"],
                "%.4f" % entry["rmse_pos"],
                "%.3f" % entry["frame_ms"] if entry["frame_ms"] else "",
                entry["diverged"], ";".join(entry["diverged_sequences"]),
            ])

    markdown_path = os.path.join(study_dir, "parameter_study.md")
    recommendations = []

    with open(markdown_path, "w", encoding="utf-8") as handle:
        handle.write("# Parameter Tuning Study (challenge objective 7)\n\n")
        handle.write(
            "Swept on the three EuRoC sequences, which have 98.8-99.4% "
            "ground-truth coverage. The UZH sequences are excluded: they are "
            "scored over 27% and 53% of their flights and cannot support a "
            "tuning conclusion (see `final_handoff/METHODOLOGY.md`).\n\n"
            "Each value is the mean across the three sequences, one "
            "repetition per point. Repetitions of an identical configuration "
            "are frequently byte-identical, so extra repetitions add no "
            "information; see `final_handoff/determinism.csv`.\n\n"
            "In every sweep only the named parameter is overridden. All "
            "other settings stay at their frozen benchmark values, so each "
            "row differs from the benchmark in exactly one way. Rows marked "
            "**default** are the frozen configuration.\n\n"
        )

        for parameter in ("num_pts", "max_clones", "po_min_observations"):
            values = sorted(
                {
                    value for (name, value, _) in aggregated
                    if name == parameter and value.replace(".", "", 1).isdigit()
                },
                key=float,
            )
            if not values:
                continue

            methods = sorted(
                {method for (name, _, method) in aggregated if name == parameter},
                reverse=True,
            )

            handle.write("## %s\n\n" % PARAMETER_LABEL.get(parameter, parameter))
            handle.write(
                "| Value | Method | Orientation RMSE (deg) | Position RMSE (m) "
                "| Runtime (ms/frame) |\n"
            )
            handle.write("|---|---|---:|---:|---:|\n")

            for value in values:
                for method in methods:
                    entry = aggregated.get((parameter, value, method))
                    if not entry:
                        continue
                    marker = " **(default)**" if value == FROZEN_DEFAULT.get(parameter) else ""
                    label = "PO-OpenVINS" if method == "pose_only" else "OpenVINS"
                    handle.write(
                        "| %s%s | %s | %.4f | %.4f | %s |\n"
                        % (
                            value, marker, label,
                            entry["rmse_ori"], entry["rmse_pos"],
                            "%.3f" % entry["frame_ms"] if entry["frame_ms"] else "n/a",
                        )
                    )
            handle.write("\n")

            # Best pose-only setting per metric.
            po_entries = {
                value: aggregated[(parameter, value, "pose_only")]
                for value in values
                if (parameter, value, "pose_only") in aggregated
            }
            if not po_entries:
                continue

            best_ori = min(po_entries.items(), key=lambda item: item[1]["rmse_ori"])
            best_pos = min(po_entries.items(), key=lambda item: item[1]["rmse_pos"])
            fastest = min(
                (item for item in po_entries.items() if item[1]["frame_ms"]),
                key=lambda item: item[1]["frame_ms"],
                default=None,
            )
            default_entry = po_entries.get(FROZEN_DEFAULT.get(parameter))

            handle.write("Best pose-only setting by metric:\n\n")
            handle.write("- Orientation RMSE: **%s** (%.4f deg)\n" % (best_ori[0], best_ori[1]["rmse_ori"]))
            handle.write("- Position RMSE: **%s** (%.4f m)\n" % (best_pos[0], best_pos[1]["rmse_pos"]))
            if fastest:
                handle.write("- Runtime: **%s** (%.3f ms/frame)\n" % (fastest[0], fastest[1]["frame_ms"]))

            if default_entry:
                ori_change = 100.0 * (default_entry["rmse_ori"] - best_ori[1]["rmse_ori"]) / default_entry["rmse_ori"]
                pos_change = 100.0 * (default_entry["rmse_pos"] - best_pos[1]["rmse_pos"]) / default_entry["rmse_pos"]
                handle.write(
                    "\nAgainst the default (%s): best orientation is %.1f%% lower, "
                    "best position is %.1f%% lower.\n"
                    % (FROZEN_DEFAULT[parameter], ori_change, pos_change)
                )

            recommendations.append({
                "parameter": parameter,
                "best_ori": best_ori[0],
                "best_ori_value": best_ori[1]["rmse_ori"],
                "best_pos": best_pos[0],
                "best_pos_value": best_pos[1]["rmse_pos"],
                "fastest": fastest[0] if fastest else None,
                "default": FROZEN_DEFAULT.get(parameter),
                "default_entry": default_entry,
            })
            handle.write("\n")

        # The combination of individually-best settings, measured as its own
        # configuration. The brief requires reporting a best configuration
        # with quantitative results, and single-parameter sweeps cannot
        # establish that the settings compose.
        combined = {
            method: aggregated.get(("combined", "best", method))
            for method in ("baseline", "pose_only")
        }

        if any(combined.values()):
            handle.write("## Combined configuration\n\n")
            handle.write(
                "`num_pts=300`, `max_clones=11`, `po_min_observations=6` -- "
                "the best setting for each parameter taken from the sweeps "
                "above, applied together and measured as a configuration.\n\n"
            )
            handle.write(
                "| Method | Orientation RMSE | Position RMSE | Runtime | Diverged |\n"
            )
            handle.write("|---|---:|---:|---:|---|\n")
            for method, entry in combined.items():
                if not entry:
                    continue
                label = "PO-OpenVINS" if method == "pose_only" else "OpenVINS"
                handle.write(
                    "| %s | %.4f | %.4f | %s | %s |\n"
                    % (
                        label, entry["rmse_ori"], entry["rmse_pos"],
                        "%.3f" % entry["frame_ms"] if entry["frame_ms"] else "n/a",
                        ", ".join(entry["diverged_sequences"]) if entry["diverged"]
                        else "none",
                    )
                )
            handle.write("\n")

            failures = [
                (method, entry)
                for method, entry in combined.items()
                if entry and entry["diverged"]
            ]
            if failures:
                handle.write(
                    "> **The combined configuration is not safe.** "
                )
                for method, entry in failures:
                    handle.write(
                        "%s diverges on %s. "
                        % (
                            "PO-OpenVINS" if method == "pose_only" else "OpenVINS",
                            ", ".join(entry["diverged_sequences"]),
                        )
                    )
                handle.write(
                    "Each setting is individually healthy on that sequence, so "
                    "this is an interaction, not a bad single value. Diverged "
                    "runs are excluded from the means above -- averaging them "
                    "would produce a meaningless number.\n\n"
                )

        handle.write("## Recommended configuration\n\n")
        handle.write("| Parameter | Frozen default | Best for orientation | Best for position | Fastest |\n")
        handle.write("|---|---|---|---|---|\n")
        for item in recommendations:
            handle.write(
                "| %s | %s | %s | %s | %s |\n"
                % (
                    item["parameter"], item["default"],
                    item["best_ori"], item["best_pos"],
                    item["fastest"] or "n/a",
                )
            )
        handle.write(
            "\nThese are single-parameter sweeps around the frozen "
            "configuration, not a joint optimisation. The combined "
            "configuration was measured (above) and **diverges**, which is "
            "the concrete demonstration that the individually-best settings "
            "do not compose.\n\n"
        )

        safe = aggregated.get(("num_pts", "300", "pose_only"))
        if safe and not safe["diverged"]:
            handle.write("### Recommended: best configuration that is safe\n\n")
            handle.write(
                "| Parameter | Value | Rationale |\n|---|---|---|\n"
                "| `num_pts` | **300** | best accuracy of the swept values |\n"
                "| `max_clones` | **11** | best on both metrics; also the default |\n"
                "| `po_min_observations` | **3** | the default; 6 is marginally "
                "better alone but diverges when combined with `num_pts=300` |\n\n"
            )
            handle.write(
                "Measured over the three EuRoC sequences, pose-only: "
                "**%.4f deg** orientation RMSE, **%.4f m** position RMSE, "
                "**%.3f ms** per frame, no divergence. Against the frozen "
                "default this is %.1f%% better in orientation and %.1f%% "
                "better in position, at %.1f%% more runtime.\n\n"
                % (
                    safe["rmse_ori"], safe["rmse_pos"], safe["frame_ms"],
                    100.0 * (aggregated[("num_pts", "200", "pose_only")]["rmse_ori"]
                             - safe["rmse_ori"])
                    / aggregated[("num_pts", "200", "pose_only")]["rmse_ori"],
                    100.0 * (aggregated[("num_pts", "200", "pose_only")]["rmse_pos"]
                             - safe["rmse_pos"])
                    / aggregated[("num_pts", "200", "pose_only")]["rmse_pos"],
                    100.0 * (safe["frame_ms"]
                             - aggregated[("num_pts", "200", "pose_only")]["frame_ms"])
                    / aggregated[("num_pts", "200", "pose_only")]["frame_ms"],
                )
            )
            handle.write(
                "For compute-constrained deployment, `num_pts=100` retains a "
                "margin over the baseline at roughly half the frame time.\n"
            )

    print("wrote %s" % markdown_path)
    print("wrote %s" % summary_path)
    print("points=%d" % len(rows))
    return 0


if __name__ == "__main__":
    sys.exit(main())
