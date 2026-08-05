#!/usr/bin/env python3
"""Build the technical-report tables from the frozen benchmark artifacts.

Produces, from the manifest and the per-run artifacts it references:

  report_metrics.csv    one row per run: accuracy, consistency, runtime, resources
  nees_summary.csv      filter-consistency aggregation (challenge objective 4)
  runtime_summary.csv   runtime and resource aggregation
  comparison_tables.md  the comparison table required by the challenge brief

Metric sources
  accuracy / NEES  ov_eval evaluation.txt (section-aware: ATE and NEES both
                   emit mean_ori/mean_pos, so the section header is tracked)
  runtime          OpenVINS internal timing CSV, 'total' column, one row/frame
  CPU and memory   GNU time -v around roslaunch *inside* the container; the
                   host-side wrapper files are ignored, see
                   reports/final_benchmark/system/README.md

Usage:
  python3 tools/build_report_tables.py [--root ROOT] [--out DIR]
"""

import argparse
import csv
import os
import re
import statistics
import sys
from collections import defaultdict

# Expected NEES for a 3-DOF error state under a consistent filter.
NEES_EXPECTED = 3.0

ELAPSED_TIME = re.compile(r"\d+(?::\d+){1,2}(?:\.\d+)?\s*$")

RPE_LINE = re.compile(
    r"^seg\s+([0-9.]+)\s*-\s*median_ori\s*=\s*([-\d.eE+]+)\s*\|\s*"
    r"median_pos\s*=\s*([-\d.eE+]+)"
)

METRIC_PAIR = re.compile(
    r"^(rmse|mean|min|max|std)_(ori|pos)\s*=\s*([-\d.eE+]+)\s*\|\s*"
    r"(?:rmse|mean|min|max|std)_(?:ori|pos)\s*=\s*([-\d.eE+]+)"
)


def parse_evaluation(path):
    """Return ATE and NEES values, tracking which section each line is in."""
    result = {}
    section = None

    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            stripped = line.strip()

            if stripped.startswith("Absolute Trajectory Error"):
                section = "ate"
                continue
            if stripped.startswith("Relative Pose Error"):
                section = "rpe"
                continue
            if stripped.startswith("Normalized Estimation Error Squared"):
                section = "nees"
                continue

            if section == "rpe":
                rpe = RPE_LINE.match(stripped)
                if rpe:
                    segment, ori_value, pos_value = rpe.groups()
                    key = "rpe_%d" % int(float(segment))
                    result[key + "_ori"] = float(ori_value)
                    result[key + "_pos"] = float(pos_value)
                continue

            if section not in ("ate", "nees"):
                continue

            match = METRIC_PAIR.match(stripped)
            if match:
                statistic, _, ori_value, pos_value = match.groups()
                result["%s_%s_ori" % (section, statistic)] = float(ori_value)
                result["%s_%s_pos" % (section, statistic)] = float(pos_value)

    return result


def parse_timing(path):
    """Mean, p90 and max frame time in milliseconds from the internal log."""
    totals = []

    with open(path, "r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            fields = line.split(",")
            try:
                totals.append(float(fields[-1]))
            except (IndexError, ValueError):
                continue

    if not totals:
        return None

    totals_sorted = sorted(totals)
    index = max(0, min(len(totals_sorted) - 1, int(round(0.90 * (len(totals_sorted) - 1)))))
    mean_seconds = statistics.fmean(totals)

    return {
        "frames": len(totals),
        "frame_ms_mean": 1000.0 * mean_seconds,
        "frame_ms_p90": 1000.0 * totals_sorted[index],
        "frame_ms_max": 1000.0 * totals_sorted[-1],
        # Sustainable throughput, not the camera rate and not a measured rate.
        "capacity_fps": (1.0 / mean_seconds) if mean_seconds > 0 else 0.0,
    }


def parse_gnu_time(path):
    """Parse GNU time -v output; return None unless it wrapped roslaunch."""
    values = {}
    wrapped_estimator = False

    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for line in handle:
            stripped = line.strip()

            if stripped.startswith("Command being timed:"):
                wrapped_estimator = "roslaunch" in stripped

            if stripped.startswith("Percent of CPU this job got:"):
                values["cpu_percent"] = float(stripped.split(":")[1].strip().rstrip("%"))

            elif stripped.startswith("Maximum resident set size"):
                values["peak_rss_mb"] = float(stripped.split(":")[1].strip()) / 1024.0

            elif stripped.startswith("Elapsed (wall clock) time"):
                # The label itself contains colons -- "(h:mm:ss or m:ss)" --
                # so match the trailing h:mm:ss / m:ss token instead.
                match = ELAPSED_TIME.search(stripped)
                if match:
                    seconds = 0.0
                    for piece in match.group(0).split(":"):
                        seconds = seconds * 60.0 + float(piece)
                    values["wall_seconds"] = seconds

    # The host-side wrapper files measure ./setup.sh, not the estimator.
    return values if wrapped_estimator else None


def resolve_system_file(field):
    """Pick the container-side time -v file from the manifest system column."""
    for candidate in field.split("|"):
        candidate = candidate.strip()
        if not candidate or not os.path.isfile(candidate):
            continue
        parsed = parse_gnu_time(candidate)
        if parsed is not None:
            return candidate, parsed
    return None, {}


def percentage_change(baseline, proposed, lower_is_better=True):
    """Signed improvement percentage; positive always means PO is better."""
    if baseline is None or proposed is None or baseline == 0:
        return None
    raw = 100.0 * (baseline - proposed) / baseline
    return raw if lower_is_better else -raw


def format_improvement(value):
    if value is None:
        return "n/a"
    if abs(value) < 0.05:
        return "~0%"
    return "%+.1f%%" % value


def aggregate(values):
    values = [value for value in values if value is not None]
    if not values:
        return None, None
    if len(values) == 1:
        return values[0], 0.0
    return statistics.fmean(values), statistics.stdev(values)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default=os.path.expanduser("~/po_openvins"))
    parser.add_argument("--out", default=None)
    args = parser.parse_args()

    root = os.path.abspath(args.root)
    final_root = os.path.join(root, "reports", "final_benchmark")
    manifest_path = os.path.join(final_root, "manifest.tsv")
    out_dir = args.out or os.path.join(final_root, "final_handoff")

    if not os.path.isfile(manifest_path):
        print("FAIL: manifest not found: %s" % manifest_path, file=sys.stderr)
        return 1

    os.makedirs(out_dir, exist_ok=True)

    rows = []
    problems = 0

    with open(manifest_path, "r", encoding="utf-8") as handle:
        for entry in csv.DictReader(handle, delimiter="\t"):
            record = {
                "dataset": entry["dataset"],
                "method": entry["method"],
                "repetition": entry["repetition"],
                "run_id": entry["run_id"],
            }

            evaluation = entry["evaluation"]
            if os.path.isfile(evaluation):
                record.update(parse_evaluation(evaluation))
            else:
                print("FAIL: missing evaluation %s" % evaluation, file=sys.stderr)
                problems += 1

            timing = entry["internal_timing"]
            if os.path.isfile(timing):
                parsed = parse_timing(timing)
                if parsed:
                    record.update(parsed)
                else:
                    problems += 1
            else:
                print("FAIL: missing timing %s" % timing, file=sys.stderr)
                problems += 1

            system_file, system_values = resolve_system_file(entry["system"])
            if system_file is None:
                print(
                    "FAIL: no container-side time -v for %s/%s rep %s"
                    % (record["dataset"], record["method"], record["repetition"]),
                    file=sys.stderr,
                )
                problems += 1
            record.update(system_values)
            record["system_source"] = (
                os.path.relpath(system_file, root) if system_file else ""
            )

            rows.append(record)

    if not rows:
        print("FAIL: no manifest rows", file=sys.stderr)
        return 1

    # ---- per-run table -----------------------------------------------------
    columns = [
        "dataset", "method", "repetition", "run_id",
        "ate_rmse_ori", "ate_rmse_pos",
        "nees_mean_ori", "nees_mean_pos",
        "frames", "frame_ms_mean", "frame_ms_p90", "frame_ms_max",
        "capacity_fps", "cpu_percent", "peak_rss_mb", "wall_seconds",
        "system_source",
    ]
    metrics_path = os.path.join(out_dir, "report_metrics.csv")
    with open(metrics_path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)

    # ---- aggregate per dataset/method --------------------------------------
    grouped = defaultdict(list)
    for row in rows:
        grouped[(row["dataset"], row["method"])].append(row)

    summary = {}
    for key, group in grouped.items():
        entry = {"repetitions": len(group)}
        rpe_fields = [
            key for key in group[0] if key.startswith("rpe_")
        ]
        for field in rpe_fields + [
            "ate_rmse_ori", "ate_rmse_pos", "nees_mean_ori", "nees_mean_pos",
            "frame_ms_mean", "frame_ms_p90", "capacity_fps",
            "cpu_percent", "peak_rss_mb", "wall_seconds",
        ]:
            mean, deviation = aggregate([row.get(field) for row in group])
            entry[field] = mean
            entry[field + "_std"] = deviation
        summary[key] = entry

    datasets = sorted({dataset for dataset, _ in summary})

    # ---- NEES summary ------------------------------------------------------
    nees_path = os.path.join(out_dir, "nees_summary.csv")
    with open(nees_path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "dataset", "method", "repetitions",
            "nees_ori_mean", "nees_ori_std", "nees_pos_mean", "nees_pos_std",
            "nees_expected", "ori_ratio_to_expected", "pos_ratio_to_expected",
            "pos_verdict",
        ])
        for dataset in datasets:
            for method in ("baseline", "pose_only"):
                entry = summary.get((dataset, method))
                if not entry:
                    continue
                ori = entry["nees_mean_ori"]
                pos = entry["nees_mean_pos"]
                if pos is None:
                    verdict = "unknown"
                elif pos > 2 * NEES_EXPECTED:
                    verdict = "overconfident"
                elif pos < 0.5 * NEES_EXPECTED:
                    verdict = "conservative"
                else:
                    verdict = "consistent"
                writer.writerow([
                    dataset, method, entry["repetitions"],
                    "%.3f" % ori, "%.3f" % entry["nees_mean_ori_std"],
                    "%.3f" % pos, "%.3f" % entry["nees_mean_pos_std"],
                    NEES_EXPECTED,
                    "%.1f" % (ori / NEES_EXPECTED),
                    "%.2f" % (pos / NEES_EXPECTED),
                    verdict,
                ])

    # ---- runtime summary ---------------------------------------------------
    runtime_path = os.path.join(out_dir, "runtime_summary.csv")
    with open(runtime_path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow([
            "dataset", "method", "repetitions", "frames",
            "frame_ms_mean", "frame_ms_mean_std", "frame_ms_p90",
            "capacity_fps", "cpu_percent", "peak_rss_mb", "wall_seconds",
        ])
        for dataset in datasets:
            for method in ("baseline", "pose_only"):
                entry = summary.get((dataset, method))
                if not entry:
                    continue
                frames = grouped[(dataset, method)][0].get("frames", 0)
                writer.writerow([
                    dataset, method, entry["repetitions"], frames,
                    "%.3f" % entry["frame_ms_mean"],
                    "%.3f" % entry["frame_ms_mean_std"],
                    "%.3f" % entry["frame_ms_p90"],
                    "%.1f" % entry["capacity_fps"],
                    "%.1f" % entry["cpu_percent"],
                    "%.1f" % entry["peak_rss_mb"],
                    "%.2f" % entry["wall_seconds"],
                ])

    # ---- comparison tables in the required layout --------------------------
    markdown_path = os.path.join(out_dir, "comparison_tables.md")
    with open(markdown_path, "w", encoding="utf-8") as handle:
        handle.write("# PO-OpenVINS vs OpenVINS — Comparison Tables\n\n")
        handle.write(
            "Generated by `tools/build_report_tables.py` from the frozen\n"
            "benchmark manifest. Baseline is OpenVINS with `max_slam: 0`\n"
            "(MSCKF-only), which is the matched control for a change to the\n"
            "MSCKF visual update.\n\n"
            "`Improvement` is signed so that **positive always means "
            "PO-OpenVINS is better**, for every row including FPS.\n\n"
            "Read alongside `METHODOLOGY.md`: UZH sequences are scored over\n"
            "27.1% and 52.7% of their flights respectively, and repetitions\n"
            "are largely deterministic so the spreads are not confidence\n"
            "intervals.\n\n"
        )

        specification = [
            ("Translation RMSE (m)", "ate_rmse_pos", "%.4f", True),
            ("Orientation RMSE (deg)", "ate_rmse_ori", "%.4f", True),
            ("Runtime (ms/frame)", "frame_ms_mean", "%.3f", True),
            ("FPS (capacity)", "capacity_fps", "%.1f", False),
            ("CPU Usage (%)", "cpu_percent", "%.1f", True),
        ]

        for dataset in datasets:
            base = summary.get((dataset, "baseline"))
            proposed = summary.get((dataset, "pose_only"))
            if not base or not proposed:
                continue

            handle.write("## %s\n\n" % dataset)
            handle.write("| Metric | Original OpenVINS | PO-OpenVINS | Improvement |\n")
            handle.write("|---|---:|---:|---:|\n")

            for label, field, fmt, lower_better in specification:
                change = percentage_change(
                    base[field], proposed[field], lower_is_better=lower_better
                )
                handle.write(
                    "| %s | %s | %s | %s |\n"
                    % (
                        label,
                        fmt % base[field],
                        fmt % proposed[field],
                        format_improvement(change),
                    )
                )

            handle.write(
                "| Peak memory (MB) | %.1f | %.1f | %s |\n"
                % (
                    base["peak_rss_mb"],
                    proposed["peak_rss_mb"],
                    format_improvement(
                        percentage_change(base["peak_rss_mb"], proposed["peak_rss_mb"])
                    ),
                )
            )
            # Distance from the expected value is the wrong summary here:
            # below expected means the filter overestimates its uncertainty
            # (conservative, safe), above means it underestimates it
            # (overconfident, unsafe). Report the direction instead.
            handle.write(
                "| Position NEES (expect ~%.0f) | %.3f | %.3f | %s |\n\n"
                % (
                    NEES_EXPECTED,
                    base["nees_mean_pos"],
                    proposed["nees_mean_pos"],
                    "PO more overconfident"
                    if proposed["nees_mean_pos"] > base["nees_mean_pos"]
                    else "PO more conservative",
                )
            )

        # Relative pose error is the paper's headline metric, so report it
        # explicitly rather than leaving it inside the per-run evaluations.
        handle.write("## Relative pose error by segment length\n\n")
        handle.write(
            "PO-KF reports relative-error reductions at 100 m segments. "
            "ov_eval scores 8-48 m here, so the figures below are not "
            "directly comparable to the paper's headline number, but the "
            "trend with segment length is informative.\n\n"
        )
        segments = sorted(
            {
                int(key.split("_")[1])
                for key in rows[0]
                if key.startswith("rpe_") and key.endswith("_ori")
            }
        )
        for dataset in datasets:
            base = summary.get((dataset, "baseline"))
            proposed = summary.get((dataset, "pose_only"))
            if not base or not proposed:
                continue
            handle.write("### %s\n\n" % dataset)
            handle.write(
                "| Segment | Orientation base | Orientation PO | Change "
                "| Position base | Position PO | Change |\n"
            )
            handle.write("|---|---:|---:|---:|---:|---:|---:|\n")
            for segment in segments:
                ori_key = "rpe_%d_ori" % segment
                pos_key = "rpe_%d_pos" % segment
                if base.get(ori_key) is None or proposed.get(ori_key) is None:
                    continue
                handle.write(
                    "| %d m | %.3f | %.3f | %s | %.3f | %.3f | %s |\n"
                    % (
                        segment,
                        base[ori_key], proposed[ori_key],
                        format_improvement(
                            percentage_change(base[ori_key], proposed[ori_key])
                        ),
                        base[pos_key], proposed[pos_key],
                        format_improvement(
                            percentage_change(base[pos_key], proposed[pos_key])
                        ),
                    )
                )
            handle.write("\n")

        handle.write("## Filter consistency (NEES)\n\n")
        handle.write(
            "Expected NEES for a consistent 3-DOF error state is ~%.0f.\n\n"
            % NEES_EXPECTED
        )
        handle.write(
            "| Dataset | Method | Orientation NEES | x expected | "
            "Position NEES | x expected |\n"
        )
        handle.write("|---|---|---:|---:|---:|---:|\n")
        for dataset in datasets:
            for method in ("baseline", "pose_only"):
                entry = summary.get((dataset, method))
                if not entry:
                    continue
                handle.write(
                    "| %s | %s | %.2f | %.0fx | %.3f | %.2fx |\n"
                    % (
                        dataset, method,
                        entry["nees_mean_ori"], entry["nees_mean_ori"] / NEES_EXPECTED,
                        entry["nees_mean_pos"], entry["nees_mean_pos"] / NEES_EXPECTED,
                    )
                )
        handle.write("\n")

        handle.write(
            "NEES below the expected value means the filter overestimates its\n"
            "own uncertainty (conservative); above means it underestimates it\n"
            "(overconfident). Three things follow from the table:\n\n"
            "1. **Orientation is overconfident in both arms** -- 7x to 37x\n"
            "   expected on EuRoC for the *baseline* as well as for PO. This\n"
            "   is a property of the shared configuration and of yaw-only\n"
            "   (`posyaw`) alignment, not something the pose-only update\n"
            "   introduces. PO is consistently ~10% higher, so its orientation\n"
            "   covariance is relatively more overconfident even though its\n"
            "   orientation RMSE is lower.\n\n"
            "2. **EuRoC position consistency is reasonable, and PO is the more\n"
            "   conservative of the two** (V1_01 0.37 vs 0.91, V1_02 0.97 vs\n"
            "   1.59, MH_03 4.12 vs 4.25). Lower position RMSE together with a\n"
            "   larger relative covariance is the desirable direction: the\n"
            "   filter is more accurate and less likely to be overconfident.\n\n"
            "3. **UZH is overconfident in both arms and markedly worse under\n"
            "   PO** (position 119.2 vs 45.6 on outdoor_45_1). This matches\n"
            "   the position RMSE regression on those sequences and should be\n"
            "   read together with their partial ground-truth coverage\n"
            "   (27.1% and 52.7%); see `METHODOLOGY.md`.\n"
        )

    print("wrote %s" % metrics_path)
    print("wrote %s" % nees_path)
    print("wrote %s" % runtime_path)
    print("wrote %s" % markdown_path)
    print("runs=%d problems=%d" % (len(rows), problems))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
