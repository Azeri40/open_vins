#!/usr/bin/env python3
"""Compute the evaluation caveats that the accuracy tables do not show.

Two properties of the final benchmark are invisible in the RMSE tables and
would mislead a reader who only sees the summary CSVs:

1. Ground-truth coverage. ov_eval intersects the estimate with the ground
   truth (0.02 s tolerance, ResultTrajectory.cpp) and scores only the
   overlap. Where ground truth covers a fraction of the flight, the reported
   ATE describes that fraction, not the run.

2. Run-to-run determinism. The pipeline is deterministic enough that
   repetitions can be byte-identical, which makes the standard deviation in
   accuracy_summary.csv a statement about determinism rather than stability.

Usage:
  python3 tools/summarize_benchmark_caveats.py [--root ROOT] [--out DIR]
"""

import argparse
import bisect
import csv
import hashlib
import os
import sys
from collections import defaultdict

ASSOCIATION_TOLERANCE = 0.02  # seconds; matches ov_eval ResultTrajectory

TRUTH_LOCATIONS = {
    "V1_01_easy": "truths/V1_01_easy.txt",
    "V1_02_medium": "truths/V1_02_medium.txt",
    "MH_03_medium": "truths/MH_03_medium.txt",
    "outdoor_45_1": "truths_uzh/outdoor_45_1.txt",
    "outdoor_forward_1": "truths_uzh/outdoor_forward_1.txt",
}


def read_timestamps(path):
    """Return the first column of a whitespace-separated trajectory file."""
    stamps = []
    with open(path, "r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            try:
                stamps.append(float(line.split()[0]))
            except (IndexError, ValueError):
                continue
    return stamps


def count_associated(est_times, gt_times, tolerance=ASSOCIATION_TOLERANCE):
    """Count estimate poses with a ground-truth sample within tolerance."""
    if not gt_times:
        return 0

    associated = 0
    for stamp in est_times:
        index = bisect.bisect_left(gt_times, stamp)
        best = float("inf")
        for neighbour in (index - 1, index):
            if 0 <= neighbour < len(gt_times):
                best = min(best, abs(gt_times[neighbour] - stamp))
        if best <= tolerance:
            associated += 1
    return associated


def file_digest(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def load_manifest(path):
    rows = []
    with open(path, "r", encoding="utf-8") as handle:
        reader = csv.DictReader(handle, delimiter="\t")
        for row in reader:
            rows.append(row)
    return rows


def span(stamps):
    return (stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0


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
    rows = load_manifest(manifest_path)

    # Ground-truth timestamps are read once per dataset.
    truth_cache = {}
    for dataset, relative in TRUTH_LOCATIONS.items():
        truth_path = os.path.join(root, relative)
        if os.path.isfile(truth_path):
            truth_cache[dataset] = (truth_path, read_timestamps(truth_path))
        else:
            truth_cache[dataset] = (truth_path, [])

    coverage_rows = []
    digests = defaultdict(list)
    problems = 0

    for row in rows:
        dataset = row["dataset"]
        method = row["method"]
        repetition = row["repetition"]
        trajectory = row["trajectory"]

        if not os.path.isfile(trajectory):
            print("FAIL: missing trajectory %s" % trajectory, file=sys.stderr)
            problems += 1
            continue

        digests[(dataset, method)].append(file_digest(trajectory))

        truth_path, gt_times = truth_cache.get(dataset, (None, []))
        est_times = read_timestamps(trajectory)
        if not est_times or not gt_times:
            print("FAIL: empty series for %s/%s" % (dataset, method), file=sys.stderr)
            problems += 1
            continue

        associated = count_associated(est_times, gt_times)
        coverage_rows.append(
            {
                "dataset": dataset,
                "method": method,
                "repetition": repetition,
                "gt_file": os.path.relpath(truth_path, root),
                "gt_samples": len(gt_times),
                "gt_span_s": round(span(gt_times), 3),
                "est_poses": len(est_times),
                "est_span_s": round(span(est_times), 3),
                "scored_poses": associated,
                "scored_fraction_percent": round(100.0 * associated / len(est_times), 2),
                "gt_time_coverage_percent": round(
                    100.0 * span(gt_times) / span(est_times), 2
                )
                if span(est_times) > 0
                else 0.0,
            }
        )

    coverage_path = os.path.join(out_dir, "gt_coverage.csv")
    with open(coverage_path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(coverage_rows[0].keys()))
        writer.writeheader()
        writer.writerows(coverage_rows)

    determinism_rows = []
    for (dataset, method), values in sorted(digests.items()):
        unique = len(set(values))
        determinism_rows.append(
            {
                "dataset": dataset,
                "method": method,
                "repetitions": len(values),
                "unique_trajectories": unique,
                "identical": "yes" if unique == 1 else "no",
            }
        )

    determinism_path = os.path.join(out_dir, "determinism.csv")
    with open(determinism_path, "w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(determinism_rows[0].keys()))
        writer.writeheader()
        writer.writerows(determinism_rows)

    print("=" * 60)
    print("GROUND-TRUTH COVERAGE (per dataset, baseline repetition 1)")
    print("=" * 60)
    seen = set()
    for row in coverage_rows:
        if row["dataset"] in seen or row["method"] != "baseline":
            continue
        seen.add(row["dataset"])
        print(
            "%-18s gt %6.1fs / est %6.1fs   scored %5d/%-5d poses (%5.1f%%)"
            % (
                row["dataset"],
                row["gt_span_s"],
                row["est_span_s"],
                row["scored_poses"],
                row["est_poses"],
                row["scored_fraction_percent"],
            )
        )

    print()
    print("=" * 60)
    print("REPETITION DETERMINISM")
    print("=" * 60)
    for row in determinism_rows:
        print(
            "%-18s %-10s %d repetitions -> %d unique trajectory/ies (%s)"
            % (
                row["dataset"],
                row["method"],
                row["repetitions"],
                row["unique_trajectories"],
                "identical" if row["identical"] == "yes" else "differ",
            )
        )

    print()
    print("wrote %s" % coverage_path)
    print("wrote %s" % determinism_path)
    print("problems=%d" % problems)
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
