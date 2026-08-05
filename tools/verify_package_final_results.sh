#!/usr/bin/env bash

# Verify and package the completed final benchmark matrix.
# Run with:
#   bash verify_package_final_results.sh
#
# This script does not modify the OpenVINS repository or rerun experiments.

set -u
set -o pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
OPENVINS="${OPENVINS:-$ROOT/catkin_ws/src/open_vins}"
FINAL_ROOT="$ROOT/reports/final_benchmark"
MANIFEST="$FINAL_ROOT/manifest.tsv"
OUT_DIR="$FINAL_ROOT/final_handoff"
BUNDLE="${BUNDLE:-$HOME/Downloads/final_complete_benchmark_handoff.tar.gz}"

# Branch the verified results are expected to come from. Override only for a
# derived study, e.g. EXPECT_BRANCH=po-num-pts-ablation.
EXPECT_BRANCH="${EXPECT_BRANCH:-po-final-benchmark}"

mkdir -p "$OUT_DIR" "$(dirname "$BUNDLE")"

echo "============================================================"
echo "FINAL BENCHMARK VERIFICATION"
echo "============================================================"
echo "ROOT=$ROOT"
echo "OPENVINS=$OPENVINS"
echo "MANIFEST=$MANIFEST"
echo

VERIFY_STATUS=0

if [[ ! -f "$MANIFEST" ]]; then
  echo "FAIL: manifest not found"
  VERIFY_STATUS=1
else
  echo "PASS: manifest found"
fi

BRANCH="$(git -C "$OPENVINS" branch --show-current 2>/dev/null || true)"
GIT_STATUS="$(git -C "$OPENVINS" status --short 2>/dev/null || true)"

echo "branch=$BRANCH"

if [[ "$BRANCH" == "$EXPECT_BRANCH" ]]; then
  echo "PASS: benchmark branch"
else
  echo "FAIL: expected $EXPECT_BRANCH"
  VERIFY_STATUS=1
fi

if [[ -z "$GIT_STATUS" ]]; then
  echo "PASS: working tree clean"
else
  echo "FAIL: working tree not clean"
  printf '%s\n' "$GIT_STATUS"
  VERIFY_STATUS=1
fi

EUROC_EVALS="$(
  find "$FINAL_ROOT/evaluation/euroc" \
    -type f \
    -name evaluation.txt \
    2>/dev/null |
  wc -l
)"

UZH_EVALS="$(
  find "$FINAL_ROOT/evaluation/uzh" \
    -type f \
    -name evaluation.txt \
    2>/dev/null |
  wc -l
)"

MANIFEST_ROWS=0

if [[ -f "$MANIFEST" ]]; then
  MANIFEST_ROWS="$(
    awk 'NR > 1 && NF > 0 {count++} END {print count + 0}' \
      "$MANIFEST"
  )"
fi

echo "euroc_evaluations=$EUROC_EVALS"
echo "uzh_evaluations=$UZH_EVALS"
echo "manifest_data_rows=$MANIFEST_ROWS"

if [[ "$EUROC_EVALS" -eq 18 ]]; then
  echo "PASS: 18 EuRoC evaluations"
else
  echo "FAIL: expected 18 EuRoC evaluations"
  VERIFY_STATUS=1
fi

if [[ "$UZH_EVALS" -eq 12 ]]; then
  echo "PASS: 12 UZH evaluations"
else
  echo "FAIL: expected 12 UZH evaluations"
  VERIFY_STATUS=1
fi

if [[ "$MANIFEST_ROWS" -eq 30 ]]; then
  echo "PASS: 30 manifest rows"
else
  echo "FAIL: expected 30 manifest rows"
  VERIFY_STATUS=1
fi

NONZERO_ROWS=""

if [[ -f "$MANIFEST" ]]; then
  NONZERO_ROWS="$(
    awk -F '\t' '
      NR > 1 && NF > 0 && ($6 != 0 || $7 != 0) {
        print
      }
    ' "$MANIFEST"
  )"
fi

if [[ -z "$NONZERO_ROWS" ]]; then
  echo "PASS: all recorded run/evaluation statuses are zero"
else
  echo "FAIL: nonzero status rows:"
  printf '%s\n' "$NONZERO_ROWS"
  VERIFY_STATUS=1
fi

echo
echo "Building compact accuracy tables and checking artifacts..."

ROOT="$ROOT" \
OPENVINS="$OPENVINS" \
FINAL_ROOT="$FINAL_ROOT" \
MANIFEST="$MANIFEST" \
OUT_DIR="$OUT_DIR" \
python3 - <<'PY'
from __future__ import annotations

import csv
import math
import os
import re
import shutil
import statistics
from collections import defaultdict
from pathlib import Path

root = Path(os.environ["ROOT"])
openvins = Path(os.environ["OPENVINS"])
final_root = Path(os.environ["FINAL_ROOT"])
manifest_path = Path(os.environ["MANIFEST"])
out_dir = Path(os.environ["OUT_DIR"])

out_dir.mkdir(parents=True, exist_ok=True)
artifacts_dir = out_dir / "artifacts"
artifacts_dir.mkdir(parents=True, exist_ok=True)

required_columns = [
    "timestamp",
    "dataset",
    "method",
    "repetition",
    "run_id",
    "run_status",
    "eval_status",
    "trajectory",
    "evaluation",
    "system",
    "internal_timing",
    "console",
]

if not manifest_path.is_file():
    print("PY_VERIFY_STATUS=1")
    raise SystemExit(0)

with manifest_path.open(newline="", encoding="utf-8") as handle:
    reader = csv.DictReader(handle, delimiter="\t")
    rows = list(reader)

missing_columns = [
    column for column in required_columns
    if column not in (reader.fieldnames or [])
]

problems: list[str] = []

if missing_columns:
    problems.append(
        "missing manifest columns: " + ", ".join(missing_columns)
    )

accuracy_rows: list[dict[str, object]] = []

rmse_pattern = re.compile(
    r"rmse_ori\s*=\s*([0-9.eE+-]+)"
    r"\s*\|\s*rmse_pos\s*=\s*([0-9.eE+-]+)"
)

for row in rows:
    dataset = row.get("dataset", "")
    method = row.get("method", "")
    repetition = row.get("repetition", "")
    key = f"{dataset}__{method}__run{repetition}"

    path_fields = {
        "trajectory": [row.get("trajectory", "")],
        "evaluation": [row.get("evaluation", "")],
        "system": [
            part
            for part in row.get("system", "").split("|")
            if part
        ],
        "internal_timing": [row.get("internal_timing", "")],
        "console": [row.get("console", "")],
    }

    for category, paths in path_fields.items():
        for index, raw_path in enumerate(paths, start=1):
            if not raw_path:
                problems.append(f"{key}: empty {category} path")
                continue

            source = Path(raw_path)

            if not source.is_file():
                problems.append(
                    f"{key}: missing {category}: {source}"
                )
                continue

            suffix = source.suffix or ".txt"
            destination = (
                artifacts_dir
                / category
                / f"{key}__{index}{suffix}"
            )
            destination.parent.mkdir(
                parents=True,
                exist_ok=True,
            )
            shutil.copy2(source, destination)

    evaluation = Path(row.get("evaluation", ""))

    if evaluation.is_file():
        text = evaluation.read_text(
            encoding="utf-8",
            errors="replace",
        )
        match = rmse_pattern.search(text)

        if match:
            accuracy_rows.append({
                "dataset": dataset,
                "method": method,
                "repetition": int(repetition),
                "run_id": row.get("run_id", ""),
                "rmse_ori": float(match.group(1)),
                "rmse_pos": float(match.group(2)),
                "evaluation": str(evaluation),
            })
        else:
            problems.append(
                f"{key}: RMSE line missing from {evaluation}"
            )

accuracy_csv = out_dir / "accuracy_runs.csv"

with accuracy_csv.open(
    "w",
    newline="",
    encoding="utf-8",
) as handle:
    fieldnames = [
        "dataset",
        "method",
        "repetition",
        "run_id",
        "rmse_ori",
        "rmse_pos",
        "evaluation",
    ]
    writer = csv.DictWriter(
        handle,
        fieldnames=fieldnames,
    )
    writer.writeheader()
    writer.writerows(accuracy_rows)

grouped: dict[tuple[str, str], list[dict[str, object]]] = defaultdict(list)

for row in accuracy_rows:
    grouped[
        (str(row["dataset"]), str(row["method"]))
    ].append(row)

summary_rows: list[dict[str, object]] = []

for (dataset, method), group in sorted(grouped.items()):
    ori = [float(row["rmse_ori"]) for row in group]
    pos = [float(row["rmse_pos"]) for row in group]

    summary_rows.append({
        "dataset": dataset,
        "method": method,
        "n": len(group),
        "rmse_ori_mean": statistics.fmean(ori),
        "rmse_ori_std": (
            statistics.stdev(ori)
            if len(ori) > 1
            else 0.0
        ),
        "rmse_pos_mean": statistics.fmean(pos),
        "rmse_pos_std": (
            statistics.stdev(pos)
            if len(pos) > 1
            else 0.0
        ),
    })

summary_lookup = {
    (str(row["dataset"]), str(row["method"])): row
    for row in summary_rows
}

comparison_rows: list[dict[str, object]] = []

datasets = sorted({
    str(row["dataset"])
    for row in summary_rows
})

for dataset in datasets:
    baseline = summary_lookup.get((dataset, "baseline"))
    pose_only = summary_lookup.get((dataset, "pose_only"))

    if not baseline or not pose_only:
        problems.append(
            f"{dataset}: missing baseline or pose_only summary"
        )
        continue

    baseline_ori = float(baseline["rmse_ori_mean"])
    baseline_pos = float(baseline["rmse_pos_mean"])
    po_ori = float(pose_only["rmse_ori_mean"])
    po_pos = float(pose_only["rmse_pos_mean"])

    comparison_rows.append({
        "dataset": dataset,
        "baseline_ori_mean": baseline_ori,
        "po_ori_mean": po_ori,
        "po_ori_change_percent": (
            100.0 * (po_ori / baseline_ori - 1.0)
            if baseline_ori
            else math.nan
        ),
        "baseline_pos_mean": baseline_pos,
        "po_pos_mean": po_pos,
        "po_pos_change_percent": (
            100.0 * (po_pos / baseline_pos - 1.0)
            if baseline_pos
            else math.nan
        ),
    })

summary_csv = out_dir / "accuracy_summary.csv"

with summary_csv.open(
    "w",
    newline="",
    encoding="utf-8",
) as handle:
    fieldnames = [
        "dataset",
        "method",
        "n",
        "rmse_ori_mean",
        "rmse_ori_std",
        "rmse_pos_mean",
        "rmse_pos_std",
    ]
    writer = csv.DictWriter(
        handle,
        fieldnames=fieldnames,
    )
    writer.writeheader()
    writer.writerows(summary_rows)

comparison_csv = out_dir / "accuracy_comparison.csv"

with comparison_csv.open(
    "w",
    newline="",
    encoding="utf-8",
) as handle:
    fieldnames = [
        "dataset",
        "baseline_ori_mean",
        "po_ori_mean",
        "po_ori_change_percent",
        "baseline_pos_mean",
        "po_pos_mean",
        "po_pos_change_percent",
    ]
    writer = csv.DictWriter(
        handle,
        fieldnames=fieldnames,
    )
    writer.writeheader()
    writer.writerows(comparison_rows)

shutil.copy2(manifest_path, out_dir / "manifest.tsv")

config_dir = out_dir / "configs"
config_dir.mkdir(parents=True, exist_ok=True)

for relative in [
    "config/euroc_mav/estimator_config.yaml",
    "config/uzhfpv_outdoor_45_fixed/estimator_config.yaml",
    "config/uzhfpv_outdoor_forward_fixed/estimator_config.yaml",
]:
    source = openvins / relative
    if source.is_file():
        destination = config_dir / relative.replace("/", "__")
        shutil.copy2(source, destination)
    else:
        problems.append(f"missing config snapshot: {source}")

verification = out_dir / "verification.txt"

lines = [
    "FINAL BENCHMARK HANDOFF VERIFICATION",
    "=" * 60,
    f"manifest_rows={len(rows)}",
    f"accuracy_rows={len(accuracy_rows)}",
    f"problems={len(problems)}",
    "",
]

if problems:
    lines.append("PROBLEMS:")
    lines.extend(f"- {problem}" for problem in problems)
else:
    lines.append("PASS: all manifest artifacts found")
    lines.append("PASS: 30 RMSE records parsed")

lines.extend([
    "",
    "ACCURACY COMPARISON",
    "=" * 60,
])

for row in comparison_rows:
    lines.append(
        f"{row['dataset']}: "
        f"ori baseline={row['baseline_ori_mean']:.6f}, "
        f"PO={row['po_ori_mean']:.6f}, "
        f"change={row['po_ori_change_percent']:+.3f}% | "
        f"pos baseline={row['baseline_pos_mean']:.6f}, "
        f"PO={row['po_pos_mean']:.6f}, "
        f"change={row['po_pos_change_percent']:+.3f}%"
    )

verification.write_text(
    "\n".join(lines) + "\n",
    encoding="utf-8",
)

print(verification.read_text(encoding="utf-8"))
print(
    "PY_VERIFY_STATUS="
    + ("0" if not problems and len(rows) == 30 and len(accuracy_rows) == 30 else "1")
)
PY

PY_STATUS="${PIPESTATUS[0]}"

if [[ "$PY_STATUS" -ne 0 ]]; then
  VERIFY_STATUS=1
fi

PY_VERIFY_STATUS="$(
  grep -E '^PY_VERIFY_STATUS=' \
    "$OUT_DIR/verification.txt" \
    2>/dev/null |
  tail -n 1 |
  cut -d= -f2
)"

# The Python status is printed to terminal, while verification.txt contains
# detailed evidence. Re-evaluate from the verification contents.
if grep -q '^problems=0$' "$OUT_DIR/verification.txt" \
  && grep -q '^manifest_rows=30$' "$OUT_DIR/verification.txt" \
  && grep -q '^accuracy_rows=30$' "$OUT_DIR/verification.txt"
then
  echo "PASS: artifact verification"
else
  echo "FAIL: artifact verification"
  VERIFY_STATUS=1
fi

git -C "$OPENVINS" status --short \
  > "$OUT_DIR/git_status.txt"

git -C "$OPENVINS" log -12 --oneline --decorate \
  > "$OUT_DIR/git_log.txt"

git -C "$OPENVINS" rev-parse HEAD \
  > "$OUT_DIR/git_commit.txt"

if [[ -f "$ROOT/reports/implementation_analysis/final_benchmark_build.log" ]]; then
  cp \
    "$ROOT/reports/implementation_analysis/final_benchmark_build.log" \
    "$OUT_DIR/final_benchmark_build.log"
fi

# ---------------------------------------------------------------------------
# Provenance. The commit that produced the runs and the commit that packages
# them need not be the same, and conflating them would let estimator changes
# be published against stale results. Record both, and fail if anything that
# affects estimator behaviour changed between them.
# ---------------------------------------------------------------------------

PACKAGING_COMMIT="$(git -C "$OPENVINS" rev-parse HEAD 2>/dev/null || echo unknown)"
RESULTS_COMMIT="unknown"

if [[ -f "$FINAL_ROOT/frozen_source_state.txt" ]]; then
  RESULTS_COMMIT="$(
    sed -n 's/^git_commit=//p' "$FINAL_ROOT/frozen_source_state.txt" | head -1
  )"
fi

echo
echo "results_commit=$RESULTS_COMMIT"
echo "packaging_commit=$PACKAGING_COMMIT"

# Paths whose contents determine the reported numbers: the estimator itself,
# and the code that computes ATE/RPE/NEES and aligns trajectories. A change in
# any of these invalidates the packaged results.
#
# Deliberately excluded: the ov_eval command-line front-ends and plotting code
# (ov_eval/src/*.cpp, utils/export_figures.h). Those render figures from
# already-computed values and cannot move a metric. They are reported as
# non-estimator changes rather than treated as invalidating.
ESTIMATOR_PATHS=(
  ov_msckf/src
  ov_core/src
  ov_init/src
  ov_eval/src/calc
  ov_eval/src/alignment
  ov_eval/src/utils/Loader.cpp
  ov_eval/src/utils/Loader.h
  ov_eval/src/utils/Statistics.h
  config
)

if [[ "$RESULTS_COMMIT" == "unknown" ]]; then
  echo "FAIL: no frozen results commit recorded"
  VERIFY_STATUS=1
elif [[ "$RESULTS_COMMIT" == "$PACKAGING_COMMIT" ]]; then
  echo "PASS: results packaged from their own commit"
elif git -C "$OPENVINS" diff --quiet \
  "$RESULTS_COMMIT" HEAD -- "${ESTIMATOR_PATHS[@]}"
then
  echo "PASS: no estimator or config change since the results commit"
elif [[ -n "${ALLOW_ESTIMATOR_DRIFT:-}" ]]; then
  # Escape hatch for the case where the source changed but the behaviour
  # provably did not -- e.g. new parameters added with defaults that
  # reproduce the frozen numbers exactly. It requires a written
  # justification, which is recorded in provenance.txt, and it still prints
  # the drift so a reader can judge it. It is never silent.
  echo "WARN: estimator source changed since $RESULTS_COMMIT, accepted with justification:"
  echo "      $ALLOW_ESTIMATOR_DRIFT"
  git -C "$OPENVINS" diff --stat "$RESULTS_COMMIT" HEAD -- "${ESTIMATOR_PATHS[@]}"
else
  echo "FAIL: estimator or config changed since $RESULTS_COMMIT; re-run the benchmark"
  echo "      (set ALLOW_ESTIMATOR_DRIFT='<evidence>' only if behaviour is provably unchanged)"
  git -C "$OPENVINS" diff --stat "$RESULTS_COMMIT" HEAD -- "${ESTIMATOR_PATHS[@]}"
  VERIFY_STATUS=1
fi

{
  echo "results_commit=$RESULTS_COMMIT"
  echo "packaging_commit=$PACKAGING_COMMIT"
  echo "packaged=$(date --iso-8601=seconds)"
  if [[ -n "${ALLOW_ESTIMATOR_DRIFT:-}" ]]; then
    echo
    echo "estimator_drift_accepted=yes"
    echo "estimator_drift_justification=$ALLOW_ESTIMATOR_DRIFT"
  fi
  echo
  echo "# Paths checked for estimator-affecting drift between the two commits:"
  printf '#   %s\n' "${ESTIMATOR_PATHS[@]}"
  echo
  echo "# Non-estimator changes since the results commit:"
  git -C "$OPENVINS" diff --stat "$RESULTS_COMMIT" HEAD 2>/dev/null |
    sed 's/^/#   /' || true
} > "$OUT_DIR/provenance.txt"

# ---------------------------------------------------------------------------
# Evaluation caveats: ground-truth coverage and repetition determinism.
# Neither is visible in the accuracy tables, and both change how the numbers
# should be read, so they ship with the results rather than alongside them.
# ---------------------------------------------------------------------------

echo
echo "Computing ground-truth coverage and determinism..."

if python3 "$OPENVINS/tools/summarize_benchmark_caveats.py" \
  --root "$ROOT" \
  --out "$OUT_DIR"
then
  echo "PASS: caveat tables generated"
else
  echo "FAIL: caveat table generation"
  VERIFY_STATUS=1
fi

echo
echo "Building report tables (accuracy, consistency, runtime)..."

if python3 "$OPENVINS/tools/build_report_tables.py" \
  --root "$ROOT" \
  --out "$OUT_DIR"
then
  echo "PASS: report tables generated"
else
  echo "FAIL: report table generation"
  VERIFY_STATUS=1
fi

# ---------------------------------------------------------------------------
# Harness capture. The scripts that produced these numbers travel with them,
# so the archive is reproducible without the originating machine.
# ---------------------------------------------------------------------------

HARNESS_DIR="$OUT_DIR/harness"
mkdir -p "$HARNESS_DIR"

for script in \
  "$OPENVINS/tools/run_final_benchmark_matrix.sh" \
  "$OPENVINS/tools/verify_package_final_results.sh" \
  "$OPENVINS/tools/audit_gpu_usage.sh" \
  "$OPENVINS/tools/summarize_benchmark_caveats.py" \
  "$OPENVINS/tools/build_report_tables.py" \
  "$ROOT/setup.sh"
do
  [[ -f "$script" ]] && cp "$script" "$HARNESS_DIR/"
done

( cd "$HARNESS_DIR" && sha256sum ./* ) > "$OUT_DIR/harness_checksums.txt"

for document in \
  "$FINAL_ROOT/gpu_usage_audit.txt" \
  "$FINAL_ROOT/frozen_source_state.txt" \
  "$FINAL_ROOT/system/README.md"
do
  if [[ -f "$document" ]]; then
    if [[ "$document" == *"system/README.md" ]]; then
      cp "$document" "$OUT_DIR/system_resource_provenance.md"
    else
      cp "$document" "$OUT_DIR/"
    fi
  fi
done

# Figures and the parameter study travel with the results.
if [[ -d "$FINAL_ROOT/figures" ]]; then
  mkdir -p "$OUT_DIR/figures"
  find "$FINAL_ROOT/figures" -maxdepth 1 -name '*.png' -exec cp {} "$OUT_DIR/figures/" \;
  echo "PASS: $(find "$OUT_DIR/figures" -name '*.png' | wc -l) figures staged"
fi

if [[ -f "$ROOT/reports/parameter_study/parameter_study.md" ]]; then
  mkdir -p "$OUT_DIR/parameter_study"
  cp "$ROOT/reports/parameter_study/parameter_study.md" \
     "$ROOT/reports/parameter_study/parameter_study_summary.csv" \
     "$ROOT/reports/parameter_study/results.tsv" \
     "$OUT_DIR/parameter_study/" 2>/dev/null
  echo "PASS: parameter study staged"
fi

if [[ -f "$OUT_DIR/METHODOLOGY.md" ]]; then
  echo "PASS: methodology document present"
else
  echo "FAIL: METHODOLOGY.md missing from $OUT_DIR"
  VERIFY_STATUS=1
fi

rm -f "$BUNDLE"

tar -czf \
  "$BUNDLE" \
  -C "$FINAL_ROOT" \
  final_handoff

echo
echo "============================================================"
echo "FINAL VERDICT"
echo "============================================================"
echo "VERIFY_STATUS=$VERIFY_STATUS"
echo "BUNDLE=$BUNDLE"

if [[ -f "$BUNDLE" ]]; then
  ls -lh "$BUNDLE"
else
  echo "FAIL: bundle was not created"
  VERIFY_STATUS=1
fi

echo
echo "Key files:"
echo "$OUT_DIR/verification.txt"
echo "$OUT_DIR/accuracy_runs.csv"
echo "$OUT_DIR/accuracy_summary.csv"
echo "$OUT_DIR/accuracy_comparison.csv"
echo "$BUNDLE"

# Deliberately no 'exit' command: the terminal remains open.
