#!/usr/bin/env bash

# Group every report asset by the section that will use it.
#
# The artifacts are correct but scattered across reports/final_benchmark,
# reports/parameter_study and reports/implementation_analysis. Writing the
# report means opening eight directories to find one number. This collects
# copies -- never moves -- into one tree ordered by report section.
#
# Usage:
#   bash tools/assemble_report_package.sh
#
# Optional:
#   ROOT=...   project root (default $HOME/po_openvins)
#   OUT=...    output directory (default $ROOT/reports/report_package)

set -u
set -o pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
OUT="${OUT:-$ROOT/reports/report_package}"

FINAL="$ROOT/reports/final_benchmark"
HANDOFF="$FINAL/final_handoff"
STUDY="$ROOT/reports/parameter_study"
ANALYSIS="$ROOT/reports/implementation_analysis"
OPENVINS="$ROOT/catkin_ws/src/open_vins"

rm -rf "$OUT"
mkdir -p \
  "$OUT/01_paper_analysis" \
  "$OUT/02_implementation" \
  "$OUT/03_baseline_evaluation" \
  "$OUT/04_results_tables" \
  "$OUT/05_figures/trajectory" \
  "$OUT/05_figures/error" \
  "$OUT/05_figures/runtime" \
  "$OUT/06_consistency" \
  "$OUT/07_parameter_study" \
  "$OUT/08_reproducibility" \
  "$OUT/09_limitations"

copy_if() {
  local source="$1" destination="$2"
  [[ -e "$source" ]] && cp -r "$source" "$destination" 2>/dev/null
}

# --- 1. Paper analysis (objective 1) ---------------------------------------
for file in \
  "$OPENVINS/docs/po_msckf/phase1_math_derivation.md" \
  "$OPENVINS/docs/po_msckf/phase4_pose_only_design.md" \
  "$ANALYSIS/symbol_table.md" \
  "$ANALYSIS/pixel_jacobian_conclusion.md" \
  "$ANALYSIS/po_vs_baseline_updated.md"
do
  copy_if "$file" "$OUT/01_paper_analysis/"
done

# --- 2. Implementation (objective 4) ---------------------------------------
mkdir -p "$OUT/02_implementation/source"
for file in \
  "$OPENVINS/ov_msckf/src/update/UpdaterPOMSCKF.h" \
  "$OPENVINS/ov_msckf/src/update/UpdaterPOMSCKF.cpp" \
  "$OPENVINS/ov_msckf/src/update/PoseOnlyFeatureBuilder.h" \
  "$OPENVINS/ov_msckf/src/update/PoseOnlyGeometry.h" \
  "$OPENVINS/ov_msckf/src/update/PoseOnlyPixelModel.h" \
  "$OPENVINS/ov_msckf/src/update/PoseOnlyNumericalSafety.h"
do
  copy_if "$file" "$OUT/02_implementation/source/"
done

copy_if "$ANALYSIS/UpdaterMSCKF_snapshot.txt" "$OUT/02_implementation/"
copy_if "$ANALYSIS/UpdaterHelper_snapshot.txt" "$OUT/02_implementation/"

git -C "$OPENVINS" log --oneline --decorate --reverse \
  po-challenge-baseline..HEAD > "$OUT/02_implementation/commit_history.txt" 2>/dev/null || true

git -C "$OPENVINS" diff --stat po-challenge-baseline..HEAD \
  > "$OUT/02_implementation/diff_stat.txt" 2>/dev/null || true

# --- 3. Baseline evaluation (objective 3) ----------------------------------
copy_if "$ROOT/reports/final_baseline/summaries" "$OUT/03_baseline_evaluation/"
copy_if "$ROOT/reports/final_baseline/baseline_timing_protocol.md" "$OUT/03_baseline_evaluation/"

# --- 4. Results tables (objectives 5, 6) -----------------------------------
for file in \
  "$HANDOFF/comparison_tables.md" \
  "$HANDOFF/accuracy_summary.csv" \
  "$HANDOFF/accuracy_comparison.csv" \
  "$HANDOFF/accuracy_runs.csv" \
  "$HANDOFF/runtime_summary.csv" \
  "$HANDOFF/report_metrics.csv"
do
  copy_if "$file" "$OUT/04_results_tables/"
done

# --- 5. Figures (objective 5) ----------------------------------------------
find "$FINAL/figures" -maxdepth 1 -name '*trajectory_xy.png' \
  -exec cp {} "$OUT/05_figures/trajectory/" \; 2>/dev/null
find "$FINAL/figures" -maxdepth 1 -name '*height_time.png' \
  -exec cp {} "$OUT/05_figures/trajectory/" \; 2>/dev/null
find "$FINAL/figures" -maxdepth 1 -name '*rpe_comparison.png' \
  -exec cp {} "$OUT/05_figures/error/" \; 2>/dev/null
find "$FINAL/figures" -maxdepth 1 -name '*timing_comparison.png' \
  -exec cp {} "$OUT/05_figures/runtime/" \; 2>/dev/null

# --- 6. Filter consistency (objective 4) -----------------------------------
copy_if "$HANDOFF/nees_summary.csv" "$OUT/06_consistency/"
find "$FINAL/evaluation" -name '*_nees.png' -path '*run1*' \
  -exec cp {} "$OUT/06_consistency/" \; 2>/dev/null

# --- 7. Parameter study (objective 7) --------------------------------------
for file in \
  "$STUDY/parameter_study.md" \
  "$STUDY/parameter_study_summary.csv" \
  "$STUDY/results.tsv"
do
  copy_if "$file" "$OUT/07_parameter_study/"
done

# --- 8. Reproducibility ----------------------------------------------------
mkdir -p "$OUT/08_reproducibility/harness"
for file in \
  "$OPENVINS/tools/run_final_benchmark_matrix.sh" \
  "$OPENVINS/tools/verify_package_final_results.sh" \
  "$OPENVINS/tools/run_parameter_study.sh" \
  "$OPENVINS/tools/build_report_figures.sh" \
  "$OPENVINS/tools/build_report_tables.py" \
  "$OPENVINS/tools/summarize_parameter_study.py" \
  "$OPENVINS/tools/summarize_benchmark_caveats.py" \
  "$OPENVINS/tools/audit_gpu_usage.sh" \
  "$ROOT/setup.sh"
do
  copy_if "$file" "$OUT/08_reproducibility/harness/"
done

for file in \
  "$HANDOFF/manifest.tsv" \
  "$HANDOFF/provenance.txt" \
  "$HANDOFF/harness_checksums.txt" \
  "$FINAL/frozen_source_state.txt" \
  "$FINAL/final_handoff_sha256.txt"
do
  copy_if "$file" "$OUT/08_reproducibility/"
done

copy_if "$OPENVINS/config/euroc_mav/estimator_config.yaml" \
  "$OUT/08_reproducibility/estimator_config_euroc.yaml"

# --- 9. Limitations and caveats --------------------------------------------
for file in \
  "$HANDOFF/METHODOLOGY.md" \
  "$HANDOFF/gt_coverage.csv" \
  "$HANDOFF/determinism.csv" \
  "$FINAL/gpu_usage_audit.txt" \
  "$FINAL/system/README.md"
do
  copy_if "$file" "$OUT/09_limitations/"
done

echo "============================================================"
echo "REPORT PACKAGE"
echo "============================================================"
for directory in "$OUT"/*/; do
  count="$(find "$directory" -type f | wc -l)"
  printf '  %-26s %3d files\n' "$(basename "$directory")" "$count"
done
echo
echo "total files: $(find "$OUT" -type f | wc -l)"
echo "location:    $OUT"
