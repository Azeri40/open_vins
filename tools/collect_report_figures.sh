#!/usr/bin/env bash

# Collect the figures worth putting in the report or the deck into one tree
# with descriptive names, and archive it.
#
# There are ~450 PNGs under reports/, most of them per-run ov_eval output for
# a single method. Only a subset is presentable: the comparison figures that
# show both arms together, plus paired single-method figures where the
# comparison is made by placing them side by side.
#
# Copies only; nothing is moved or deleted.
#
# Usage:
#   bash tools/collect_report_figures.sh
#
# Optional:
#   ROOT=...     project root
#   ARCHIVE=...  output archive path (.zip if zip is available, else .tar.gz)

set -u
set -o pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
OUT="$ROOT/reports/report_figures"
FIGURES="$ROOT/reports/final_benchmark/figures"
EVAL="$ROOT/reports/final_benchmark/evaluation"

EUROC=(V1_01_easy V1_02_medium MH_03_medium)
UZH=(outdoor_45_1 outdoor_forward_1)

rm -rf "$OUT"
mkdir -p \
  "$OUT/01_headline" \
  "$OUT/02_trajectory" \
  "$OUT/03_runtime" \
  "$OUT/04_consistency" \
  "$OUT/05_error_detail"

copy() {
  [[ -f "$1" ]] && cp "$1" "$2"
}

# --- 1. Headline comparison figures: both arms on one plot ------------------
copy "$FIGURES/euroc_rpe_comparison.png" "$OUT/01_headline/01_euroc_rpe_comparison.png"
copy "$FIGURES/uzh_rpe_comparison.png"   "$OUT/01_headline/02_uzh_rpe_comparison.png"

# --- 2. Trajectory: estimate vs ground truth, both arms --------------------
for sequence in "${EUROC[@]}" "${UZH[@]}"; do
  copy "$FIGURES/${sequence}_trajectory_xy.png" \
       "$OUT/02_trajectory/trajectory_xy_${sequence}.png"
  copy "$FIGURES/${sequence}_height_time.png" \
       "$OUT/02_trajectory/height_time_${sequence}.png"
done

# --- 3. Runtime: per-frame execution time, both arms -----------------------
for sequence in "${EUROC[@]}" "${UZH[@]}"; do
  copy "$FIGURES/${sequence}_timing_comparison.png" \
       "$OUT/03_runtime/timing_${sequence}.png"
done

# --- 4/5. Paired single-method figures -------------------------------------
# ov_eval emits these one method at a time, so pair them by name: placing
# baseline next to pose_only in the report is what makes them comparable.
pair_family() {
  local family="$1"; shift
  for sequence in "$@"; do
    for method in baseline pose_only; do
      local source_dir="$EVAL/$family/$sequence/$method/run1"
      local prefix="final_${sequence}_${method}_run1"

      copy "$source_dir/${prefix}_nees.png" \
           "$OUT/04_consistency/nees_${sequence}_${method}.png"
      copy "$source_dir/${prefix}_translation_error_xyz.png" \
           "$OUT/05_error_detail/translation_error_${sequence}_${method}.png"
      copy "$source_dir/${prefix}_orientation_error_rpy.png" \
           "$OUT/05_error_detail/orientation_error_${sequence}_${method}.png"
    done
  done
}

pair_family euroc "${EUROC[@]}"
pair_family uzh "${UZH[@]}"

# --- Index -----------------------------------------------------------------
cat > "$OUT/INDEX.md" <<'INDEX'
# Report figures

Curated from ~450 PNGs under `reports/`. Copies only; originals untouched.
Regenerate with `tools/collect_report_figures.sh`.

## 01_headline — both methods on one plot

| File | Content | Used in |
|---|---|---|
| `01_euroc_rpe_comparison.png` | Relative pose error box plots, 8–48 m, EuRoC | Report §5.3, Slide 9 |
| `02_uzh_rpe_comparison.png` | Same, UZH sequences | Report §5.3 |

`01_euroc_rpe_comparison.png` is the single most persuasive figure: PO sits
below baseline in orientation at every segment length.

## 02_trajectory — estimate vs ground truth

Black = ground truth, blue = OpenVINS, red = PO-OpenVINS.
`trajectory_xy_*` is the top-down path; `height_time_*` is altitude over time.
Used in Report §5.3 and Slide 11.

## 03_runtime — per-frame execution time

Both methods over dataset time. Used in Report §5.4 and Slide 12.

## 04_consistency — NEES

One file per sequence per method. **Place baseline and pose_only side by
side** — ov_eval plots a single method at a time, so the comparison is made
by pairing. Used in Report §6 and Slide 13.

## 05_error_detail — per-axis error

Translation error (xyz) and orientation error (rpy) against the 3σ envelope.
Same pairing applies. Supporting material; useful for appendix or questions.

## Not included

Per-run duplicates for repetitions 2 and 3 (near-identical — the pipeline is
largely deterministic, see `determinism.csv`), and the earlier
baseline-characterisation figures under `reports/final_baseline/`.
INDEX

# --- Archive ---------------------------------------------------------------
if command -v zip >/dev/null 2>&1; then
  ARCHIVE="${ARCHIVE:-$HOME/Downloads/po_openvins_report_figures.zip}"
  rm -f "$ARCHIVE"
  ( cd "$(dirname "$OUT")" && zip -qr "$ARCHIVE" "$(basename "$OUT")" )
else
  ARCHIVE="${ARCHIVE:-$HOME/Downloads/po_openvins_report_figures.tar.gz}"
  rm -f "$ARCHIVE"
  tar -czf "$ARCHIVE" -C "$(dirname "$OUT")" "$(basename "$OUT")"
fi

echo "============================================================"
echo "REPORT FIGURES"
echo "============================================================"
for directory in "$OUT"/*/; do
  printf '  %-18s %2d files\n' \
    "$(basename "$directory")" "$(find "$directory" -type f | wc -l)"
done
echo
echo "total:   $(find "$OUT" -type f -name '*.png' | wc -l) figures"
echo "folder:  $OUT"
echo "archive: $ARCHIVE"
ls -lh "$ARCHIVE" | awk '{print "size:    " $5}'
