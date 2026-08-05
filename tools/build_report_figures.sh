#!/usr/bin/env bash

# Build the comparison figures required by the challenge brief:
#   - trajectory plots (XY and height over time) against ground truth
#   - translation and orientation error comparison (RPE box plots)
#   - runtime comparison over dataset time
#
# Every figure puts baseline and pose-only on the same axes. The per-run
# figures already produced by error_singlerun show one method at a time and
# cannot support a comparison claim.
#
# Usage:
#   bash tools/build_report_figures.sh
#
# Optional:
#   ROOT=...    project root (default $HOME/po_openvins)
#   IMAGE=...   container image (default ov_ros1:latest)
#
# Reads only the frozen trajectories and timing files; writes only under
# reports/final_benchmark/figures.

set -u
set -o pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
IMAGE="${IMAGE:-ov_ros1:latest}"

FIG_ROOT="$ROOT/reports/final_benchmark/figures"
STAGE="$FIG_ROOT/staging"
LOG="$FIG_ROOT/build_figures.log"

# Legend labels come from directory and file names, so stage the inputs under
# report-facing names rather than the internal ov_baseline / po_openvins ones.
LABEL_GT="Ground-Truth"
LABEL_BASE="OpenVINS"
LABEL_PO="PO-OpenVINS"

EUROC_SEQUENCES=(V1_01_easy V1_02_medium MH_03_medium)
UZH_SEQUENCES=(outdoor_45_1 outdoor_forward_1)

# The frozen benchmark repetition used for single-run figures. Repetitions are
# near-deterministic (see determinism.csv), so one is representative.
EUROC_RUN=60
UZH_RUN=1

rm -rf "$STAGE"
mkdir -p "$STAGE" "$FIG_ROOT"

status=0

log() {
  printf '[%s] %s\n' "$(date --iso-8601=seconds)" "$*"
}

# Resolve the source artifacts for one sequence.
#   sets: SRC_GT SRC_TRAJ_BASE SRC_TRAJ_PO SRC_TIME_BASE SRC_TIME_PO
resolve_sequence() {
  local sequence="$1"
  local family="$2"

  if [[ "$family" == "euroc" ]]; then
    SRC_GT="$ROOT/truths/${sequence}.txt"
    SRC_TRAJ_BASE="$ROOT/algorithms/ov_baseline/$sequence/run${EUROC_RUN}.txt"
    SRC_TRAJ_PO="$ROOT/algorithms/po_openvins/$sequence/run${EUROC_RUN}.txt"
    SRC_TIME_BASE="$ROOT/timings/ov_baseline/$sequence/run${EUROC_RUN}.txt"
    SRC_TIME_PO="$ROOT/timings/po_openvins/$sequence/run${EUROC_RUN}.txt"
  else
    local uzh="$ROOT/reports/final_benchmark"
    SRC_GT="$ROOT/truths_uzh/${sequence}.txt"
    SRC_TRAJ_BASE="$uzh/trajectories/uzh/$sequence/baseline/run${UZH_RUN}.txt"
    SRC_TRAJ_PO="$uzh/trajectories/uzh/$sequence/pose_only/run${UZH_RUN}.txt"
    SRC_TIME_BASE="$uzh/timings/uzh/$sequence/baseline/run${UZH_RUN}.txt"
    SRC_TIME_PO="$uzh/timings/uzh/$sequence/pose_only/run${UZH_RUN}.txt"
  fi

  local missing=0
  for file in "$SRC_GT" "$SRC_TRAJ_BASE" "$SRC_TRAJ_PO" "$SRC_TIME_BASE" "$SRC_TIME_PO"; do
    if [[ ! -s "$file" ]]; then
      log "MISSING: $file"
      missing=1
    fi
  done

  return "$missing"
}

# Run a command in the evaluation container with figure export enabled.
run_eval() {
  local save_dir="$1"
  local save_prefix="$2"
  shift 2

  docker run --rm \
    --user "$(id -u):$(id -g)" \
    -v "$ROOT:$ROOT:rw" \
    -w "$ROOT" \
    -e ROOT="$ROOT" \
    -e HOME="$ROOT/.container_home" \
    -e MPLCONFIGDIR="$ROOT/.mplconfig" \
    -e OV_EVAL_SAVE_DIR="$save_dir" \
    -e OV_EVAL_SAVE_PREFIX="$save_prefix" \
    -e EVAL_ARGS="$*" \
    "$IMAGE" \
    bash -lc '
      source /opt/ros/noetic/setup.bash
      source "$ROOT/catkin_ws/devel/setup.bash"
      # shellcheck disable=SC2086
      rosrun ov_eval $EVAL_ARGS
    '
}

mkdir -p "$(dirname "$LOG")"
: > "$LOG"

# ---------------------------------------------------------------------------
# 1. Trajectory plots and 2. runtime plots, per sequence
# ---------------------------------------------------------------------------

for family in euroc uzh; do
  if [[ "$family" == "euroc" ]]; then
    sequences=("${EUROC_SEQUENCES[@]}")
  else
    sequences=("${UZH_SEQUENCES[@]}")
  fi

  for sequence in "${sequences[@]}"; do
    if ! resolve_sequence "$sequence" "$family"; then
      log "SKIP $sequence (missing inputs)"
      status=1
      continue
    fi

    traj_dir="$STAGE/traj/$sequence"
    time_dir="$STAGE/timing/$sequence"
    mkdir -p "$traj_dir" "$time_dir"

    # Legend labels are the file stems, so stage ground truth under a
    # report-facing name too rather than showing the sequence name.
    cp "$SRC_GT" "$traj_dir/${LABEL_GT}.txt"
    cp "$SRC_TRAJ_BASE" "$traj_dir/${LABEL_BASE}.txt"
    cp "$SRC_TRAJ_PO" "$traj_dir/${LABEL_PO}.txt"
    cp "$SRC_TIME_BASE" "$time_dir/${LABEL_BASE}.txt"
    cp "$SRC_TIME_PO" "$time_dir/${LABEL_PO}.txt"

    log "FIGURE trajectory $sequence"
    run_eval "$FIG_ROOT" "${sequence}_" \
      plot_trajectories posyaw \
      "$traj_dir/${LABEL_GT}.txt" \
      "$traj_dir/${LABEL_BASE}.txt" \
      "$traj_dir/${LABEL_PO}.txt" \
      >> "$LOG" 2>&1 || {
        log "FAIL trajectory figure for $sequence"
        status=1
      }

    log "FIGURE timing $sequence"
    run_eval "$FIG_ROOT" "${sequence}_" \
      timing_comparison \
      "$time_dir/${LABEL_BASE}.txt" \
      "$time_dir/${LABEL_PO}.txt" \
      >> "$LOG" 2>&1 || {
        log "FAIL timing figure for $sequence"
        status=1
      }
  done
done

# ---------------------------------------------------------------------------
# 3. Error comparison (RPE box plots) per dataset family
#
# error_comparison expects <gt_folder> with one <dataset>.txt per sequence and
# <algo_folder>/<algorithm>/<dataset>/<run>.txt. Staging is required because
# algorithms/ still holds every historical run, which would be averaged in.
# ---------------------------------------------------------------------------

stage_family() {
  local family="$1"
  shift
  local sequences=("$@")

  local gt_dir="$STAGE/$family/truths"
  local algo_dir="$STAGE/$family/algorithms"
  mkdir -p "$gt_dir" "$algo_dir/$LABEL_BASE" "$algo_dir/$LABEL_PO"

  local repetitions
  if [[ "$family" == "euroc" ]]; then
    repetitions=(60 61 62)
  else
    repetitions=(1 2 3)
  fi

  for sequence in "${sequences[@]}"; do
    resolve_sequence "$sequence" "$family" || return 1
    cp "$SRC_GT" "$gt_dir/${sequence}.txt"

    mkdir -p "$algo_dir/$LABEL_BASE/$sequence" "$algo_dir/$LABEL_PO/$sequence"

    for repetition in "${repetitions[@]}"; do
      if [[ "$family" == "euroc" ]]; then
        base_src="$ROOT/algorithms/ov_baseline/$sequence/run${repetition}.txt"
        po_src="$ROOT/algorithms/po_openvins/$sequence/run${repetition}.txt"
      else
        base_src="$ROOT/reports/final_benchmark/trajectories/uzh/$sequence/baseline/run${repetition}.txt"
        po_src="$ROOT/reports/final_benchmark/trajectories/uzh/$sequence/pose_only/run${repetition}.txt"
      fi

      [[ -s "$base_src" ]] && cp "$base_src" "$algo_dir/$LABEL_BASE/$sequence/run${repetition}.txt"
      [[ -s "$po_src" ]] && cp "$po_src" "$algo_dir/$LABEL_PO/$sequence/run${repetition}.txt"
    done
  done

  return 0
}

for family in euroc uzh; do
  if [[ "$family" == "euroc" ]]; then
    sequences=("${EUROC_SEQUENCES[@]}")
  else
    sequences=("${UZH_SEQUENCES[@]}")
  fi

  if ! stage_family "$family" "${sequences[@]}"; then
    log "SKIP $family error comparison (missing inputs)"
    status=1
    continue
  fi

  log "FIGURE error comparison $family"
  run_eval "$FIG_ROOT" "${family}_" \
    error_comparison posyaw \
    "$STAGE/$family/truths" \
    "$STAGE/$family/algorithms" \
    >> "$LOG" 2>&1 || {
      log "FAIL error comparison for $family"
      status=1
    }
done

echo
echo "============================================================"
echo "FIGURES"
echo "============================================================"
find "$FIG_ROOT" -maxdepth 1 -name '*.png' | sort | while read -r figure; do
  printf '  %s\n' "$(basename "$figure")"
done
echo
echo "count=$(find "$FIG_ROOT" -maxdepth 1 -name '*.png' | wc -l)"
echo "log=$LOG"
echo "status=$status"

exit "$status"
