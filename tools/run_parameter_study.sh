#!/usr/bin/env bash

# Bounded parameter study for challenge objective 7.
#
# Sweeps the three knobs the brief names:
#   num_pts             feature-extraction budget per frame   (100, 200, 300)
#   max_clones          sliding-window size                   (8, 11, 15)
#   po_min_observations minimum track length before update    (3, 4, 6)
#
# Run on the EuRoC sequences only: they have 98.8-99.4% ground-truth
# coverage, whereas the UZH sequences are scored over 27% and 53% of their
# flights and cannot support a tuning conclusion.
#
# One repetition per point. The pipeline is near-deterministic (see
# determinism.csv: repetitions are frequently byte-identical), so additional
# repetitions of an identical configuration add no information.
#
# Usage:
#   bash tools/run_parameter_study.sh
#
# Optional:
#   ROOT=...        project root
#   SEQUENCES=...   space-separated sequence list
#   RESUME=1        skip points that already have a result

set -u
set -o pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
IMAGE="${IMAGE:-ov_ros1:latest}"
RESUME="${RESUME:-0}"

OUT="$ROOT/reports/parameter_study"
RESULTS="$OUT/results.tsv"
LOG="$OUT/run.log"

read -r -a SEQUENCE_LIST <<< "${SEQUENCES:-V1_01_easy V1_02_medium MH_03_medium}"

declare -A BAG_START=(
  [V1_01_easy]=0
  [V1_02_medium]=0
  [MH_03_medium]=17.5
)

# parameter -> values, and whether the baseline arm is also affected.
declare -A SWEEP_VALUES=(
  [num_pts]="100 200 300"
  [max_clones]="8 11 15"
  [po_min_observations]="3 4 6"
)

# The best single-parameter settings, applied together. The brief asks for
# "the best parameter configuration together with quantitative results", and
# single-parameter sweeps do not establish that the settings compose -- so the
# combination has to be measured as its own configuration.
COMBINED_NUM_PTS="${COMBINED_NUM_PTS:-300}"
COMBINED_MAX_CLONES="${COMBINED_MAX_CLONES:-11}"
COMBINED_MIN_OBS="${COMBINED_MIN_OBS:-6}"

# po_min_observations exists only in the pose-only path.
declare -A SWEEP_METHODS=(
  [num_pts]="baseline pose_only"
  [max_clones]="baseline pose_only"
  [po_min_observations]="pose_only"
)

mkdir -p "$OUT"
: > "$LOG"

if [[ ! -s "$RESULTS" ]]; then
  printf 'parameter\tvalue\tmethod\tsequence\trmse_ori\trmse_pos\tframe_ms_mean\tfeature_frames\tstatus\n' > "$RESULTS"
fi

log() {
  printf '[%s] %s\n' "$(date --iso-8601=seconds)" "$*" | tee -a "$LOG"
}

already_done() {
  local parameter="$1" value="$2" method="$3" sequence="$4"
  [[ "$RESUME" == "1" ]] || return 1
  awk -F'\t' -v p="$parameter" -v v="$value" -v m="$method" -v s="$sequence" \
    'NR>1 && $1==p && $2==v && $3==m && $4==s {found=1} END{exit !found}' "$RESULTS"
}

run_point() {
  local parameter="$1" value="$2" method="$3" sequence="$4"

  if already_done "$parameter" "$value" "$method" "$sequence"; then
    log "SKIP $parameter=$value $method $sequence"
    return 0
  fi

  local point_dir="$OUT/$parameter/$value/$method/$sequence"
  mkdir -p "$point_dir"

  local trajectory="$point_dir/trajectory.txt"
  local timing="$point_dir/timing.txt"
  local evaluation="$point_dir/evaluation.txt"

  rm -f "$trajectory" "$timing" "$evaluation"

  local pose_flag="false"
  [[ "$method" == "pose_only" ]] && pose_flag="true"

  # Only the swept parameter is overridden; the rest stay at their frozen
  # values, so each point differs from the benchmark in exactly one way.
  local num_pts=0 max_clones=0 min_obs=0
  case "$parameter" in
    num_pts) num_pts="$value" ;;
    max_clones) max_clones="$value" ;;
    po_min_observations) min_obs="$value" ;;
    combined)
      # All three at once. po_min_observations is ignored by the baseline
      # arm, which has no such gate, so the baseline gets the tracking and
      # window settings only -- the comparison stays matched on everything
      # both arms actually share.
      num_pts="$COMBINED_NUM_PTS"
      max_clones="$COMBINED_MAX_CLONES"
      [[ "$method" == "pose_only" ]] && min_obs="$COMBINED_MIN_OBS"
      ;;
  esac

  log "RUN $parameter=$value $method $sequence"

  docker run --rm \
    --user "$(id -u):$(id -g)" \
    -v "$ROOT:$ROOT:rw" \
    -w "$ROOT" \
    -e ROOT="$ROOT" \
    -e HOME="$ROOT/.container_home" \
    -e MPLCONFIGDIR="$ROOT/.mplconfig" \
    -e SEQ="$sequence" \
    -e BAG="$ROOT/datasets/euroc_mav/${sequence}.bag" \
    -e BAG_START="${BAG_START[$sequence]}" \
    -e POSE_FLAG="$pose_flag" \
    -e NUM_PTS="$num_pts" \
    -e MAX_CLONES="$max_clones" \
    -e MIN_OBS="$min_obs" \
    -e TRAJECTORY="$trajectory" \
    -e TIMING="$timing" \
    "$IMAGE" \
    bash -lc '
      source /opt/ros/noetic/setup.bash
      source "$ROOT/catkin_ws/devel/setup.bash"
      roslaunch ov_msckf serial.launch \
        config:=euroc_mav \
        dataset:="$SEQ" \
        bag:="$BAG" \
        bag_start:="$BAG_START" \
        max_cameras:=2 \
        use_stereo:=true \
        use_pose_only:="$POSE_FLAG" \
        max_slam:=0 \
        num_pts:="$NUM_PTS" \
        max_clones:="$MAX_CLONES" \
        po_min_observations:="$MIN_OBS" \
        verbosity:=WARNING \
        dosave:=true \
        dotime:=true \
        path_est:="$TRAJECTORY" \
        path_time:="$TIMING"
    ' >> "$LOG" 2>&1

  if [[ ! -s "$trajectory" ]]; then
    log "FAIL no trajectory for $parameter=$value $method $sequence"
    printf '%s\t%s\t%s\t%s\t\t\t\t\tfailed\n' \
      "$parameter" "$value" "$method" "$sequence" >> "$RESULTS"
    return 1
  fi

  docker run --rm \
    --user "$(id -u):$(id -g)" \
    -v "$ROOT:$ROOT:rw" \
    -w "$ROOT" \
    -e ROOT="$ROOT" \
    -e HOME="$ROOT/.container_home" \
    -e MPLCONFIGDIR="$ROOT/.mplconfig" \
    -e GT="$ROOT/truths/${sequence}.txt" \
    -e TRAJECTORY="$trajectory" \
    "$IMAGE" \
    bash -lc '
      source /opt/ros/noetic/setup.bash
      source "$ROOT/catkin_ws/devel/setup.bash"
      rosrun ov_eval error_singlerun posyaw "$GT" "$TRAJECTORY"
    ' > "$evaluation" 2>&1

  local rmse_line rmse_ori rmse_pos frame_ms frames
  rmse_line="$(grep -m1 'rmse_ori' "$evaluation" || true)"
  rmse_ori="$(sed -n 's/.*rmse_ori *= *\([0-9.]*\).*/\1/p' <<< "$rmse_line")"
  rmse_pos="$(sed -n 's/.*rmse_pos *= *\([0-9.]*\).*/\1/p' <<< "$rmse_line")"

  frame_ms="$(awk -F',' 'NR>1 && $NF ~ /^[0-9.]+$/ {s+=$NF; n++} END{if(n) printf "%.3f", 1000*s/n}' "$timing" 2>/dev/null || true)"
  frames="$(awk 'NR>1' "$timing" 2>/dev/null | wc -l)"

  if [[ -z "$rmse_ori" ]]; then
    log "FAIL evaluation for $parameter=$value $method $sequence"
    printf '%s\t%s\t%s\t%s\t\t\t%s\t%s\teval_failed\n' \
      "$parameter" "$value" "$method" "$sequence" "$frame_ms" "$frames" >> "$RESULTS"
    return 1
  fi

  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\tok\n' \
    "$parameter" "$value" "$method" "$sequence" \
    "$rmse_ori" "$rmse_pos" "$frame_ms" "$frames" >> "$RESULTS"

  log "DONE $parameter=$value $method $sequence rmse_ori=$rmse_ori rmse_pos=$rmse_pos frame_ms=$frame_ms"
  return 0
}

status=0
for parameter in num_pts max_clones po_min_observations; do
  for value in ${SWEEP_VALUES[$parameter]}; do
    for method in ${SWEEP_METHODS[$parameter]}; do
      for sequence in "${SEQUENCE_LIST[@]}"; do
        run_point "$parameter" "$value" "$method" "$sequence" || status=1
      done
    done
  done
done

# Measure the recommended configuration as a configuration.
if [[ "${COMBINED:-1}" == "1" ]]; then
  log "COMBINED configuration: num_pts=$COMBINED_NUM_PTS max_clones=$COMBINED_MAX_CLONES po_min_observations=$COMBINED_MIN_OBS"
  for method in baseline pose_only; do
    for sequence in "${SEQUENCE_LIST[@]}"; do
      run_point combined "best" "$method" "$sequence" || status=1
    done
  done
fi

echo
echo "============================================================"
echo "PARAMETER STUDY COMPLETE"
echo "============================================================"
echo "results=$RESULTS"
echo "rows=$(($(wc -l < "$RESULTS") - 1))"
echo "status=$status"

exit "$status"
