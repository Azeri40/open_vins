#!/usr/bin/env bash

# Final matched PO-OpenVINS benchmark runner.
#
# Usage:
#   PHASE=euroc bash run_final_benchmark_matrix.sh
#   PHASE=uzh   bash run_final_benchmark_matrix.sh
#   PHASE=all   bash run_final_benchmark_matrix.sh
#
# Optional:
#   RUN_BASE=60        # EuRoC uses RUN_BASE, RUN_BASE+1, RUN_BASE+2
#   RESUME=1           # skip completed evaluations
#
# The script never enables tuning or changes source/config files.

set -u
set -o pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
OPENVINS="${OPENVINS:-$ROOT/catkin_ws/src/open_vins}"
PHASE="${PHASE:-euroc}"
RUN_BASE="${RUN_BASE:-60}"
RESUME="${RESUME:-0}"

# Branch the frozen benchmark must run from. Override only for a derived
# study (e.g. EXPECT_BRANCH=po-num-pts-ablation) so that the headline
# benchmark cannot silently be produced from an unintended branch.
EXPECT_BRANCH="${EXPECT_BRANCH:-po-final-benchmark}"

# Feature-extraction budget per frame. 0 keeps the value from
# estimator_config.yaml (200), which is what the frozen results used.
NUM_PTS="${NUM_PTS:-0}"

OUT="$ROOT/reports/final_benchmark"
TRAJ_ROOT="$OUT/trajectories"
TIMING_ROOT="$OUT/timings"
SYSTEM_ROOT="$OUT/system"
CONSOLE_ROOT="$OUT/console"
EVAL_ROOT="$OUT/evaluation"
MANIFEST="$OUT/manifest.tsv"
ROS_LOG_DIR="$ROOT/roslogs"

mkdir -p \
  "$TRAJ_ROOT" \
  "$TIMING_ROOT" \
  "$SYSTEM_ROOT" \
  "$CONSOLE_ROOT" \
  "$EVAL_ROOT" \
  "$ROS_LOG_DIR" \
  "$ROOT/.mplconfig"

timestamp() {
  date --iso-8601=seconds
}

log() {
  printf '[%s] %s\n' "$(timestamp)" "$*"
}

fail() {
  printf '[%s] FAIL: %s\n' "$(timestamp)" "$*" >&2
  return 1
}

check_prerequisites() {
  log "Checking frozen benchmark state"

  [[ -d "$OPENVINS/.git" ]] || {
    fail "Git repository not found: $OPENVINS"
    return 1
  }

  branch="$(git -C "$OPENVINS" branch --show-current)"
  printf 'branch=%s\n' "$branch"

  if [[ "$branch" != "$EXPECT_BRANCH" ]]; then
    fail "Expected branch $EXPECT_BRANCH, found $branch"
    return 1
  fi

  if [[ -n "$(git -C "$OPENVINS" status --short)" ]]; then
    git -C "$OPENVINS" status --short
    fail "Working tree is not clean"
    return 1
  fi

  configs=(
    "$OPENVINS/config/euroc_mav/estimator_config.yaml"
    "$OPENVINS/config/uzhfpv_outdoor_45_fixed/estimator_config.yaml"
    "$OPENVINS/config/uzhfpv_outdoor_forward_fixed/estimator_config.yaml"
  )

  for config in "${configs[@]}"; do
    [[ -f "$config" ]] || {
      fail "Missing config: $config"
      return 1
    }

    grep -Eq '^verbosity:[[:space:]]*"WARNING"' "$config" || {
      fail "verbosity is not WARNING: $config"
      return 1
    }

    grep -Eq '^max_slam:[[:space:]]*0([[:space:]]|$)' "$config" || {
      fail "max_slam is not 0: $config"
      return 1
    }

    for key in \
      calib_cam_extrinsics \
      calib_cam_intrinsics \
      calib_cam_timeoffset
    do
      grep -Eq "^${key}:[[:space:]]*false([[:space:]]|$)" "$config" || {
        fail "$key is not false: $config"
        return 1
      }
    done
  done

  grep -RFn "PoseOnlyNumericalSafety" \
    "$OPENVINS/ov_msckf/src/update" >/dev/null || {
      fail "PoseOnlyNumericalSafety is absent"
      return 1
    }

  if grep -RFn "PO_PARALLAX_SOFT_WEIGHTING_V1" \
    "$OPENVINS/ov_msckf/src/update" >/dev/null 2>&1
  then
    fail "Soft parallax weighting is present"
    return 1
  fi

  if grep -RFn "PO_OBSERVATION_SIGNATURE_V1" \
    "$OPENVINS/ov_msckf/src/update" >/dev/null 2>&1
  then
    fail "Observation-signature instrumentation is present"
    return 1
  fi

  log "Prerequisites passed"
}

init_manifest() {
  if [[ ! -f "$MANIFEST" ]]; then
    printf '%s\n' \
      $'timestamp\tdataset\tmethod\trepetition\trun_id\trun_status\teval_status\ttrajectory\tevaluation\tsystem\tinternal_timing\tconsole' \
      > "$MANIFEST"
  fi
}

append_manifest() {
  local dataset="$1"
  local method="$2"
  local repetition="$3"
  local run_id="$4"
  local run_status="$5"
  local eval_status="$6"
  local trajectory="$7"
  local evaluation="$8"
  local system_file="$9"
  local timing_file="${10}"
  local console_file="${11}"

  printf '%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\t%s\n' \
    "$(timestamp)" \
    "$dataset" \
    "$method" \
    "$repetition" \
    "$run_id" \
    "$run_status" \
    "$eval_status" \
    "$trajectory" \
    "$evaluation" \
    "$system_file" \
    "$timing_file" \
    "$console_file" \
    >> "$MANIFEST"
}

evaluate_trajectory() {
  local truth="$1"
  local trajectory="$2"
  local output_dir="$3"
  local prefix="$4"

  mkdir -p "$output_dir"
  local output_log="$output_dir/evaluation.txt"

  docker run --rm \
    --user "$(id -u):$(id -g)" \
    -v "$ROOT:$ROOT:rw" \
    -w "$ROOT" \
    -e ROOT="$ROOT" \
    -e GT="$truth" \
    -e EST_TRAJECTORY="$trajectory" \
    -e OV_EVAL_SAVE_DIR="$output_dir" \
    -e OV_EVAL_SAVE_PREFIX="$prefix" \
    -e MPLCONFIGDIR="$ROOT/.mplconfig" \
    ov_ros1:latest \
    bash -lc '
      source /opt/ros/noetic/setup.bash
      source "$ROOT/catkin_ws/devel/setup.bash"
      rosrun ov_eval error_singlerun posyaw "$GT" "$EST_TRAJECTORY"
    ' 2>&1 | tee "$output_log"

  return "${PIPESTATUS[0]}"
}

validate_trajectory() {
  local trajectory="$1"

  python3 - "$trajectory" <<'PY'
from pathlib import Path
import math
import sys

path = Path(sys.argv[1])

if not path.is_file():
    print(f"missing trajectory: {path}")
    raise SystemExit(1)

count = 0
last = None

for line in path.read_text(
    encoding="utf-8",
    errors="replace",
).splitlines():
    line = line.strip()

    if not line or line.startswith("#"):
        continue

    fields = line.split()

    if len(fields) < 8:
        continue

    values = [float(value) for value in fields[:8]]

    if not all(math.isfinite(value) for value in values):
        raise SystemExit(2)

    timestamp = values[0]

    if last is not None and timestamp < last:
        raise SystemExit(3)

    last = timestamp
    count += 1

print(f"poses={count}")
raise SystemExit(0 if count > 100 else 4)
PY
}

euroc_method_dir() {
  case "$1" in
    baseline) printf 'ov_baseline\n' ;;
    pose_only) printf 'po_openvins\n' ;;
    *) return 1 ;;
  esac
}

euroc_pose_flag() {
  case "$1" in
    baseline) printf '0\n' ;;
    pose_only) printf '1\n' ;;
    *) return 1 ;;
  esac
}

run_euroc_one() {
  local sequence="$1"
  local method="$2"
  local repetition="$3"
  local run_id="$4"

  local method_dir
  local pose_flag

  method_dir="$(euroc_method_dir "$method")"
  pose_flag="$(euroc_pose_flag "$method")"

  local trajectory="$ROOT/algorithms/$method_dir/$sequence/run${run_id}.txt"
  local timing_file="$ROOT/timings/$method_dir/$sequence/run${run_id}.txt"
  local resource_file="$ROOT/resources/$method_dir/$sequence/run${run_id}.txt"
  local console_dir="$CONSOLE_ROOT/euroc/$sequence/$method"
  local system_dir="$SYSTEM_ROOT/euroc/$sequence/$method"
  local eval_dir="$EVAL_ROOT/euroc/$sequence/$method/run${repetition}"
  local console_file="$console_dir/run${repetition}_id${run_id}.log"
  local host_system_file="$system_dir/run${repetition}_id${run_id}_host_time.txt"
  local evaluation="$eval_dir/evaluation.txt"

  mkdir -p "$console_dir" "$system_dir" "$eval_dir"

  if [[ "$RESUME" == "1" && -s "$evaluation" ]]; then
    log "SKIP completed EuRoC $sequence $method repetition $repetition"
    return 0
  fi

  if [[ "$RESUME" != "1" && -e "$trajectory" ]]; then
    fail "Existing EuRoC trajectory would be overwritten: $trajectory"
    return 1
  fi

  log "RUN EuRoC $sequence $method repetition=$repetition run_id=$run_id"

  cd "$ROOT" || return 1

  POSE_ONLY="$pose_flag" \
  MAX_SLAM=0 \
  NUM_PTS="$NUM_PTS" \
  VERBOSITY=WARNING \
  /usr/bin/time -v \
    -o "$host_system_file" \
    ./setup.sh run "$sequence" "$run_id" \
    2>&1 | tee "$console_file"

  local run_status="${PIPESTATUS[0]}"

  if [[ "$run_status" -ne 0 ]]; then
    log "WARN run status=$run_status; validating generated output"
  fi

  validate_trajectory "$trajectory"
  local trajectory_status=$?

  local eval_status=99

  if [[ "$trajectory_status" -eq 0 ]]; then
    evaluate_trajectory \
      "$ROOT/truths/${sequence}.txt" \
      "$trajectory" \
      "$eval_dir" \
      "final_${sequence}_${method}_run${repetition}_"
    eval_status=$?
  fi

  append_manifest \
    "$sequence" \
    "$method" \
    "$repetition" \
    "$run_id" \
    "$run_status" \
    "$eval_status" \
    "$trajectory" \
    "$evaluation" \
    "$resource_file|$host_system_file" \
    "$timing_file" \
    "$console_file"

  if [[ "$trajectory_status" -ne 0 || "$eval_status" -ne 0 ]]; then
    fail "EuRoC $sequence $method repetition $repetition failed validation/evaluation"
    return 1
  fi

  grep -E 'rmse_ori|rmse_pos' "$evaluation" || true
}

uzh_parameters() {
  local sequence="$1"

  case "$sequence" in
    outdoor_45_1)
      UZH_BAG="$ROOT/datasets/uzh_fpv/bags/outdoor_45_1_snapdragon_with_gt.bag"
      UZH_TRUTH="$ROOT/truths_uzh/outdoor_45_1.txt"
      UZH_CONFIG="uzhfpv_outdoor_45_fixed"
      ;;
    outdoor_forward_1)
      UZH_BAG="$ROOT/datasets/uzh_fpv/bags/outdoor_forward_1_snapdragon_with_gt.bag"
      UZH_TRUTH="$ROOT/truths_uzh/outdoor_forward_1.txt"
      UZH_CONFIG="uzhfpv_outdoor_forward_fixed"
      ;;
    *)
      return 1
      ;;
  esac

  [[ -s "$UZH_BAG" && -s "$UZH_TRUTH" ]]
}

run_uzh_one() {
  local sequence="$1"
  local method="$2"
  local repetition="$3"

  uzh_parameters "$sequence" || {
    fail "Missing UZH input for $sequence"
    return 1
  }

  local pose_flag
  case "$method" in
    baseline) pose_flag=false ;;
    pose_only) pose_flag=true ;;
    *) return 1 ;;
  esac

  local trajectory_dir="$TRAJ_ROOT/uzh/$sequence/$method"
  local timing_dir="$TIMING_ROOT/uzh/$sequence/$method"
  local system_dir="$SYSTEM_ROOT/uzh/$sequence/$method"
  local console_dir="$CONSOLE_ROOT/uzh/$sequence/$method"
  local eval_dir="$EVAL_ROOT/uzh/$sequence/$method/run${repetition}"

  local trajectory="$trajectory_dir/run${repetition}.txt"
  local timing_file="$timing_dir/run${repetition}.txt"
  local system_file="$system_dir/run${repetition}_container_time.txt"
  local console_file="$console_dir/run${repetition}.log"
  local evaluation="$eval_dir/evaluation.txt"

  mkdir -p \
    "$trajectory_dir" \
    "$timing_dir" \
    "$system_dir" \
    "$console_dir" \
    "$eval_dir"

  if [[ "$RESUME" == "1" && -s "$evaluation" ]]; then
    log "SKIP completed UZH $sequence $method repetition $repetition"
    return 0
  fi

  if [[ "$RESUME" != "1" && -e "$trajectory" ]]; then
    fail "Existing UZH trajectory would be overwritten: $trajectory"
    return 1
  fi

  rm -f "$trajectory" "$timing_file" "$system_file"

  log "RUN UZH $sequence $method repetition=$repetition"

  cd "$ROOT" || return 1

  docker run --rm \
    --user "$(id -u):$(id -g)" \
    -v "$ROOT:$ROOT:rw" \
    -w "$ROOT" \
    -e ROS_LOG_DIR="$ROS_LOG_DIR" \
    -e BAG_PATH="$UZH_BAG" \
    -e ESTIMATE="$trajectory" \
    -e TIMING="$timing_file" \
    -e SYSTEM_FILE="$system_file" \
    -e CONFIG_NAME="$UZH_CONFIG" \
    -e DATASET_NAME="$sequence" \
    -e USE_POSE_ONLY="$pose_flag" \
    -e NUM_PTS="$NUM_PTS" \
    ov_ros1:latest \
    bash -lc '
      source /opt/ros/noetic/setup.bash
      source "$PWD/catkin_ws/devel/setup.bash"

      if [[ -x /usr/bin/time ]]; then
        /usr/bin/time -v -o "$SYSTEM_FILE" \
          roslaunch ov_msckf serial.launch \
            max_cameras:=2 \
            use_stereo:=true \
            use_pose_only:="$USE_POSE_ONLY" \
            max_slam:=0 \
            num_pts:="$NUM_PTS" \
            verbosity:=WARNING \
            config:="$CONFIG_NAME" \
            dataset:="$DATASET_NAME" \
            bag:="$BAG_PATH" \
            bag_start:=0 \
            dobag:=true \
            dosave:=true \
            path_est:="$ESTIMATE" \
            dotime:=true \
            path_time:="$TIMING" \
            dolivetraj:=false
      else
        roslaunch ov_msckf serial.launch \
          max_cameras:=2 \
          use_stereo:=true \
          use_pose_only:="$USE_POSE_ONLY" \
          max_slam:=0 \
          num_pts:="$NUM_PTS" \
          verbosity:=WARNING \
          config:="$CONFIG_NAME" \
          dataset:="$DATASET_NAME" \
          bag:="$BAG_PATH" \
          bag_start:=0 \
          dobag:=true \
          dosave:=true \
          path_est:="$ESTIMATE" \
          dotime:=true \
          path_time:="$TIMING" \
          dolivetraj:=false
      fi
    ' 2>&1 | tee "$console_file"

  local run_status="${PIPESTATUS[0]}"

  if [[ "$run_status" -ne 0 ]]; then
    log "WARN run status=$run_status; validating generated output"
  fi

  validate_trajectory "$trajectory"
  local trajectory_status=$?

  local eval_status=99

  if [[ "$trajectory_status" -eq 0 ]]; then
    evaluate_trajectory \
      "$UZH_TRUTH" \
      "$trajectory" \
      "$eval_dir" \
      "final_${sequence}_${method}_run${repetition}_"
    eval_status=$?
  fi

  append_manifest \
    "$sequence" \
    "$method" \
    "$repetition" \
    "$repetition" \
    "$run_status" \
    "$eval_status" \
    "$trajectory" \
    "$evaluation" \
    "$system_file" \
    "$timing_file" \
    "$console_file"

  if [[ "$trajectory_status" -ne 0 || "$eval_status" -ne 0 ]]; then
    fail "UZH $sequence $method repetition $repetition failed validation/evaluation"
    return 1
  fi

  grep -E 'rmse_ori|rmse_pos' "$evaluation" || true
}

method_order_for_repetition() {
  local repetition="$1"

  if (( repetition % 2 == 1 )); then
    printf '%s\n' baseline pose_only
  else
    printf '%s\n' pose_only baseline
  fi
}

run_euroc_phase() {
  local sequences=(
    V1_01_easy
    V1_02_medium
    MH_03_medium
  )

  for sequence in "${sequences[@]}"; do
    for repetition in 1 2 3; do
      local run_id=$((RUN_BASE + repetition - 1))

      while IFS= read -r method; do
        run_euroc_one \
          "$sequence" \
          "$method" \
          "$repetition" \
          "$run_id" || return 1
      done < <(method_order_for_repetition "$repetition")
    done
  done
}

run_uzh_phase() {
  local sequences=(
    outdoor_45_1
    outdoor_forward_1
  )

  for sequence in "${sequences[@]}"; do
    for repetition in 1 2 3; do
      while IFS= read -r method; do
        run_uzh_one \
          "$sequence" \
          "$method" \
          "$repetition" || return 1
      done < <(method_order_for_repetition "$repetition")
    done
  done
}

main() {
  check_prerequisites || return 1
  init_manifest

  case "$PHASE" in
    euroc)
      run_euroc_phase
      ;;
    uzh)
      run_uzh_phase
      ;;
    all)
      run_euroc_phase || return 1
      run_uzh_phase
      ;;
    *)
      fail "PHASE must be euroc, uzh, or all"
      return 1
      ;;
  esac

  local status=$?

  echo
  log "Phase completed with status=$status"
  printf 'manifest=%s\n' "$MANIFEST"

  return "$status"
}

main "$@"
