#!/usr/bin/env bash
set -u

ROOT="${ROOT:-$HOME/po_openvins}"
OPENVINS="${OPENVINS:-$ROOT/catkin_ws/src/open_vins}"

SOURCE="$OPENVINS/ov_msckf/tests/test_pose_only_numerical_safety.cpp"
INCLUDE_DIR="$OPENVINS/ov_msckf/src/update"

docker run --rm \
  --user "$(id -u):$(id -g)" \
  --volume "$ROOT:$ROOT:rw" \
  --workdir "$OPENVINS" \
  ov_ros1:latest \
  bash -lc '
    source_file="$1"
    include_dir="$2"
    executable="/tmp/test_pose_only_numerical_safety"

    g++ \
      -std=c++14 \
      -Wall \
      -Wextra \
      -Werror \
      -I/usr/include/eigen3 \
      -I"$include_dir" \
      "$source_file" \
      -o "$executable"

    "$executable"
  ' bash \
  "$SOURCE" \
  "$INCLUDE_DIR"

STATUS=$?

if [[ "$STATUS" -eq 0 ]]; then
  echo "POSE-ONLY NUMERICAL SAFETY MILESTONE PASSED"
else
  echo "POSE-ONLY NUMERICAL SAFETY MILESTONE FAILED: $STATUS"
fi
