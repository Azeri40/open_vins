#!/usr/bin/env bash
set -euo pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
OPENVINS="${OPENVINS:-$ROOT/catkin_ws/src/open_vins}"
IMAGE="${IMAGE:-ov_ros1:latest}"
REPORT_DIR="$ROOT/reports/implementation_analysis"
LOG="$REPORT_DIR/pose_only_geometry_cpp.log"

mkdir -p "$REPORT_DIR"

branch="$(git -C "$OPENVINS" branch --show-current)"
if [[ "$branch" != "po-geometry" ]]; then
  echo "ERROR: expected branch po-geometry, found $branch" >&2
  exit 1
fi

docker run --rm \
  --user "$(id -u):$(id -g)" \
  --volume "$ROOT:$ROOT:rw" \
  --workdir "$OPENVINS" \
  "$IMAGE" \
  bash -lc '
    set -euo pipefail

    g++ \
      -std=c++14 \
      -O2 \
      -Wall \
      -Wextra \
      -Wpedantic \
      -I/usr/include/eigen3 \
      -I"$PWD/ov_msckf/src" \
      "$PWD/ov_msckf/src/update/PoseOnlyGeometry.cpp" \
      "$PWD/ov_msckf/tests/test_pose_only_geometry.cpp" \
      -o /tmp/test_pose_only_geometry

    /tmp/test_pose_only_geometry
  ' 2>&1 | tee "$LOG"

grep -q \
  'ALL C++ GEOMETRY TESTS PASSED' \
  "$LOG"

echo "C++ POSE-ONLY GEOMETRY MILESTONE PASSED"
echo "Log: $LOG"
