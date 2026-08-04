#!/usr/bin/env bash
set -euo pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
OPENVINS="${OPENVINS:-$ROOT/catkin_ws/src/open_vins}"
IMAGE="${IMAGE:-ov_ros1:latest}"
REPORT_DIR="$ROOT/reports/implementation_analysis"
LOG="$REPORT_DIR/pose_only_pixel_model.log"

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

    if pkg-config --exists opencv4; then
      OPENCV_CFLAGS="$(pkg-config --cflags opencv4)"
      OPENCV_LIBS="$(pkg-config --libs opencv4)"
    elif pkg-config --exists opencv; then
      OPENCV_CFLAGS="$(pkg-config --cflags opencv)"
      OPENCV_LIBS="$(pkg-config --libs opencv)"
    else
      echo "ERROR: OpenCV pkg-config entry not found" >&2
      exit 1
    fi

    g++ \
      -std=c++14 \
      -O2 \
      -Wall \
      -Wextra \
      -Wpedantic \
      -I/usr/include/eigen3 \
      -I"$PWD/ov_msckf/src" \
      -I"$PWD/ov_core/src" \
      $OPENCV_CFLAGS \
      "$PWD/ov_msckf/src/update/PoseOnlyGeometry.cpp" \
      "$PWD/ov_msckf/src/update/PoseOnlyPixelModel.cpp" \
      "$PWD/ov_msckf/tests/test_pose_only_pixel_model.cpp" \
      -o /tmp/test_pose_only_pixel_model \
      $OPENCV_LIBS

    /tmp/test_pose_only_pixel_model
  ' 2>&1 | tee "$LOG"

grep -q \
  'ALL POSE-ONLY PIXEL MODEL TESTS PASSED' \
  "$LOG"

echo "POSE-ONLY PIXEL MODEL MILESTONE PASSED"
echo "Log: $LOG"
