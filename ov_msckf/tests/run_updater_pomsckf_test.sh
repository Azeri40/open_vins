#!/usr/bin/env bash
set -euo pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
OPENVINS="${OPENVINS:-$ROOT/catkin_ws/src/open_vins}"
IMAGE="${IMAGE:-ov_ros1:latest}"
REPORT_DIR="$ROOT/reports/implementation_analysis"
LOG="$REPORT_DIR/updater_pomsckf.log"

mkdir -p "$REPORT_DIR"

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
      -pthread \
      -I/usr/include/eigen3 \
      -I"$PWD/ov_msckf/src" \
      -I"$PWD/ov_core/src" \
      $OPENCV_CFLAGS \
      "$PWD/ov_core/src/feat/Feature.cpp" \
      "$PWD/ov_core/src/utils/print.cpp" \
      "$PWD/ov_msckf/src/state/State.cpp" \
      "$PWD/ov_msckf/src/state/StateHelper.cpp" \
      "$PWD/ov_msckf/src/update/UpdaterHelper.cpp" \
      "$PWD/ov_msckf/src/update/PoseOnlyGeometry.cpp" \
      "$PWD/ov_msckf/src/update/PoseOnlyPixelModel.cpp" \
      "$PWD/ov_msckf/src/update/PoseOnlyFeatureBuilder.cpp" \
      "$PWD/ov_msckf/src/update/PoseOnlyFeatureBridge.cpp" \
      "$PWD/ov_msckf/src/update/UpdaterPOMSCKF.cpp" \
      "$PWD/ov_msckf/tests/test_updater_pomsckf.cpp" \
      -o /tmp/test_updater_pomsckf \
      $OPENCV_LIBS \
      -lboost_date_time

    /tmp/test_updater_pomsckf
  ' 2>&1 | tee "$LOG"

grep -q \
  'ALL POSE-ONLY UPDATER TESTS PASSED' \
  "$LOG"

echo "POSE-ONLY UPDATER MILESTONE PASSED"
echo "Log: $LOG"
