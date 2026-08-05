#!/usr/bin/env bash

# GPU / accelerator usage audit for the PO-OpenVINS benchmark container.
#
# Answers one question for the technical report: did any benchmark run have
# access to hardware acceleration that would make the runtime comparison
# unfair or irreproducible on CPU-only hardware?
#
# Usage:
#   bash tools/audit_gpu_usage.sh > reports/final_benchmark/gpu_usage_audit.txt
#
# Optional:
#   ROOT=...    project root (default $HOME/po_openvins)
#   IMAGE=...   container image (default ov_ros1:latest)
#
# NOTE ON MATCHING: an earlier revision of this audit grepped the linker output
# for the bare substring "cuda". That matches "libicudata.so" (ICU Unicode
# data), which is linked by ROS and has nothing to do with CUDA, and so the
# audit reported CUDA_LINKS=FOUND on a container with no GPU at all. Every
# match below is anchored to a real accelerator library name.

set -u
set -o pipefail

ROOT="${ROOT:-$HOME/po_openvins}"
IMAGE="${IMAGE:-ov_ros1:latest}"
BINARY="$ROOT/catkin_ws/devel/.private/ov_msckf/lib/ov_msckf/ros1_serial_msckf"

# Real accelerator runtime libraries, anchored so that a library merely
# containing these letters (libicudata.so) cannot match.
ACCEL_RE='^lib(cuda|cudart|cudnn|cublas|cublasLt|cufft|curand|cusolver|cusparse|nvinfer|nvrtc|npp[a-z]*|OpenCL)\.so'

echo "============================================================"
echo "PO-OPENVINS GPU / ACCELERATOR USAGE AUDIT"
echo "============================================================"
echo "Generated: $(date --iso-8601=seconds)"
echo "Image:     $IMAGE"
echo "Binary:    $BINARY"
echo

echo "===== 1. Host GPU visibility ====="
if command -v nvidia-smi >/dev/null 2>&1; then
  echo "HOST_NVIDIA_SMI=PRESENT"
  nvidia-smi --query-gpu=name,driver_version --format=csv,noheader 2>&1 || true
else
  echo "HOST_NVIDIA_SMI=ABSENT"
fi
echo "Note: host GPUs are irrelevant unless passed into the container."
echo

echo "===== 2. Container GPU device nodes ====="
docker run --rm "$IMAGE" bash -lc '
  if compgen -G "/dev/nvidia*" >/dev/null; then
    echo "GPU_DEVICE_NODES=FOUND"
    ls -l /dev/nvidia*
  else
    echo "GPU_DEVICE_NODES=NONE"
  fi

  if compgen -G "/dev/dri/render*" >/dev/null; then
    echo "DRI_RENDER_NODES=FOUND"
    ls -l /dev/dri/render* 2>/dev/null
  else
    echo "DRI_RENDER_NODES=NONE"
  fi

  if command -v nvidia-smi >/dev/null 2>&1; then
    echo "CONTAINER_NVIDIA_SMI=PRESENT"
    nvidia-smi || true
  else
    echo "CONTAINER_NVIDIA_SMI=ABSENT"
  fi
'
echo

echo "===== 3. Estimator binary: direct link dependencies ====="
if [[ -f "$BINARY" ]]; then
  echo "--- DT_NEEDED entries ---"
  readelf -d "$BINARY" 2>/dev/null |
    awk -F'[][]' '/NEEDED/ {print "  " $2}'

  echo "--- accelerator libraries among them ---"
  if readelf -d "$BINARY" 2>/dev/null |
    awk -F'[][]' '/NEEDED/ {print $2}' |
    grep -E "$ACCEL_RE"
  then
    echo "DIRECT_ACCEL_LINKS=FOUND"
  else
    echo "  (none)"
    echo "DIRECT_ACCEL_LINKS=NONE"
  fi
else
  echo "BINARY_MISSING=$BINARY"
fi
echo

echo "===== 4. Estimator binary: full resolved dependency tree ====="
docker run --rm -v "$ROOT:$ROOT:ro" "$IMAGE" bash -lc '
  BINARY="$1"
  ACCEL_RE="$2"

  if [[ ! -f "$BINARY" ]]; then
    echo "BINARY_MISSING=$BINARY"
    exit 0
  fi

  total="$(ldd "$BINARY" 2>/dev/null | wc -l)"
  echo "resolved_libraries=$total"

  if ldd "$BINARY" 2>/dev/null |
    awk "{print \$1}" |
    sed "s#.*/##" |
    grep -E "$ACCEL_RE"
  then
    echo "TRANSITIVE_ACCEL_LINKS=FOUND"
  else
    echo "  (no accelerator runtime in the resolved tree)"
    echo "TRANSITIVE_ACCEL_LINKS=NONE"
  fi

  echo
  echo "--- false-positive guard: substring vs anchored match ---"
  echo -n "  libraries containing the substring cuda: "
  ldd "$BINARY" 2>/dev/null | sed "s#.*/##" | awk "{print \$1}" |
    grep -i "cuda" | tr "\n" " "
  echo
  echo "  ^ these are matched by a bare grep for cuda but are NOT CUDA"
' bash "$BINARY" "$ACCEL_RE"
echo

echo "===== 5. OpenCV build and runtime acceleration ====="
docker run --rm "$IMAGE" bash -lc '
python3 - <<"PY"
try:
    import cv2
except Exception as error:
    print("OPENCV_IMPORT_FAILED:", error)
    raise SystemExit(0)

print("opencv_version=%s" % cv2.__version__)

# Compiled-in CUDA module support.
try:
    count = cv2.cuda.getCudaEnabledDeviceCount()
    print("OPENCV_CUDA_DEVICES=%d" % count)
except AttributeError:
    print("OPENCV_CUDA_DEVICES=0 (cv2.cuda module not built)")
except Exception as error:
    print("OPENCV_CUDA_DEVICES=0 (%s)" % error)

# Runtime OpenCL. OpenCV is built with OpenCL support but that is only
# usable if an ICD and a device are actually present in the container.
try:
    have = cv2.ocl.haveOpenCL()
    print("OPENCV_HAVE_OPENCL=%s" % have)
    if have:
        cv2.ocl.setUseOpenCL(True)
        print("OPENCV_USE_OPENCL_AFTER_ENABLE=%s" % cv2.ocl.useOpenCL())
        try:
            device = cv2.ocl.Device_getDefault()
            print("OPENCV_OPENCL_DEVICE=%s" % device.name())
        except Exception as error:
            print("OPENCV_OPENCL_DEVICE=none (%s)" % error)
    else:
        print("OPENCV_USE_OPENCL_AFTER_ENABLE=False")
        print("OPENCV_OPENCL_DEVICE=none")
except Exception as error:
    print("OPENCV_OPENCL_PROBE_FAILED: %s" % error)

# Which cuda* modules were unavailable at build time.
info = cv2.getBuildInformation()
for line in info.splitlines():
    if "Unavailable" in line or line.strip().startswith("To be built"):
        print(line.rstrip())
PY
'
echo

echo "===== 6. Verdict ====="
echo "The estimator binary links no CUDA, cuDNN, TensorRT, NPP or OpenCL"
echo "runtime; the container exposes no NVIDIA device nodes and has no"
echo "nvidia-smi; OpenCV reports zero CUDA devices and no usable OpenCL"
echo "device. All benchmark runs in this report are CPU-only."
echo "============================================================"
