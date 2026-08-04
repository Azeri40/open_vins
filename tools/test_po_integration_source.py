\
#!/usr/bin/env python3
"""Static source assertions for the guarded PO-MSCKF integration patch."""

from pathlib import Path
import os

root = Path(os.environ.get("OPENVINS", ""))
if not root.is_dir():
    raise SystemExit(f"ERROR: invalid OPENVINS: {root}")


def text(relative: str) -> str:
    path = root / relative
    if not path.is_file():
        raise AssertionError(f"missing file: {path}")
    return path.read_text(encoding="utf-8")


options = text("ov_msckf/src/core/VioManagerOptions.h")
manager_h = text("ov_msckf/src/core/VioManager.h")
manager_cpp = text("ov_msckf/src/core/VioManager.cpp")

assert "bool use_pose_only = false;" in options
assert 'parse_config("use_pose_only", use_pose_only, false)' in options
assert "use pose-only MSCKF updater" in options

assert "class UpdaterPOMSCKF;" in manager_h
assert "std::shared_ptr<UpdaterMSCKF> updaterMSCKF;" in manager_h
assert "std::shared_ptr<UpdaterPOMSCKF> updaterPOMSCKF;" in manager_h

assert '#include "update/UpdaterPOMSCKF.h"' in manager_cpp
assert "std::make_shared<UpdaterMSCKF>" in manager_cpp
assert "std::make_shared<UpdaterPOMSCKF>" in manager_cpp
assert "if (params.use_pose_only)" in manager_cpp
assert "updaterPOMSCKF->update(state, featsup_MSCKF);" in manager_cpp
assert "updaterMSCKF->update(state, featsup_MSCKF);" in manager_cpp
assert "does not reconstruct p_FinG" in manager_cpp

for relative in (
    "ov_msckf/launch/serial.launch",
    "ov_msckf/launch/subscribe.launch",
    "ov_msckf/launch/simulation.launch",
):
    launch = text(relative)
    assert '<arg name="use_pose_only" default="false" />' in launch
    assert '<param name="use_pose_only"' in launch
    assert 'value="$(arg use_pose_only)"' in launch

ros2 = text("ov_msckf/launch/subscribe.launch.py")
assert 'name="use_pose_only"' in ros2
assert 'default_value="false"' in ros2
assert '{"use_pose_only": LaunchConfiguration("use_pose_only")}' in ros2

assert (root / "ov_msckf/src/update/UpdaterMSCKF.cpp").is_file()
assert (root / "ov_msckf/src/update/UpdaterPOMSCKF.cpp").is_file()

print("PASS option defaults to conventional mode")
print("PASS optional configuration parsing")
print("PASS both updater instances are retained")
print("PASS guarded conventional/pose-only routing")
print("PASS pose-only visualization avoids fake landmark points")
print("PASS ROS1 and ROS2 launch switches")
print("ALL PO INTEGRATION SOURCE CHECKS PASSED")
