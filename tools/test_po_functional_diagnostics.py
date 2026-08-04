#!/usr/bin/env python3
# Static checks for the PO functional diagnostic patch.

from pathlib import Path
import os

root = Path(os.environ.get("ROOT", ""))
openvins = Path(os.environ.get("OPENVINS", ""))

if not root.is_dir():
    raise SystemExit(f"ERROR: invalid ROOT: {root}")
if not openvins.is_dir():
    raise SystemExit(f"ERROR: invalid OPENVINS: {openvins}")


def read(path: Path) -> str:
    if not path.is_file():
        raise AssertionError(f"missing file: {path}")
    return path.read_text(encoding="utf-8")


updater = read(openvins / "ov_msckf/src/update/UpdaterPOMSCKF.cpp")
manager = read(openvins / "ov_msckf/src/core/VioManager.cpp")
launch = read(openvins / "ov_msckf/launch/serial.launch")
setup = read(root / "setup.sh")

assert "PO_FUNCTIONAL_DIAGNOSTICS_V1" in updater
assert 'emit_stats("invalid_or_empty_input")' in updater
assert 'emit_stats("after_cleaning_empty")' in updater
assert 'emit_stats("no_accepted_rows")' in updater
assert 'emit_stats("compression_invalid")' in updater
assert 'emit_stats("ekf_update")' in updater
assert "too_short=%d" in updater
assert "build_reject=%d" in updater
assert "numerical_reject=%d" in updater
assert "chi2_reject=%d" in updater

assert "[PO-ROUTING]: supplied=%d remaining=%d ekf=%d" in manager
assert "msckf_features_supplied" in manager
assert "pose_only_update_applied" in manager

assert '<arg name="max_slam" default="50" />' in launch
assert '<param name="max_slam" type="int" value="$(arg max_slam)" />' in launch

assert 'local MAX_SLAM_VALUE="${MAX_SLAM:-50}"' in setup
assert 'max_slam:="$MAX_SLAM_VALUE"' in setup
assert 'echo "max_slam=$MAX_SLAM_VALUE"' in setup
assert setup.count('echo "algorithm=$RUN_ALGORITHM"') == 1
assert 'echo "algorithm=$algorithm"' not in setup

print("PASS unconditional PO updater summaries")
print("PASS PO routing supplied/remaining diagnostics")
print("PASS max_slam launch override")
print("PASS MAX_SLAM runner plumbing")
print("PASS unambiguous metadata fields")
print("ALL PO FUNCTIONAL DIAGNOSTIC SOURCE CHECKS PASSED")
