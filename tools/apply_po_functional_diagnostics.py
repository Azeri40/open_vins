#!/usr/bin/env python3
# Apply functional diagnostics to the locally integrated PO-MSCKF branch.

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
        raise RuntimeError(f"missing file: {path}")
    return path.read_text(encoding="utf-8")


def write(path: Path, text: str) -> None:
    path.write_text(text, encoding="utf-8")
    print(f"Updated: {path}")


def replace_once(text: str, old: str, new: str, label: str) -> str:
    if new in text:
        print(f"Already patched: {label}")
        return text
    count = text.count(old)
    if count != 1:
        raise RuntimeError(
            f"{label}: expected one target, found {count}\nTARGET:\n{old}"
        )
    return text.replace(old, new, 1)


def insert_after_once(text: str, anchor: str, addition: str, label: str) -> str:
    if addition in text:
        print(f"Already present: {label}")
        return text
    count = text.count(anchor)
    if count != 1:
        raise RuntimeError(
            f"{label}: expected one anchor, found {count}\nANCHOR:\n{anchor}"
        )
    return text.replace(anchor, anchor + addition, 1)


# UpdaterPOMSCKF.cpp
path = openvins / "ov_msckf/src/update/UpdaterPOMSCKF.cpp"
text = read(path)

stats_anchor = """  _last_stats = UpdaterPOMSCKFStats{};
  _last_stats.features_input = feature_vec.size();
"""

stats_addition = '''
  // PO_FUNCTIONAL_DIAGNOSTICS_V1
  const auto emit_stats = [&](const char *stage) {
    PRINT_ALL(
        "[PO-MSCKF]: stage=%s input=%d remaining=%d clean=%d "
        "too_short=%d build_reject=%d numerical_reject=%d "
        "chi2_reject=%d accepted=%d rows=%d->%d cols=%d ekf=%d\\n",
        stage,
        static_cast<int>(_last_stats.features_input),
        static_cast<int>(feature_vec.size()),
        static_cast<int>(_last_stats.features_after_cleaning),
        static_cast<int>(_last_stats.features_too_short),
        static_cast<int>(_last_stats.features_build_rejected),
        static_cast<int>(_last_stats.features_numerical_rejected),
        static_cast<int>(_last_stats.features_chi2_rejected),
        static_cast<int>(_last_stats.features_accepted),
        static_cast<int>(_last_stats.raw_residual_rows),
        static_cast<int>(_last_stats.compressed_residual_rows),
        static_cast<int>(_last_stats.active_state_columns),
        static_cast<int>(_last_stats.ekf_update_applied));
  };
'''

text = insert_after_once(
    text, stats_anchor, stats_addition, "PO updater statistics lambda"
)

text = replace_once(
    text,
    """  if (!state || feature_vec.empty()) {
    return false;
  }
""",
    """  if (!state || feature_vec.empty()) {
    emit_stats("invalid_or_empty_input");
    return false;
  }
""",
    "PO invalid/empty input diagnostic",
)

text = replace_once(
    text,
    """    PRINT_WARNING(
        YELLOW
        "[PO-MSCKF]: invalid updater noise or chi-square options\\n"
        RESET);
    return false;
""",
    """    PRINT_WARNING(
        YELLOW
        "[PO-MSCKF]: invalid updater noise or chi-square options\\n"
        RESET);
    emit_stats("invalid_options");
    return false;
""",
    "PO invalid options diagnostic",
)

text = replace_once(
    text,
    """  if (feature_vec.empty()) {
    return false;
  }

  std::size_t max_measurement_rows = 0;
""",
    """  if (feature_vec.empty()) {
    emit_stats("after_cleaning_empty");
    return false;
  }

  std::size_t max_measurement_rows = 0;
""",
    "PO after-cleaning diagnostic",
)

text = replace_once(
    text,
    """  if (max_measurement_rows == 0 ||
      max_state_columns == 0) {
    return false;
  }
""",
    """  if (max_measurement_rows == 0 ||
      max_state_columns == 0) {
    emit_stats("zero_capacity");
    return false;
  }
""",
    "PO zero-capacity diagnostic",
)

text = replace_once(
    text,
    """  if (used_rows == 0 ||
      used_columns == 0) {
    return false;
  }
""",
    """  if (used_rows == 0 ||
      used_columns == 0) {
    emit_stats("no_accepted_rows");
    return false;
  }
""",
    "PO no-accepted-rows diagnostic",
)

text = replace_once(
    text,
    """  if (H_big.rows() < 1 ||
      residual_big.rows() < 1 ||
      H_big.rows() != residual_big.rows() ||
      !H_big.allFinite() ||
      !residual_big.allFinite()) {
    return false;
  }
""",
    """  if (H_big.rows() < 1 ||
      residual_big.rows() < 1 ||
      H_big.rows() != residual_big.rows() ||
      !H_big.allFinite() ||
      !residual_big.allFinite()) {
    emit_stats("compression_invalid");
    return false;
  }
""",
    "PO compression diagnostic",
)

old_success_print = """  PRINT_ALL(
      "[PO-MSCKF]: considered=%d clean=%d accepted=%d "
      "build_reject=%d chi2_reject=%d rows=%d->%d cols=%d\\n",
      static_cast<int>(_last_stats.features_input),
      static_cast<int>(_last_stats.features_after_cleaning),
      static_cast<int>(_last_stats.features_accepted),
      static_cast<int>(_last_stats.features_build_rejected),
      static_cast<int>(_last_stats.features_chi2_rejected),
      static_cast<int>(_last_stats.raw_residual_rows),
      static_cast<int>(_last_stats.compressed_residual_rows),
      static_cast<int>(_last_stats.active_state_columns));
"""

text = replace_once(
    text,
    old_success_print,
    '  emit_stats("ekf_update");\n',
    "PO successful-update diagnostic",
)

write(path, text)


# VioManager.cpp
path = openvins / "ov_msckf/src/core/VioManager.cpp"
text = read(path)

old_route = """  if (params.use_pose_only) {
    updaterPOMSCKF->update(state, featsup_MSCKF);
  } else {
    updaterMSCKF->update(state, featsup_MSCKF);
  }
"""

new_route = """  const std::size_t msckf_features_supplied =
      featsup_MSCKF.size();
  bool pose_only_update_applied = false;

  if (params.use_pose_only) {
    pose_only_update_applied =
        updaterPOMSCKF->update(
            state,
            featsup_MSCKF);

    PRINT_ALL(
        "[PO-ROUTING]: supplied=%d remaining=%d ekf=%d\\n",
        static_cast<int>(msckf_features_supplied),
        static_cast<int>(featsup_MSCKF.size()),
        static_cast<int>(pose_only_update_applied));
  } else {
    updaterMSCKF->update(state, featsup_MSCKF);
  }
"""

text = replace_once(
    text, old_route, new_route, "VioManager PO routing diagnostic"
)
write(path, text)


# serial.launch
path = openvins / "ov_msckf/launch/serial.launch"
text = read(path)

text = insert_after_once(
    text,
    '    <arg name="use_pose_only" default="false" />\n',
    '    <arg name="max_slam" default="50" />\n',
    "serial.launch max_slam argument",
)

text = insert_after_once(
    text,
    '        <param name="use_pose_only" type="bool" value="$(arg use_pose_only)" />\n',
    '        <param name="max_slam" type="int" value="$(arg max_slam)" />\n',
    "serial.launch max_slam parameter",
)

write(path, text)


# setup.sh
path = root / "setup.sh"
text = read(path)

text = insert_after_once(
    text,
    '  local RUN_ALGORITHM="ov_baseline"\n',
    '  local MAX_SLAM_VALUE="${MAX_SLAM:-50}"\n',
    "setup MAX_SLAM variable",
)

case_anchor = """  case "${POSE_ONLY_VALUE,,}" in
    1|true|yes|on)
      USE_POSE_ONLY="true"
      RUN_ALGORITHM="po_openvins"
      ;;
    0|false|no|off|"")
      ;;
    *)
      die "POSE_ONLY must be 0/1, false/true, yes/no, or on/off"
      ;;
  esac
"""

case_addition = """
  [[ "$MAX_SLAM_VALUE" =~ ^[0-9]+$ ]] ||
    die "MAX_SLAM must be a non-negative integer"
"""

text = insert_after_once(
    text, case_anchor, case_addition, "setup MAX_SLAM validation"
)

duplicate_algorithm = '    echo "algorithm=$algorithm"\n'
if duplicate_algorithm in text:
    text = text.replace(duplicate_algorithm, "", 1)
    print("Removed duplicate metadata algorithm")
elif text.count('    echo "algorithm=$RUN_ALGORITHM"\n') == 1:
    print("Duplicate metadata algorithm is already removed")
else:
    raise RuntimeError("Could not resolve metadata algorithm fields")

text = insert_after_once(
    text,
    '    echo "use_pose_only=$USE_POSE_ONLY"\n',
    '    echo "max_slam=$MAX_SLAM_VALUE"\n',
    "setup max_slam metadata",
)

text = insert_after_once(
    text,
    '        use_pose_only:="$USE_POSE_ONLY" \\\n',
    '        max_slam:="$MAX_SLAM_VALUE" \\\n',
    "setup max_slam roslaunch argument",
)

write(path, text)

print("\nFunctional diagnostics patch applied.")
print("Next run must use POSE_ONLY=1 MAX_SLAM=0 VERBOSITY=ALL.")
