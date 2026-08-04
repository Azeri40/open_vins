\
#!/usr/bin/env python3
"""
Guarded PO-MSCKF live-integration patch for the pinned OpenVINS tree.

Changes:
  * add optional `use_pose_only` manager option, default false;
  * construct both conventional and pose-only updaters;
  * route only the MSCKF visual update through the selected updater;
  * keep conventional mode unchanged by default;
  * avoid publishing nonexistent triangulated PO points;
  * expose the switch in ROS1/ROS2 launch files.

The script is idempotent and fails if an expected source anchor is absent.
"""

from pathlib import Path
import os

root = Path(os.environ.get("OPENVINS", ""))
if not root:
    raise SystemExit("ERROR: OPENVINS is not set")
if not root.is_dir():
    raise SystemExit(f"ERROR: OPENVINS is not a directory: {root}")


def read(relative: str):
    path = root / relative
    if not path.is_file():
        raise RuntimeError(f"missing file: {path}")
    return path, path.read_text(encoding="utf-8")


def write(path: Path, text: str) -> None:
    path.write_text(text, encoding="utf-8")
    print(f"Updated: {path}")


def insert_after_once(text: str, anchor: str, addition: str, label: str) -> str:
    if addition in text:
        print(f"Already present: {label}")
        return text
    count = text.count(anchor)
    if count != 1:
        raise RuntimeError(
            f"{label}: expected exactly one anchor, found {count}\nANCHOR:\n{anchor}"
        )
    return text.replace(anchor, anchor + addition, 1)


def replace_once(text: str, old: str, new: str, label: str) -> str:
    if new in text:
        print(f"Already patched: {label}")
        return text
    count = text.count(old)
    if count != 1:
        raise RuntimeError(
            f"{label}: expected exactly one target, found {count}\nTARGET:\n{old}"
        )
    return text.replace(old, new, 1)


# VioManagerOptions.h
path, text = read("ov_msckf/src/core/VioManagerOptions.h")

text = insert_after_once(
    text,
    "  double dt_slam_delay = 2.0;\n",
    "\n  /// Select the direct pose-only MSCKF visual updater.\n"
    "  /// False preserves the original OpenVINS update path.\n"
    "  bool use_pose_only = false;\n",
    "VioManagerOptions use_pose_only field",
)

text = insert_after_once(
    text,
    '      parser->parse_config("dt_slam_delay", dt_slam_delay);\n',
    '      parser->parse_config("use_pose_only", use_pose_only, false);\n',
    "VioManagerOptions use_pose_only parser",
)

text = insert_after_once(
    text,
    '    PRINT_DEBUG("  - dt_slam_delay: %.1f\\n", dt_slam_delay);\n',
    '    PRINT_DEBUG("  - use pose-only MSCKF updater: %d\\n", (int)use_pose_only);\n',
    "VioManagerOptions use_pose_only print",
)

write(path, text)

# VioManager.h
path, text = read("ov_msckf/src/core/VioManager.h")

text = insert_after_once(
    text,
    "class UpdaterMSCKF;\n",
    "class UpdaterPOMSCKF;\n",
    "VioManager UpdaterPOMSCKF forward declaration",
)

text = insert_after_once(
    text,
    "  std::shared_ptr<UpdaterMSCKF> updaterMSCKF;\n",
    "\n  /// Direct pose-only MSCKF feature updater\n"
    "  std::shared_ptr<UpdaterPOMSCKF> updaterPOMSCKF;\n",
    "VioManager UpdaterPOMSCKF member",
)

write(path, text)

# VioManager.cpp
path, text = read("ov_msckf/src/core/VioManager.cpp")

text = insert_after_once(
    text,
    '#include "update/UpdaterMSCKF.h"\n',
    '#include "update/UpdaterPOMSCKF.h"\n',
    "VioManager UpdaterPOMSCKF include",
)

text = insert_after_once(
    text,
    "  updaterMSCKF = std::make_shared<UpdaterMSCKF>(params.msckf_options, params.featinit_options);\n",
    "  updaterPOMSCKF = std::make_shared<UpdaterPOMSCKF>(params.msckf_options);\n"
    '  PRINT_INFO("[VIO]: MSCKF visual updater mode: %s\\n",\n'
    '             params.use_pose_only ? "POSE-ONLY" : "CONVENTIONAL");\n',
    "VioManager updater construction",
)

text = replace_once(
    text,
    "  updaterMSCKF->update(state, featsup_MSCKF);\n",
    "  if (params.use_pose_only) {\n"
    "    updaterPOMSCKF->update(state, featsup_MSCKF);\n"
    "  } else {\n"
    "    updaterMSCKF->update(state, featsup_MSCKF);\n"
    "  }\n",
    "VioManager updater routing",
)

text = replace_once(
    text,
    "  // Save all the MSCKF features used in the update\n"
    "  for (auto const &feat : featsup_MSCKF) {\n"
    "    good_features_MSCKF.push_back(feat->p_FinG);\n"
    "    feat->to_delete = true;\n"
    "  }\n",
    "  // Save conventional triangulated MSCKF points for visualization.\n"
    "  // The pose-only updater intentionally does not reconstruct p_FinG.\n"
    "  if (params.use_pose_only) {\n"
    "    for (auto const &feat : featsup_MSCKF) {\n"
    "      feat->to_delete = true;\n"
    "    }\n"
    "  } else {\n"
    "    for (auto const &feat : featsup_MSCKF) {\n"
    "      good_features_MSCKF.push_back(feat->p_FinG);\n"
    "      feat->to_delete = true;\n"
    "    }\n"
    "  }\n",
    "VioManager pose-only visualization handling",
)

write(path, text)

# ROS1 launch files
for relative in (
    "ov_msckf/launch/serial.launch",
    "ov_msckf/launch/subscribe.launch",
    "ov_msckf/launch/simulation.launch",
):
    path, text = read(relative)

    text = insert_after_once(
        text,
        '    <arg name="use_stereo"  default="true" />\n',
        '    <arg name="use_pose_only" default="false" />\n',
        f"{relative} use_pose_only argument",
    )

    lines = text.splitlines()
    if not any('name="use_pose_only"' in line and "<param" in line for line in lines):
        matches = [
            index for index, line in enumerate(lines)
            if '<param name="use_stereo"' in line
        ]
        if len(matches) != 1:
            raise RuntimeError(
                f"{relative}: expected one use_stereo parameter line, "
                f"found {len(matches)}"
            )
        index = matches[0]
        indent = lines[index][:len(lines[index]) - len(lines[index].lstrip())]
        lines.insert(
            index + 1,
            indent
            + '<param name="use_pose_only" type="bool" value="$(arg use_pose_only)" />',
        )
        text = "\n".join(lines) + "\n"
    else:
        print(f"Already present: {relative} use_pose_only parameter")

    write(path, text)

# ROS2 launch file
path, text = read("ov_msckf/launch/subscribe.launch.py")

ros2_anchor = (
    '    DeclareLaunchArgument(\n'
    '        name="use_stereo",\n'
    '        default_value="true",\n'
    '        description="if we have more than 1 camera, if we should try to track stereo constraints between pairs",\n'
    '    ),\n'
)
ros2_addition = (
    '    DeclareLaunchArgument(\n'
    '        name="use_pose_only",\n'
    '        default_value="false",\n'
    '        description="select the direct pose-only MSCKF visual updater",\n'
    '    ),\n'
)

text = insert_after_once(
    text,
    ros2_anchor,
    ros2_addition,
    "ROS2 use_pose_only launch argument",
)

text = insert_after_once(
    text,
    '            {"use_stereo": LaunchConfiguration("use_stereo")},\n',
    '            {"use_pose_only": LaunchConfiguration("use_pose_only")},\n',
    "ROS2 use_pose_only node parameter",
)

write(path, text)

print("\nPO integration patch applied successfully.")
print("Default behavior remains conventional because use_pose_only=false.")
