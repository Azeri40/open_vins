#!/usr/bin/env python3
"""Apply the PO-MSCKF EKF Jacobian-sign fix and strengthen the updater test."""

from pathlib import Path
import os

openvins = Path(os.environ.get("OPENVINS", ""))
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


# ---------------------------------------------------------------------------
# Production fix: convert residual Jacobian dr/dx into OpenVINS measurement
# Jacobian dh/dx before chi-square gating and StateHelper::EKFUpdate.
# ---------------------------------------------------------------------------
path = openvins / "ov_msckf/src/update/UpdaterPOMSCKF.cpp"
text = read(path)

old = """    Eigen::MatrixXd H =
        bridge_result.measurement.H_clones;
"""

new = """    // PO_EKF_SIGN_FIX_V1
    // The geometry/builder layer returns the finite-difference Jacobian
    // of r = z_measured - h(x), i.e. dr/dx. OpenVINS EKFUpdate consumes
    // the same innovation r together with H = dh/dx, so negate once at
    // this boundary. H*P*H^T and chi-square gating are sign-invariant.
    Eigen::MatrixXd H =
        -bridge_result.measurement.H_clones;
"""

text = replace_once(text, old, new, "PO EKF Jacobian sign")
write(path, text)


# ---------------------------------------------------------------------------
# Regression test: the old test only proved that the state changed. A wrong
# global sign also changes the state, but increases the innovation. Require
# one accepted update to reduce the same feature's residual norm.
# ---------------------------------------------------------------------------
path = openvins / "ov_msckf/tests/test_updater_pomsckf.cpp"
text = read(path)

text = insert_after_once(
    text,
    '#include "update/PoseOnlyGeometry.h"\n',
    '#include "update/PoseOnlyFeatureBridge.h"\n',
    "bridge include",
)

text = insert_after_once(
    text,
    "using ov_msckf::PoseOnlyFeatureBuilderOptions;\n",
    "using ov_msckf::PoseOnlyFeatureBridge;\n"
    "using ov_msckf::PoseOnlyFeatureBridgeResult;\n",
    "bridge using declarations",
)

before_anchor = """  std::vector<std::shared_ptr<ov_core::Feature>>
      features{feature};

  const Eigen::VectorXd current_before =
"""

before_addition = """  PoseOnlyFeatureBridgeResult measurement_before;
  require(
      PoseOnlyFeatureBridge::build(
          fixture.state,
          feature,
          builderOptions(),
          measurement_before),
      "failed to build pre-update PO measurement");

  const double residual_norm_before =
      measurement_before.measurement.residual.norm();

  require(
      residual_norm_before > 0.0,
      "pre-update innovation is unexpectedly zero");

"""

text = replace_once(
    text,
    before_anchor,
    """  std::vector<std::shared_ptr<ov_core::Feature>>
      features{feature};

""" + before_addition + """  const Eigen::VectorXd current_before =
""",
    "pre-update innovation measurement",
)

after_anchor = """  require(
      (current_after - current_before).norm() > 0.0,
      "current clone estimate did not change");

  require(
      fixture.state->_clones_IMU.at(10.2)
"""

after_addition = """  PoseOnlyFeatureBridgeResult measurement_after;
  require(
      PoseOnlyFeatureBridge::build(
          fixture.state,
          feature,
          builderOptions(),
          measurement_after),
      "failed to build post-update PO measurement");

  const double residual_norm_after =
      measurement_after.measurement.residual.norm();

  require(
      residual_norm_after < residual_norm_before,
      "accepted EKF update increased the PO innovation");

  std::cout
      << "PO innovation norm: "
      << residual_norm_before
      << " -> "
      << residual_norm_after
      << "\\n";

"""

text = replace_once(
    text,
    after_anchor,
    """  require(
      (current_after - current_before).norm() > 0.0,
      "current clone estimate did not change");

""" + after_addition + """  require(
      fixture.state->_clones_IMU.at(10.2)
""",
    "post-update innovation reduction assertion",
)

write(path, text)

print("\nPO EKF sign fix applied.")
print("Run the updater unit test before rebuilding the full repository.")
