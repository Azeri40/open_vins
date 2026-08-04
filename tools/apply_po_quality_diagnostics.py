#!/usr/bin/env python3
"""Instrument UpdaterPOMSCKF with per-feature geometry/gating diagnostics.

The patch is deliberately limited to diagnostic PRINT_ALL statements. It does
not change residuals, Jacobians, noise, gating thresholds, feature lifecycle,
measurement compression, or the EKF update.
"""
from __future__ import annotations

import argparse
from pathlib import Path

MARKER = "PO_QUALITY_DIAGNOSTICS_V1"


def replace_once(text: str, old: str, new: str, label: str) -> str:
    count = text.count(old)
    if count != 1:
        raise RuntimeError(f"{label}: expected exactly one anchor, found {count}")
    return text.replace(old, new, 1)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--openvins",
        type=Path,
        required=True,
        help="Path to the open_vins repository root",
    )
    args = parser.parse_args()

    path = args.openvins / "ov_msckf/src/update/UpdaterPOMSCKF.cpp"
    if not path.is_file():
        raise SystemExit(f"Missing source file: {path}")

    text = path.read_text(encoding="utf-8")
    if MARKER in text:
        print(f"Already instrumented: {path}")
        return 0

    text = replace_once(
        text,
        "#include <cassert>\n#include <cmath>\n#include <limits>\n",
        "#include <cassert>\n#include <cctype>\n#include <cmath>\n#include <limits>\n#include <string>\n",
        "include block",
    )

    text = replace_once(
        text,
        """bool finitePositive(double value) {
  return std::isfinite(value) && value > 0.0;
}

""",
        """bool finitePositive(double value) {
  return std::isfinite(value) && value > 0.0;
}

// PO_QUALITY_DIAGNOSTICS_V1
std::string qualityToken(std::string value) {
  for (char &character : value) {
    const unsigned char byte =
        static_cast<unsigned char>(character);
    if (std::isspace(byte) || character == '=') {
      character = '_';
    }
  }
  return value.empty() ? std::string("none") : value;
}

""",
        "diagnostic helper",
    )

    text = replace_once(
        text,
        """    if (!PoseOnlyFeatureBridge::build(
            state,
            feature,
            _builder_options,
            bridge_result)) {
      feature->to_delete = true;
      feature_it = feature_vec.erase(feature_it);
      ++_last_stats.features_build_rejected;
      continue;
    }
""",
        """    if (!PoseOnlyFeatureBridge::build(
            state,
            feature,
            _builder_options,
            bridge_result)) {
      const std::string reason =
          qualityToken(bridge_result.reason);
      PRINT_ALL(
          "[PO-QUALITY]: feature=%llu decision=build_reject "
          "observations=%d reason=%s\\n",
          static_cast<unsigned long long>(feature->featid),
          static_cast<int>(countMeasurements(*feature)),
          reason.c_str());
      feature->to_delete = true;
      feature_it = feature_vec.erase(feature_it);
      ++_last_stats.features_build_rejected;
      continue;
    }
""",
        "bridge rejection block",
    )

    text = replace_once(
        text,
        """    const auto &state_order =
        bridge_result.x_order;

""",
        """    const auto &state_order =
        bridge_result.x_order;

    const auto emit_feature_quality =
        [&](const char *decision,
            double chi2_value,
            double threshold_value,
            const char *reason_text) {

      const auto &measurement =
          bridge_result.measurement;
      const int base_i = measurement.base_pair.first;
      const int base_j = measurement.base_pair.second;

      if (base_i < 0 || base_j < 0 ||
          static_cast<std::size_t>(base_i) >=
              measurement.observations.size() ||
          static_cast<std::size_t>(base_j) >=
              measurement.observations.size()) {
        return;
      }

      const auto &observation_i =
          measurement.observations.at(
              static_cast<std::size_t>(base_i));
      const auto &observation_j =
          measurement.observations.at(
              static_cast<std::size_t>(base_j));

      double residual_rms =
          std::numeric_limits<double>::quiet_NaN();
      if (residual.rows() > 0 && residual.allFinite()) {
        residual_rms = std::sqrt(
            residual.squaredNorm() /
            static_cast<double>(residual.rows()));
      }

      const int dof =
          static_cast<int>(residual.rows());
      const double chi2_per_dof =
          (dof > 0 && std::isfinite(chi2_value))
              ? chi2_value / static_cast<double>(dof)
              : std::numeric_limits<double>::quiet_NaN();
      const double gate_limit =
          std::isfinite(threshold_value)
              ? _options.chi2_multipler * threshold_value
              : std::numeric_limits<double>::quiet_NaN();
      const std::string reason = qualityToken(
          reason_text == nullptr
              ? std::string("none")
              : std::string(reason_text));

      PRINT_ALL(
          "[PO-QUALITY]: feature=%llu decision=%s "
          "observations=%d targets=%d "
          "base_i=%d base_j=%d "
          "base_i_time=%.9f base_j_time=%.9f "
          "base_i_cam=%llu base_j_cam=%llu "
          "baseline=%.9e parallax=%.9e depth=%.9e "
          "residual_rms=%.9e chi2=%.9e dof=%d "
          "chi2_per_dof=%.9e threshold=%.9e "
          "gate_limit=%.9e reason=%s\\n",
          static_cast<unsigned long long>(feature->featid),
          decision,
          static_cast<int>(measurement.observations.size()),
          static_cast<int>(
              measurement.target_observation_indices.size()),
          base_i,
          base_j,
          observation_i.timestamp,
          observation_j.timestamp,
          static_cast<unsigned long long>(
              observation_i.camera_id),
          static_cast<unsigned long long>(
              observation_j.camera_id),
          measurement.depth_current.baseline,
          measurement.depth_current.parallax,
          measurement.depth_current.depth,
          residual_rms,
          chi2_value,
          dof,
          chi2_per_dof,
          threshold_value,
          gate_limit,
          reason.c_str());
    };

""",
        "quality emitter insertion",
    )

    replacements = [
        (
            """    if (H.rows() < 1 ||
        H.cols() < 1 ||
        H.rows() != residual.rows() ||
        !H.allFinite() ||
        !residual.allFinite()) {
      feature->to_delete = true;
""",
            """    if (H.rows() < 1 ||
        H.cols() < 1 ||
        H.rows() != residual.rows() ||
        !H.allFinite() ||
        !residual.allFinite()) {
      emit_feature_quality(
          "numerical_reject",
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          "invalid_measurement");
      feature->to_delete = true;
""",
            "invalid measurement rejection",
        ),
        (
            """    if (expected_columns < 1 ||
        H.cols() != expected_columns) {
      feature->to_delete = true;
""",
            """    if (expected_columns < 1 ||
        H.cols() != expected_columns) {
      emit_feature_quality(
          "numerical_reject",
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          "column_mismatch");
      feature->to_delete = true;
""",
            "column mismatch rejection",
        ),
        (
            """    if (llt.info() != Eigen::Success) {
      feature->to_delete = true;
""",
            """    if (llt.info() != Eigen::Success) {
      emit_feature_quality(
          "numerical_reject",
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          "innovation_llt_failed");
      feature->to_delete = true;
""",
            "LLT rejection",
        ),
        (
            """    if (!std::isfinite(chi2) ||
        !std::isfinite(threshold)) {
      feature->to_delete = true;
""",
            """    if (!std::isfinite(chi2) ||
        !std::isfinite(threshold)) {
      emit_feature_quality(
          "numerical_reject",
          chi2,
          threshold,
          "nonfinite_chi2_or_threshold");
      feature->to_delete = true;
""",
            "nonfinite chi-square rejection",
        ),
        (
            """    if (chi2 >
        _options.chi2_multipler * threshold) {
      feature->to_delete = true;
""",
            """    if (chi2 >
        _options.chi2_multipler * threshold) {
      emit_feature_quality(
          "chi2_reject",
          chi2,
          threshold,
          "chi2_gate");
      feature->to_delete = true;
""",
            "chi-square rejection",
        ),
        (
            """    std::size_t local_column = 0;
""",
            """    emit_feature_quality(
        "accepted",
        chi2,
        threshold,
        "accepted");

    std::size_t local_column = 0;
""",
            "accepted diagnostic",
        ),
    ]

    for old, new, label in replacements:
        text = replace_once(text, old, new, label)

    backup = path.with_suffix(path.suffix + ".pre_quality_diagnostics")
    if not backup.exists():
        backup.write_text(path.read_text(encoding="utf-8"), encoding="utf-8")

    path.write_text(text, encoding="utf-8")
    print(f"Instrumented: {path}")
    print(f"Backup:       {backup}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
