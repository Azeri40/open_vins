/*
 * Numerical-safety helpers for the pose-only measurement path.
 *
 * These limits are conservative backstops. They are not measurement
 * weighting, statistical gating, or accuracy-tuning parameters.
 */

#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace ov_msckf {

enum class PONumericalSafetyReason : std::uint8_t {
  None = 0,
  BaseDepthMagnitude,
  TargetPointNonfinite,
  TargetDepthBelowThreshold,
  NormalizedPredictionNonfinite,
  NormalizedPredictionMagnitude,
  ResidualNonfinite,
  ResidualMagnitude,
  JacobianNonfinite,
  JacobianMagnitude
};

inline const char *poNumericalSafetyReasonToken(
    PONumericalSafetyReason reason) {
  switch (reason) {
    case PONumericalSafetyReason::None:
      return "none";
    case PONumericalSafetyReason::BaseDepthMagnitude:
      return "base_depth_magnitude";
    case PONumericalSafetyReason::TargetPointNonfinite:
      return "target_point_nonfinite";
    case PONumericalSafetyReason::TargetDepthBelowThreshold:
      return "target_depth_below_threshold";
    case PONumericalSafetyReason::NormalizedPredictionNonfinite:
      return "normalized_prediction_nonfinite";
    case PONumericalSafetyReason::NormalizedPredictionMagnitude:
      return "normalized_prediction_magnitude";
    case PONumericalSafetyReason::ResidualNonfinite:
      return "residual_nonfinite";
    case PONumericalSafetyReason::ResidualMagnitude:
      return "residual_magnitude";
    case PONumericalSafetyReason::JacobianNonfinite:
      return "jacobian_nonfinite";
    case PONumericalSafetyReason::JacobianMagnitude:
      return "jacobian_magnitude";
  }
  return "unknown";
}

struct PONumericalSafetyLimits {
  // Deliberately far outside the validated EuRoC feature-depth range.
  double maximum_base_depth = 1e6;

  // Prevent near-projection-plane divisions from creating enormous but
  // finite normalized coordinates before distortion/projection.
  double maximum_abs_normalized_prediction = 1e4;

  // A safety backstop, not a robust-loss or chi-square replacement.
  double maximum_residual_rms = 1e4;

  // Prevent extreme finite Jacobians from entering HPH^T.
  double maximum_abs_jacobian = 1e12;
};

struct PONumericalSafetyResult {
  bool valid = false;
  PONumericalSafetyReason reason =
      PONumericalSafetyReason::None;
  double observed =
      std::numeric_limits<double>::quiet_NaN();
  double limit =
      std::numeric_limits<double>::quiet_NaN();
};

class PoseOnlyNumericalSafety {
public:
  static bool validLimits(
      const PONumericalSafetyLimits &limits) {
    return std::isfinite(limits.maximum_base_depth) &&
           limits.maximum_base_depth > 0.0 &&
           std::isfinite(
               limits.maximum_abs_normalized_prediction) &&
           limits.maximum_abs_normalized_prediction > 0.0 &&
           std::isfinite(limits.maximum_residual_rms) &&
           limits.maximum_residual_rms > 0.0 &&
           std::isfinite(limits.maximum_abs_jacobian) &&
           limits.maximum_abs_jacobian > 0.0;
  }

  static PONumericalSafetyResult checkBaseDepth(
      double depth,
      const PONumericalSafetyLimits &limits) {
    PONumericalSafetyResult result;
    result.observed = depth;
    result.limit = limits.maximum_base_depth;

    if (!std::isfinite(depth) || !(depth > 0.0)) {
      result.reason =
          PONumericalSafetyReason::BaseDepthMagnitude;
      return result;
    }

    if (depth > limits.maximum_base_depth) {
      result.reason =
          PONumericalSafetyReason::BaseDepthMagnitude;
      return result;
    }

    result.valid = true;
    return result;
  }

  static PONumericalSafetyResult checkTargetPrediction(
      const Eigen::Vector3d &point_in_target,
      const Eigen::Vector2d &normalized_prediction,
      double minimum_target_z,
      const PONumericalSafetyLimits &limits) {
    PONumericalSafetyResult result;

    if (!point_in_target.allFinite()) {
      result.reason =
          PONumericalSafetyReason::TargetPointNonfinite;
      return result;
    }

    result.observed = point_in_target.z();
    result.limit = minimum_target_z;

    if (!(point_in_target.z() > minimum_target_z)) {
      result.reason =
          PONumericalSafetyReason::TargetDepthBelowThreshold;
      return result;
    }

    if (!normalized_prediction.allFinite()) {
      result.reason =
          PONumericalSafetyReason::NormalizedPredictionNonfinite;
      return result;
    }

    const double maximum_abs =
        normalized_prediction.cwiseAbs().maxCoeff();

    result.observed = maximum_abs;
    result.limit =
        limits.maximum_abs_normalized_prediction;

    if (!std::isfinite(maximum_abs)) {
      result.reason =
          PONumericalSafetyReason::NormalizedPredictionNonfinite;
      return result;
    }

    if (maximum_abs >
        limits.maximum_abs_normalized_prediction) {
      result.reason =
          PONumericalSafetyReason::NormalizedPredictionMagnitude;
      return result;
    }

    result.valid = true;
    return result;
  }

  template <typename Derived>
  static PONumericalSafetyResult checkResidual(
      const Eigen::MatrixBase<Derived> &residual,
      const PONumericalSafetyLimits &limits) {
    PONumericalSafetyResult result;

    if (residual.size() < 1 || !residual.allFinite()) {
      result.reason =
          PONumericalSafetyReason::ResidualNonfinite;
      return result;
    }

    const double rms = std::sqrt(
        residual.squaredNorm() /
        static_cast<double>(residual.size()));

    result.observed = rms;
    result.limit = limits.maximum_residual_rms;

    if (!std::isfinite(rms)) {
      result.reason =
          PONumericalSafetyReason::ResidualNonfinite;
      return result;
    }

    if (rms > limits.maximum_residual_rms) {
      result.reason =
          PONumericalSafetyReason::ResidualMagnitude;
      return result;
    }

    result.valid = true;
    return result;
  }

  template <typename Derived>
  static PONumericalSafetyResult checkJacobian(
      const Eigen::MatrixBase<Derived> &jacobian,
      const PONumericalSafetyLimits &limits) {
    PONumericalSafetyResult result;

    if (jacobian.rows() < 1 ||
        jacobian.cols() < 1 ||
        !jacobian.allFinite()) {
      result.reason =
          PONumericalSafetyReason::JacobianNonfinite;
      return result;
    }

    const double maximum_abs =
        jacobian.cwiseAbs().maxCoeff();

    result.observed = maximum_abs;
    result.limit = limits.maximum_abs_jacobian;

    if (!std::isfinite(maximum_abs)) {
      result.reason =
          PONumericalSafetyReason::JacobianNonfinite;
      return result;
    }

    if (maximum_abs > limits.maximum_abs_jacobian) {
      result.reason =
          PONumericalSafetyReason::JacobianMagnitude;
      return result;
    }

    result.valid = true;
    return result;
  }
};

} // namespace ov_msckf
