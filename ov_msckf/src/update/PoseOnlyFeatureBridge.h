/*
 * OpenVINS pose-only bridge from real Feature/State objects to the
 * validated PoseOnlyFeatureBuilder input/output representation.
 *
 * This milestone performs no gating, compression, EKF update, feature
 * deletion, or state modification.
 */

#pragma once

#include "PoseOnlyFeatureBuilder.h"

#include <memory>
#include <string>
#include <vector>

namespace ov_core {
class Feature;
}

namespace ov_type {
class Type;
}

namespace ov_msckf {

class State;

struct PoseOnlyFeatureBridgeResult {
  PoseOnlyFeatureMeasurement measurement;
  std::vector<std::shared_ptr<ov_type::Type>> x_order;
  std::string reason;
};

class PoseOnlyFeatureBridge {
public:
  /**
   * Convert one real OpenVINS feature track and filter state into a
   * pose-only measurement and the matching state-variable order.
   *
   * Current clone estimates are used by the nonlinear residual.
   * Clone FEJ estimates are used by Jacobians when StateOptions::do_fej
   * is true. Camera extrinsics use their current estimate, matching the
   * existing UpdaterHelper policy.
   *
   * This initial bridge intentionally rejects online camera-extrinsic
   * or camera-intrinsic calibration because the current pose-only
   * measurement does not yet append calibration Jacobian columns.
   */
  static bool build(
      const std::shared_ptr<State> &state,
      const std::shared_ptr<ov_core::Feature> &feature,
      const PoseOnlyFeatureBuilderOptions &builder_options,
      PoseOnlyFeatureBridgeResult &output);
};

} // namespace ov_msckf
