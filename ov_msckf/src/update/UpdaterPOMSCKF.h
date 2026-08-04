/*
 * Pose-only MSCKF updater.
 *
 * This class consumes the validated PoseOnlyFeatureBridge output and
 * performs chi-square gating, global system assembly, measurement
 * compression, and the standard OpenVINS EKF update.
 *
 * It does not triangulate landmarks and does not perform null-space
 * projection.
 */

#pragma once

#include "PoseOnlyFeatureBuilder.h"
#include "UpdaterOptions.h"

#include <cstddef>
#include <map>
#include <memory>
#include <vector>

namespace ov_core {
class Feature;
}

namespace ov_msckf {

class State;

struct UpdaterPOMSCKFStats {
  std::size_t features_input = 0;
  std::size_t features_after_cleaning = 0;
  std::size_t features_too_short = 0;
  std::size_t features_build_rejected = 0;
  std::size_t features_numerical_rejected = 0;
  std::size_t numerical_base_depth_rejected = 0;
  std::size_t numerical_target_projection_rejected = 0;
  std::size_t numerical_residual_rejected = 0;
  std::size_t numerical_jacobian_rejected = 0;
  std::size_t features_chi2_rejected = 0;
  std::size_t features_accepted = 0;

  std::size_t raw_residual_rows = 0;
  std::size_t compressed_residual_rows = 0;
  std::size_t active_state_columns = 0;

  bool ekf_update_applied = false;
};

class UpdaterPOMSCKF {
public:
  UpdaterPOMSCKF(
      const UpdaterOptions &options,
      const PoseOnlyFeatureBuilderOptions &builder_options =
          PoseOnlyFeatureBuilderOptions{});

  /**
   * Apply one pose-only MSCKF update.
   *
   * The input feature lifecycle matches the conventional updater:
   * invalid/rejected features are erased and marked for deletion;
   * accepted features are marked for deletion after their information
   * is consumed.
   *
   * @return true only when StateHelper::EKFUpdate is called.
   */
  bool update(
      const std::shared_ptr<State> &state,
      std::vector<std::shared_ptr<ov_core::Feature>> &feature_vec);

  const UpdaterPOMSCKFStats &lastStats() const {
    return _last_stats;
  }

  const PoseOnlyFeatureBuilderOptions &builderOptions() const {
    return _builder_options;
  }

private:
  double chiSquaredThreshold(int degrees_of_freedom) const;

  UpdaterOptions _options;
  PoseOnlyFeatureBuilderOptions _builder_options;
  std::map<int, double> _chi_squared_table;
  UpdaterPOMSCKFStats _last_stats;
  std::size_t _diagnostic_update_counter = 0;
};

} // namespace ov_msckf
