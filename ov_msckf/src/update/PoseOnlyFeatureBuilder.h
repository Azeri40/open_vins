/*
 * OpenVINS pose-only multi-observation feature builder.
 *
 * This milestone is deliberately independent of State, EKF updates,
 * chi-square gating, feature deletion, and measurement compression.
 */

#pragma once

#include "PoseOnlyGeometry.h"
#include "PoseOnlyNumericalSafety.h"

#include <Eigen/Dense>

#include <cstddef>
#include <memory>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace ov_core {
class CamBase;
}

namespace ov_msckf {

struct POFeatureObservation {
  std::size_t camera_id = 0;
  double timestamp = 0.0;

  Eigen::Vector2d measured_pixel = Eigen::Vector2d::Zero();
  Eigen::Vector3d bearing = Eigen::Vector3d(0.0, 0.0, 1.0);

  // Current estimates are used for the nonlinear residual.
  POImuPose imu_current;
  POCameraExtrinsics extrinsics_current;

  // Linearization estimates are used for Jacobians.
  // For FEJ this should contain Rot_fej()/pos_fej(); otherwise current.
  POImuPose imu_linearization;

  std::shared_ptr<ov_core::CamBase> camera;
};

struct PoseOnlyFeatureBuilderOptions {
  // Minimum number of observations a track must have before it can be used
  // in a pose-only update. Two are consumed by the base pair, so anything
  // below three contributes no target residual. Exposed for the parameter
  // study; the default reproduces the original hard-coded gate.
  int min_observations = 3;

  double min_parallax = 1e-12;
  double min_baseline = 1e-12;
  double min_target_z = 1e-12;

  // Conservative numerical backstops. These do not alter measurement
  // covariance and are not statistical gating parameters.
  PONumericalSafetyLimits numerical_safety;

  // Optional deterministic override for tests and ablations.
  // {-1,-1} means select the maximum-parallax pair.
  std::pair<int, int> base_pair_override{-1, -1};
};

struct PoseOnlyFeatureMeasurement {
  Eigen::VectorXd residual;
  Eigen::MatrixXd H_clones;

  // Each six-column block in H_clones corresponds to one entry here.
  std::vector<double> clone_timestamps;

  // Metadata used by tests, logging, and later updater integration.
  std::vector<POFeatureObservation> observations;
  std::vector<std::size_t> target_observation_indices;
  std::pair<int, int> base_pair{-1, -1};
  PODepthResult depth_current;

  // Populated only when construction stops at a numerical-safety guard.
  PONumericalSafetyReason numerical_safety_reason =
      PONumericalSafetyReason::None;
  double numerical_safety_observed =
      std::numeric_limits<double>::quiet_NaN();
  double numerical_safety_limit =
      std::numeric_limits<double>::quiet_NaN();

  std::string reason;
};

class PoseOnlyFeatureBuilder {
public:
  /**
   * Build one pose-only feature measurement from already-collected
   * camera observations.
   *
   * Observation identity is (camera_id, timestamp). Multiple cameras may
   * share one timestamp; their contributions are accumulated into the same
   * six-column IMU-clone block.
   *
   * For n observations, exactly 2(n-2) rows are generated.
   */
  static bool build(
      const std::vector<POFeatureObservation> &observations,
      const PoseOnlyFeatureBuilderOptions &options,
      PoseOnlyFeatureMeasurement &output);
};

} // namespace ov_msckf
