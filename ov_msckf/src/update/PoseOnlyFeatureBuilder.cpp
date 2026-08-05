#include "PoseOnlyFeatureBuilder.h"

#include "PoseOnlyPixelModel.h"
#include "cam/CamBase.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>

namespace ov_msckf {
namespace {

bool finiteObservation(const POFeatureObservation &observation) {
  return std::isfinite(observation.timestamp) &&
         observation.measured_pixel.allFinite() &&
         observation.bearing.allFinite() &&
         observation.imu_current.R_GtoI.allFinite() &&
         observation.imu_current.p_IinG.allFinite() &&
         observation.imu_linearization.R_GtoI.allFinite() &&
         observation.imu_linearization.p_IinG.allFinite() &&
         observation.extrinsics_current.R_ItoC.allFinite() &&
         observation.extrinsics_current.p_IinC.allFinite() &&
         static_cast<bool>(observation.camera);
}

bool validOverride(
    const std::pair<int, int> &pair,
    std::size_t observation_count) {

  if (pair.first < 0 && pair.second < 0) {
    return true;
  }

  if (pair.first < 0 || pair.second < 0 ||
      pair.first == pair.second) {
    return false;
  }

  return static_cast<std::size_t>(pair.first) < observation_count &&
         static_cast<std::size_t>(pair.second) < observation_count;
}

} // namespace

bool PoseOnlyFeatureBuilder::build(
    const std::vector<POFeatureObservation> &input_observations,
    const PoseOnlyFeatureBuilderOptions &options,
    PoseOnlyFeatureMeasurement &output) {

  output = PoseOnlyFeatureMeasurement{};

  const auto numericalReject =
      [&](PONumericalSafetyReason reason,
          double observed,
          double limit,
          const std::string &message) {
        output.numerical_safety_reason = reason;
        output.numerical_safety_observed = observed;
        output.numerical_safety_limit = limit;
        output.reason = message;
        return false;
      };

  // Two observations are consumed by the base pair, so a track with fewer
  // than three contributes no target residual regardless of the setting.
  const int min_observations = std::max(3, options.min_observations);

  if ((int)input_observations.size() < min_observations) {
    output.reason = "fewer observations than the configured minimum";
    return false;
  }

  if (!(options.min_parallax >= 0.0) ||
      !(options.min_baseline >= 0.0) ||
      !(options.min_target_z >= 0.0) ||
      !std::isfinite(options.min_parallax) ||
      !std::isfinite(options.min_baseline) ||
      !std::isfinite(options.min_target_z) ||
      !PoseOnlyNumericalSafety::validLimits(
          options.numerical_safety)) {
    output.reason = "invalid builder thresholds or safety limits";
    return false;
  }

  if (!validOverride(
          options.base_pair_override,
          input_observations.size())) {
    output.reason = "invalid base-pair override";
    return false;
  }

  output.observations = input_observations;

  // Deterministic order. A stereo pair at one timestamp remains two records.
  std::stable_sort(
      output.observations.begin(),
      output.observations.end(),
      [](const POFeatureObservation &left,
         const POFeatureObservation &right) {
        if (left.timestamp != right.timestamp) {
          return left.timestamp < right.timestamp;
        }
        return left.camera_id < right.camera_id;
      });

  std::set<std::pair<double, std::size_t>> identities;
  for (const auto &observation : output.observations) {
    if (!finiteObservation(observation)) {
      output.reason = "non-finite or incomplete observation";
      return false;
    }

    if (!(std::abs(observation.bearing.z()) > 0.0)) {
      output.reason = "invalid homogeneous bearing";
      return false;
    }

    const auto identity =
        std::make_pair(observation.timestamp, observation.camera_id);

    if (!identities.insert(identity).second) {
      output.reason = "duplicate (timestamp, camera_id) observation";
      return false;
    }
  }

  const std::size_t observation_count = output.observations.size();

  std::vector<Eigen::Vector3d> bearings;
  std::vector<POCameraPose> camera_poses_current;
  std::vector<POCameraPose> camera_poses_linearization;

  bearings.reserve(observation_count);
  camera_poses_current.reserve(observation_count);
  camera_poses_linearization.reserve(observation_count);

  for (const auto &observation : output.observations) {
    bearings.push_back(observation.bearing);
    camera_poses_current.push_back(
        PoseOnlyGeometry::cameraPoseFromImu(
            observation.imu_current,
            observation.extrinsics_current));
    camera_poses_linearization.push_back(
        PoseOnlyGeometry::cameraPoseFromImu(
            observation.imu_linearization,
            observation.extrinsics_current));
  }

  if (options.base_pair_override.first >= 0) {
    output.base_pair = options.base_pair_override;
  } else {
    output.base_pair =
        PoseOnlyGeometry::selectMaxParallaxPair(
            bearings,
            camera_poses_current,
            options.min_parallax,
            options.min_baseline);
  }

  if (output.base_pair.first < 0 ||
      output.base_pair.second < 0) {
    output.reason = "no valid base pair";
    return false;
  }

  const int base_i = output.base_pair.first;
  const int base_j = output.base_pair.second;

  output.depth_current =
      PoseOnlyGeometry::depthFromBasePair(
          bearings.at(base_i),
          bearings.at(base_j),
          camera_poses_current.at(base_i),
          camera_poses_current.at(base_j),
          options.min_parallax,
          options.min_baseline);

  if (!output.depth_current.valid) {
    output.reason =
        "current base depth failed: " +
        output.depth_current.reason;
    return false;
  }

  const PONumericalSafetyResult current_depth_safety =
      PoseOnlyNumericalSafety::checkBaseDepth(
          output.depth_current.depth,
          options.numerical_safety);

  if (!current_depth_safety.valid) {
    return numericalReject(
        current_depth_safety.reason,
        current_depth_safety.observed,
        current_depth_safety.limit,
        "current base depth exceeds numerical safety limit");
  }

  // One six-column block per unique IMU-clone timestamp.
  std::map<double, std::size_t> timestamp_to_column;
  for (const auto &observation : output.observations) {
    if (timestamp_to_column.find(observation.timestamp) ==
        timestamp_to_column.end()) {
      const std::size_t column =
          6 * timestamp_to_column.size();
      timestamp_to_column.emplace(
          observation.timestamp, column);
      output.clone_timestamps.push_back(
          observation.timestamp);
    }
  }

  const std::size_t target_count = observation_count - 2;
  output.residual =
      Eigen::VectorXd::Zero(2 * target_count);
  output.H_clones =
      Eigen::MatrixXd::Zero(
          2 * target_count,
          6 * output.clone_timestamps.size());

  std::size_t target_row = 0;

  for (std::size_t target = 0;
       target < observation_count;
       ++target) {

    if (static_cast<int>(target) == base_i ||
        static_cast<int>(target) == base_j) {
      continue;
    }

    Eigen::Vector2d predicted_normalized_current =
        Eigen::Vector2d::Constant(
            std::numeric_limits<double>::quiet_NaN());
    Eigen::Vector3d target_point_current =
        Eigen::Vector3d::Constant(
            std::numeric_limits<double>::quiet_NaN());

    if (!PoseOnlyGeometry::predictNormalized(
            bearings.at(base_i),
            output.depth_current.depth,
            camera_poses_current.at(base_i),
            camera_poses_current.at(target),
            predicted_normalized_current,
            &target_point_current,
            options.min_target_z)) {
      const PONumericalSafetyResult prediction_safety =
          PoseOnlyNumericalSafety::checkTargetPrediction(
              target_point_current,
              predicted_normalized_current,
              options.min_target_z,
              options.numerical_safety);

      return numericalReject(
          prediction_safety.reason,
          prediction_safety.observed,
          prediction_safety.limit,
          "current target prediction failed numerical safety");
    }

    const PONumericalSafetyResult current_prediction_safety =
        PoseOnlyNumericalSafety::checkTargetPrediction(
            target_point_current,
            predicted_normalized_current,
            options.min_target_z,
            options.numerical_safety);

    if (!current_prediction_safety.valid) {
      return numericalReject(
          current_prediction_safety.reason,
          current_prediction_safety.observed,
          current_prediction_safety.limit,
          "current target prediction exceeds numerical safety limit");
    }

    const PODepthResult depth_linearization_preview =
        PoseOnlyGeometry::depthFromBasePair(
            bearings.at(base_i),
            bearings.at(base_j),
            camera_poses_linearization.at(base_i),
            camera_poses_linearization.at(base_j),
            options.min_parallax,
            options.min_baseline);

    if (!depth_linearization_preview.valid) {
      output.reason =
          "linearization base depth failed: " +
          depth_linearization_preview.reason;
      return false;
    }

    const PONumericalSafetyResult linearization_depth_safety =
        PoseOnlyNumericalSafety::checkBaseDepth(
            depth_linearization_preview.depth,
            options.numerical_safety);

    if (!linearization_depth_safety.valid) {
      return numericalReject(
          linearization_depth_safety.reason,
          linearization_depth_safety.observed,
          linearization_depth_safety.limit,
          "linearization base depth exceeds numerical safety limit");
    }

    Eigen::Vector2d predicted_normalized_linearization =
        Eigen::Vector2d::Constant(
            std::numeric_limits<double>::quiet_NaN());
    Eigen::Vector3d target_point_linearization =
        Eigen::Vector3d::Constant(
            std::numeric_limits<double>::quiet_NaN());

    if (!PoseOnlyGeometry::predictNormalized(
            bearings.at(base_i),
            depth_linearization_preview.depth,
            camera_poses_linearization.at(base_i),
            camera_poses_linearization.at(target),
            predicted_normalized_linearization,
            &target_point_linearization,
            options.min_target_z)) {
      const PONumericalSafetyResult prediction_safety =
          PoseOnlyNumericalSafety::checkTargetPrediction(
              target_point_linearization,
              predicted_normalized_linearization,
              options.min_target_z,
              options.numerical_safety);

      return numericalReject(
          prediction_safety.reason,
          prediction_safety.observed,
          prediction_safety.limit,
          "linearization target prediction failed numerical safety");
    }

    const PONumericalSafetyResult linearization_prediction_safety =
        PoseOnlyNumericalSafety::checkTargetPrediction(
            target_point_linearization,
            predicted_normalized_linearization,
            options.min_target_z,
            options.numerical_safety);

    if (!linearization_prediction_safety.valid) {
      return numericalReject(
          linearization_prediction_safety.reason,
          linearization_prediction_safety.observed,
          linearization_prediction_safety.limit,
          "linearization target prediction exceeds numerical safety limit");
    }

    Eigen::Matrix<double, 2, 6> H_camera_i;
    Eigen::Matrix<double, 2, 6> H_camera_j;
    Eigen::Matrix<double, 2, 6> H_camera_target;
    PODepthResult depth_linearization;

    if (!PoseOnlyGeometry::allPoseJacobians(
            bearings.at(base_i),
            bearings.at(base_j),
            bearings.at(target),
            camera_poses_linearization.at(base_i),
            camera_poses_linearization.at(base_j),
            camera_poses_linearization.at(target),
            H_camera_i,
            H_camera_j,
            H_camera_target,
            &depth_linearization,
            options.min_parallax,
            options.min_baseline,
            options.min_target_z)) {
      return numericalReject(
          PONumericalSafetyReason::JacobianNonfinite,
          std::numeric_limits<double>::quiet_NaN(),
          options.numerical_safety.maximum_abs_jacobian,
          "linearization Jacobian failed");
    }

    Eigen::Matrix<double, 2, 18> H_camera_normalized;
    H_camera_normalized <<
        H_camera_i,
        H_camera_j,
        H_camera_target;

    const PONumericalSafetyResult normalized_jacobian_safety =
        PoseOnlyNumericalSafety::checkJacobian(
            H_camera_normalized,
            options.numerical_safety);

    if (!normalized_jacobian_safety.valid) {
      return numericalReject(
          normalized_jacobian_safety.reason,
          normalized_jacobian_safety.observed,
          normalized_jacobian_safety.limit,
          "normalized Jacobian exceeds numerical safety limit");
    }

    Eigen::Vector2d residual_pixel =
        Eigen::Vector2d::Constant(
            std::numeric_limits<double>::quiet_NaN());
    Eigen::MatrixXd H_camera_pixel_dynamic;

    if (!PoseOnlyPixelModel::evaluate(
            output.observations.at(target).camera,
            output.observations.at(target).measured_pixel,
            predicted_normalized_current,
            H_camera_normalized,
            residual_pixel,
            H_camera_pixel_dynamic)) {
      const PONumericalSafetyResult residual_safety =
          PoseOnlyNumericalSafety::checkResidual(
              residual_pixel,
              options.numerical_safety);

      const PONumericalSafetyResult jacobian_safety =
          PoseOnlyNumericalSafety::checkJacobian(
              H_camera_pixel_dynamic,
              options.numerical_safety);

      if (!residual_safety.valid) {
        return numericalReject(
            residual_safety.reason,
            residual_safety.observed,
            residual_safety.limit,
            "pixel residual failed numerical safety");
      }

      return numericalReject(
          jacobian_safety.reason,
          jacobian_safety.observed,
          jacobian_safety.limit,
          "pixel Jacobian failed numerical safety");
    }

    const PONumericalSafetyResult residual_safety =
        PoseOnlyNumericalSafety::checkResidual(
            residual_pixel,
            options.numerical_safety);

    if (!residual_safety.valid) {
      return numericalReject(
          residual_safety.reason,
          residual_safety.observed,
          residual_safety.limit,
          "pixel residual exceeds numerical safety limit");
    }

    const PONumericalSafetyResult pixel_jacobian_safety =
        PoseOnlyNumericalSafety::checkJacobian(
            H_camera_pixel_dynamic,
            options.numerical_safety);

    if (!pixel_jacobian_safety.valid) {
      return numericalReject(
          pixel_jacobian_safety.reason,
          pixel_jacobian_safety.observed,
          pixel_jacobian_safety.limit,
          "pixel Jacobian exceeds numerical safety limit");
    }

    if (H_camera_pixel_dynamic.rows() != 2 ||
        H_camera_pixel_dynamic.cols() != 18) {
      output.reason =
          "pixel Jacobian has wrong dimensions";
      return false;
    }

    const Eigen::Matrix<double, 2, 18> H_camera_pixel =
        H_camera_pixel_dynamic;

    Eigen::Matrix<double, 2, 6> H_clone_i;
    Eigen::Matrix<double, 2, 6> H_clone_j;
    Eigen::Matrix<double, 2, 6> H_clone_target;

    if (!PoseOnlyGeometry::mapCameraJacobianToClone(
            H_camera_pixel.block<2, 6>(0, 0),
            output.observations.at(base_i).imu_linearization,
            output.observations.at(base_i).extrinsics_current,
            H_clone_i) ||
        !PoseOnlyGeometry::mapCameraJacobianToClone(
            H_camera_pixel.block<2, 6>(0, 6),
            output.observations.at(base_j).imu_linearization,
            output.observations.at(base_j).extrinsics_current,
            H_clone_j) ||
        !PoseOnlyGeometry::mapCameraJacobianToClone(
            H_camera_pixel.block<2, 6>(0, 12),
            output.observations.at(target).imu_linearization,
            output.observations.at(target).extrinsics_current,
            H_clone_target)) {
      return numericalReject(
          PONumericalSafetyReason::JacobianNonfinite,
          std::numeric_limits<double>::quiet_NaN(),
          options.numerical_safety.maximum_abs_jacobian,
          "camera-to-clone Jacobian mapping failed");
    }

    Eigen::Matrix<double, 2, 18> H_clone_combined;
    H_clone_combined <<
        H_clone_i,
        H_clone_j,
        H_clone_target;

    const PONumericalSafetyResult clone_jacobian_safety =
        PoseOnlyNumericalSafety::checkJacobian(
            H_clone_combined,
            options.numerical_safety);

    if (!clone_jacobian_safety.valid) {
      return numericalReject(
          clone_jacobian_safety.reason,
          clone_jacobian_safety.observed,
          clone_jacobian_safety.limit,
          "clone Jacobian exceeds numerical safety limit");
    }

    const Eigen::Index row =
        static_cast<Eigen::Index>(2 * target_row);

    output.residual.segment<2>(row) =
        residual_pixel;

    // += is required. Stereo observations at the same timestamp, or a target
    // sharing a clone with one base camera, must accumulate in one block.
    output.H_clones.block<2, 6>(
        row,
        static_cast<Eigen::Index>(
            timestamp_to_column.at(
                output.observations.at(base_i).timestamp))) +=
        H_clone_i;

    output.H_clones.block<2, 6>(
        row,
        static_cast<Eigen::Index>(
            timestamp_to_column.at(
                output.observations.at(base_j).timestamp))) +=
        H_clone_j;

    output.H_clones.block<2, 6>(
        row,
        static_cast<Eigen::Index>(
            timestamp_to_column.at(
                output.observations.at(target).timestamp))) +=
        H_clone_target;

    output.target_observation_indices.push_back(target);
    ++target_row;
  }

  const PONumericalSafetyResult final_residual_safety =
      PoseOnlyNumericalSafety::checkResidual(
          output.residual,
          options.numerical_safety);

  if (!final_residual_safety.valid) {
    return numericalReject(
        final_residual_safety.reason,
        final_residual_safety.observed,
        final_residual_safety.limit,
        "final residual exceeds numerical safety limit");
  }

  const PONumericalSafetyResult final_jacobian_safety =
      PoseOnlyNumericalSafety::checkJacobian(
          output.H_clones,
          options.numerical_safety);

  if (!final_jacobian_safety.valid) {
    return numericalReject(
        final_jacobian_safety.reason,
        final_jacobian_safety.observed,
        final_jacobian_safety.limit,
        "final Jacobian exceeds numerical safety limit");
  }

  if (target_row != target_count ||
      output.residual.rows() !=
          static_cast<Eigen::Index>(2 * target_count) ||
      output.H_clones.rows() != output.residual.rows() ||
      output.H_clones.cols() !=
          static_cast<Eigen::Index>(
              6 * output.clone_timestamps.size()) ||
      !output.residual.allFinite() ||
      !output.H_clones.allFinite()) {
    output.reason =
        "final measurement sanity check failed";
    return false;
  }

  return true;
}

} // namespace ov_msckf
