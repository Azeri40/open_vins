#include "PoseOnlyFeatureBridge.h"

#include "feat/Feature.h"
#include "state/State.h"
#include "types/PoseJPL.h"
#include "types/Type.h"

#include <cmath>
#include <set>
#include <sstream>

namespace ov_msckf {
namespace {

bool exactCameraKeySetsMatch(const ov_core::Feature &feature) {
  std::set<std::size_t> uv_keys;
  std::set<std::size_t> uv_norm_keys;
  std::set<std::size_t> timestamp_keys;

  for (const auto &entry : feature.uvs) {
    uv_keys.insert(entry.first);
  }
  for (const auto &entry : feature.uvs_norm) {
    uv_norm_keys.insert(entry.first);
  }
  for (const auto &entry : feature.timestamps) {
    timestamp_keys.insert(entry.first);
  }

  return uv_keys == uv_norm_keys &&
         uv_keys == timestamp_keys;
}

POImuPose currentImuPose(
    const std::shared_ptr<ov_type::PoseJPL> &clone) {

  POImuPose pose;
  pose.R_GtoI = clone->Rot();
  pose.p_IinG = clone->pos();
  return pose;
}

POImuPose linearizationImuPose(
    const std::shared_ptr<ov_type::PoseJPL> &clone,
    bool use_fej) {

  if (!use_fej) {
    return currentImuPose(clone);
  }

  POImuPose pose;
  pose.R_GtoI = clone->Rot_fej();
  pose.p_IinG = clone->pos_fej();
  return pose;
}

POCameraExtrinsics currentExtrinsics(
    const std::shared_ptr<ov_type::PoseJPL> &calibration) {

  POCameraExtrinsics extrinsics;
  extrinsics.R_ItoC = calibration->Rot();
  extrinsics.p_IinC = calibration->pos();
  return extrinsics;
}

} // namespace

bool PoseOnlyFeatureBridge::build(
    const std::shared_ptr<State> &state,
    const std::shared_ptr<ov_core::Feature> &feature,
    const PoseOnlyFeatureBuilderOptions &builder_options,
    PoseOnlyFeatureBridgeResult &output) {

  output = PoseOnlyFeatureBridgeResult{};

  if (!state) {
    output.reason = "null state";
    return false;
  }

  if (!feature) {
    output.reason = "null feature";
    return false;
  }

  if (state->_options.do_calib_camera_pose) {
    output.reason =
        "online camera-extrinsic calibration is not yet supported";
    return false;
  }

  if (state->_options.do_calib_camera_intrinsics) {
    output.reason =
        "online camera-intrinsic calibration is not yet supported";
    return false;
  }

  if (!exactCameraKeySetsMatch(*feature)) {
    output.reason =
        "feature camera-key sets do not match";
    return false;
  }

  std::set<std::size_t> camera_ids;
  for (const auto &entry : feature->timestamps) {
    camera_ids.insert(entry.first);
  }

  std::vector<POFeatureObservation> observations;

  for (const std::size_t camera_id : camera_ids) {
    const auto timestamp_it =
        feature->timestamps.find(camera_id);
    const auto uv_it =
        feature->uvs.find(camera_id);
    const auto uv_norm_it =
        feature->uvs_norm.find(camera_id);

    if (timestamp_it == feature->timestamps.end() ||
        uv_it == feature->uvs.end() ||
        uv_norm_it == feature->uvs_norm.end()) {
      output.reason =
          "feature observation map lookup failed";
      return false;
    }

    const auto &timestamps = timestamp_it->second;
    const auto &uvs = uv_it->second;
    const auto &uvs_norm = uv_norm_it->second;

    if (timestamps.size() != uvs.size() ||
        timestamps.size() != uvs_norm.size()) {
      output.reason =
          "feature observation array lengths do not match";
      return false;
    }

    const auto calibration_it =
        state->_calib_IMUtoCAM.find(camera_id);
    const auto camera_it =
        state->_cam_intrinsics_cameras.find(camera_id);

    if (calibration_it ==
            state->_calib_IMUtoCAM.end() ||
        !calibration_it->second) {
      output.reason =
          "camera extrinsic is missing";
      return false;
    }

    if (camera_it ==
            state->_cam_intrinsics_cameras.end() ||
        !camera_it->second) {
      output.reason =
          "camera model is missing";
      return false;
    }

    const POCameraExtrinsics extrinsics =
        currentExtrinsics(calibration_it->second);

    for (std::size_t measurement_index = 0;
         measurement_index < timestamps.size();
         ++measurement_index) {

      const double timestamp =
          timestamps.at(measurement_index);

      if (!std::isfinite(timestamp)) {
        output.reason =
            "feature timestamp is non-finite";
        return false;
      }

      const auto clone_it =
          state->_clones_IMU.find(timestamp);

      if (clone_it == state->_clones_IMU.end() ||
          !clone_it->second) {
        std::ostringstream stream;
        stream
            << "missing IMU clone at timestamp "
            << timestamp;
        output.reason = stream.str();
        return false;
      }

      const Eigen::VectorXf &uv =
          uvs.at(measurement_index);
      const Eigen::VectorXf &uv_normalized =
          uvs_norm.at(measurement_index);

      if (uv.rows() != 2 ||
          uv_normalized.rows() != 2 ||
          !uv.allFinite() ||
          !uv_normalized.allFinite()) {
        output.reason =
            "feature pixel or normalized measurement is invalid";
        return false;
      }

      POFeatureObservation observation;
      observation.camera_id = camera_id;
      observation.timestamp = timestamp;
      observation.measured_pixel =
          uv.cast<double>();
      observation.bearing <<
          static_cast<double>(uv_normalized(0)),
          static_cast<double>(uv_normalized(1)),
          1.0;
      observation.imu_current =
          currentImuPose(clone_it->second);
      observation.imu_linearization =
          linearizationImuPose(
              clone_it->second,
              state->_options.do_fej);
      observation.extrinsics_current =
          extrinsics;
      observation.camera =
          camera_it->second;

      observations.push_back(observation);
    }
  }

  if (!PoseOnlyFeatureBuilder::build(
          observations,
          builder_options,
          output.measurement)) {
    output.reason =
        "feature builder failed: " +
        output.measurement.reason;
    return false;
  }

  output.x_order.reserve(
      output.measurement.clone_timestamps.size());

  std::set<double> ordered_timestamps;

  for (const double timestamp :
       output.measurement.clone_timestamps) {

    if (!ordered_timestamps.insert(timestamp).second) {
      output.reason =
          "builder returned duplicate clone timestamp";
      return false;
    }

    const auto clone_it =
        state->_clones_IMU.find(timestamp);

    if (clone_it == state->_clones_IMU.end() ||
        !clone_it->second) {
      output.reason =
          "builder clone timestamp is absent from state";
      return false;
    }

    if (clone_it->second->size() != 6) {
      output.reason =
          "unexpected clone error-state size";
      return false;
    }

    output.x_order.push_back(clone_it->second);
  }

  Eigen::Index expected_columns = 0;
  for (const auto &variable : output.x_order) {
    if (!variable) {
      output.reason =
          "null state variable in x_order";
      return false;
    }
    expected_columns += variable->size();
  }

  if (output.measurement.H_clones.cols() !=
          expected_columns ||
      output.measurement.H_clones.rows() !=
          output.measurement.residual.rows() ||
      !output.measurement.H_clones.allFinite() ||
      !output.measurement.residual.allFinite()) {
    output.reason =
        "bridge output dimensions or values are invalid";
    return false;
  }

  return true;
}

} // namespace ov_msckf
