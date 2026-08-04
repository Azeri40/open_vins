#include "cam/CamRadtan.h"
#include "feat/Feature.h"
#include "state/State.h"
#include "types/PoseJPL.h"
#include "update/PoseOnlyFeatureBridge.h"
#include "update/PoseOnlyGeometry.h"

#include <Eigen/Dense>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using ov_msckf::POCameraExtrinsics;
using ov_msckf::POCameraPose;
using ov_msckf::POImuPose;
using ov_msckf::PoseOnlyFeatureBridge;
using ov_msckf::PoseOnlyFeatureBridgeResult;
using ov_msckf::PoseOnlyFeatureBuilderOptions;
using ov_msckf::PoseOnlyGeometry;
using ov_msckf::State;
using ov_msckf::StateOptions;

namespace {

void require(
    bool condition,
    const std::string &message) {

  if (!condition) {
    throw std::runtime_error(message);
  }
}

Eigen::Matrix<double, 7, 1> poseValue(
    const Eigen::Vector3d &position) {

  Eigen::Matrix<double, 7, 1> value;
  value <<
      0.0, 0.0, 0.0, 1.0,
      position.x(),
      position.y(),
      position.z();
  return value;
}

std::shared_ptr<ov_type::PoseJPL> makeClone(
    const Eigen::Vector3d &current_position,
    const Eigen::Vector3d &fej_position) {

  auto clone =
      std::make_shared<ov_type::PoseJPL>();

  clone->set_value(
      poseValue(current_position));
  clone->set_fej(
      poseValue(fej_position));
  return clone;
}

std::shared_ptr<ov_core::CamBase> makeCamera() {
  auto camera =
      std::make_shared<ov_core::CamRadtan>(
          640, 480);

  Eigen::Matrix<double, 8, 1> calibration;
  calibration <<
      276.0, 275.5, 318.0, 240.0,
      -0.012, 0.004, 0.0004, -0.0003;

  camera->set_value(calibration);
  return camera;
}

void setExtrinsic(
    const std::shared_ptr<ov_type::PoseJPL> &pose,
    const Eigen::Vector3d &p_IinC) {

  pose->set_value(poseValue(p_IinC));
  pose->set_fej(poseValue(p_IinC));
}

POImuPose imuPoseFromClone(
    const std::shared_ptr<ov_type::PoseJPL> &clone) {

  POImuPose pose;
  pose.R_GtoI = clone->Rot();
  pose.p_IinG = clone->pos();
  return pose;
}

POCameraExtrinsics extrinsicsFromState(
    const std::shared_ptr<State> &state,
    std::size_t camera_id) {

  POCameraExtrinsics extrinsics;
  extrinsics.R_ItoC =
      state->_calib_IMUtoCAM.at(camera_id)->Rot();
  extrinsics.p_IinC =
      state->_calib_IMUtoCAM.at(camera_id)->pos();
  return extrinsics;
}

void appendMeasurement(
    ov_core::Feature &feature,
    const std::shared_ptr<State> &state,
    std::size_t camera_id,
    double timestamp,
    const Eigen::Vector3d &p_FinG) {

  const auto clone =
      state->_clones_IMU.at(timestamp);
  const auto camera =
      state->_cam_intrinsics_cameras.at(
          camera_id);

  const POCameraPose camera_pose =
      PoseOnlyGeometry::cameraPoseFromImu(
          imuPoseFromClone(clone),
          extrinsicsFromState(
              state, camera_id));

  const Eigen::Vector3d p_FinC =
      camera_pose.R_GtoC *
      (p_FinG - camera_pose.p_CinG);

  require(
      p_FinC.z() > 0.0,
      "synthetic landmark is behind camera");

  const Eigen::Vector2d normalized(
      p_FinC.x() / p_FinC.z(),
      p_FinC.y() / p_FinC.z());

  const Eigen::Vector2d pixel =
      camera->distort_d(normalized);

  Eigen::VectorXf uv(2);
  uv << static_cast<float>(pixel.x()),
        static_cast<float>(pixel.y());

  Eigen::VectorXf uv_norm(2);
  uv_norm <<
      static_cast<float>(normalized.x()),
      static_cast<float>(normalized.y());

  feature.timestamps[camera_id].push_back(
      timestamp);
  feature.uvs[camera_id].push_back(uv);
  feature.uvs_norm[camera_id].push_back(
      uv_norm);
}

struct Fixture {
  StateOptions options;
  std::shared_ptr<State> state;
  std::shared_ptr<ov_core::Feature> feature;

  Fixture() {
    options.num_cameras = 2;
    options.do_fej = true;
    options.do_calib_camera_pose = false;
    options.do_calib_camera_intrinsics = false;

    state = std::make_shared<State>(options);

    state->_cam_intrinsics_cameras[0] =
        makeCamera();
    state->_cam_intrinsics_cameras[1] =
        makeCamera();

    setExtrinsic(
        state->_calib_IMUtoCAM.at(0),
        Eigen::Vector3d::Zero());

    // With the OpenVINS convention this creates a camera
    // centre displaced in +x from the IMU.
    setExtrinsic(
        state->_calib_IMUtoCAM.at(1),
        Eigen::Vector3d(-0.30, 0.0, 0.0));

    state->_clones_IMU[10.0] =
        makeClone(
            Eigen::Vector3d(0.00, 0.00, 0.00),
            Eigen::Vector3d(0.01, -0.01, 0.00));

    state->_clones_IMU[10.1] =
        makeClone(
            Eigen::Vector3d(0.10, 0.01, 0.00),
            Eigen::Vector3d(0.11, 0.00, 0.00));

    state->_clones_IMU[10.2] =
        makeClone(
            Eigen::Vector3d(0.20, 0.02, 0.00),
            Eigen::Vector3d(0.21, 0.01, 0.00));

    feature = std::make_shared<ov_core::Feature>();
    feature->featid = 42;
    feature->to_delete = false;

    const Eigen::Vector3d p_FinG(
        0.40, 0.15, 5.0);

    // Same-timestamp stereo observations remain distinct.
    appendMeasurement(
        *feature, state, 0, 10.0, p_FinG);
    appendMeasurement(
        *feature, state, 1, 10.0, p_FinG);
    appendMeasurement(
        *feature, state, 0, 10.1, p_FinG);
    appendMeasurement(
        *feature, state, 0, 10.2, p_FinG);
  }
};

void testRealFeatureStateMapping() {
  Fixture fixture;

  const auto clone_10_before =
      fixture.state->_clones_IMU.at(10.0)->value();
  const auto clone_10_fej_before =
      fixture.state->_clones_IMU.at(10.0)->fej();

  PoseOnlyFeatureBuilderOptions builder_options;
  builder_options.base_pair_override = {0, 1};

  PoseOnlyFeatureBridgeResult result;

  require(
      PoseOnlyFeatureBridge::build(
          fixture.state,
          fixture.feature,
          builder_options,
          result),
      "bridge build failed: " + result.reason);

  require(
      result.measurement.observations.size() == 4,
      "bridge lost a feature observation");

  require(
      result.measurement.residual.rows() == 4,
      "four observations must yield four scalar rows");

  require(
      result.measurement.H_clones.rows() == 4,
      "Jacobian row count is incorrect");

  require(
      result.measurement.clone_timestamps.size() == 3,
      "three unique timestamps expected");

  require(
      result.measurement.H_clones.cols() == 18,
      "three six-DoF clone blocks expected");

  require(
      result.x_order.size() == 3,
      "x_order size does not match clone blocks");

  require(
      result.measurement.residual.norm() < 1e-3,
      "noise-free bridge residual is too large");

  for (std::size_t index = 0;
       index < result.x_order.size();
       ++index) {

    const double timestamp =
        result.measurement.clone_timestamps.at(
            index);

    require(
        result.x_order.at(index) ==
            fixture.state->_clones_IMU.at(timestamp),
        "x_order does not match H_clones block order");
  }

  for (const auto &observation :
       result.measurement.observations) {

    const auto clone =
        fixture.state->_clones_IMU.at(
            observation.timestamp);

    require(
        observation.imu_current.p_IinG.isApprox(
            clone->pos(), 0.0),
        "residual pose is not the current estimate");

    require(
        observation.imu_linearization.p_IinG.isApprox(
            clone->pos_fej(), 0.0),
        "FEJ pose was not used for the Jacobian");
  }

  require(
      fixture.state->_clones_IMU.at(10.0)
          ->value()
          .isApprox(clone_10_before, 0.0),
      "bridge modified current state");

  require(
      fixture.state->_clones_IMU.at(10.0)
          ->fej()
          .isApprox(clone_10_fej_before, 0.0),
      "bridge modified FEJ state");

  require(
      !fixture.feature->to_delete,
      "bridge modified feature deletion state");

  std::cout
      << "PASS real Feature/State mapping and state invariance\n";
}

void testFEOFfUsesCurrentPose() {
  Fixture fixture;
  fixture.state->_options.do_fej = false;

  PoseOnlyFeatureBuilderOptions builder_options;
  builder_options.base_pair_override = {0, 1};

  PoseOnlyFeatureBridgeResult result;

  require(
      PoseOnlyFeatureBridge::build(
          fixture.state,
          fixture.feature,
          builder_options,
          result),
      "non-FEJ bridge build failed: " +
          result.reason);

  for (const auto &observation :
       result.measurement.observations) {
    require(
        observation.imu_linearization.p_IinG.isApprox(
            observation.imu_current.p_IinG,
            0.0),
        "non-FEJ Jacobian did not use current pose");
  }

  std::cout << "PASS FEJ policy switch\n";
}

void testMissingCloneRejected() {
  Fixture fixture;
  fixture.feature->timestamps[0][2] = 99.0;

  PoseOnlyFeatureBridgeResult result;
  PoseOnlyFeatureBuilderOptions options;

  require(
      !PoseOnlyFeatureBridge::build(
          fixture.state,
          fixture.feature,
          options,
          result),
      "feature with missing clone was accepted");

  require(
      result.reason.find("missing IMU clone") !=
          std::string::npos,
      "missing-clone rejection reason was not preserved");

  std::cout << "PASS missing-clone rejection\n";
}

void testInvalidCameraRejected() {
  Fixture fixture;

  const Eigen::VectorXf uv =
      fixture.feature->uvs.at(0).front();
  const Eigen::VectorXf uv_norm =
      fixture.feature->uvs_norm.at(0).front();

  fixture.feature->timestamps[9] = {10.0};
  fixture.feature->uvs[9] = {uv};
  fixture.feature->uvs_norm[9] = {uv_norm};

  PoseOnlyFeatureBridgeResult result;
  PoseOnlyFeatureBuilderOptions options;

  require(
      !PoseOnlyFeatureBridge::build(
          fixture.state,
          fixture.feature,
          options,
          result),
      "feature with invalid camera ID was accepted");

  require(
      result.reason.find("camera extrinsic") !=
          std::string::npos ||
      result.reason.find("camera model") !=
          std::string::npos,
      "invalid-camera rejection reason was not preserved");

  std::cout << "PASS invalid-camera rejection\n";
}

void testMismatchedArraysRejected() {
  Fixture fixture;
  fixture.feature->uvs_norm[0].pop_back();

  PoseOnlyFeatureBridgeResult result;
  PoseOnlyFeatureBuilderOptions options;

  require(
      !PoseOnlyFeatureBridge::build(
          fixture.state,
          fixture.feature,
          options,
          result),
      "mismatched feature arrays were accepted");

  require(
      result.reason.find("lengths do not match") !=
          std::string::npos,
      "mismatched-array rejection reason was not preserved");

  std::cout << "PASS mismatched-array rejection\n";
}

void testCalibrationModesRejected() {
  Fixture fixture;
  PoseOnlyFeatureBridgeResult result;
  PoseOnlyFeatureBuilderOptions options;

  fixture.state->_options.do_calib_camera_pose =
      true;

  require(
      !PoseOnlyFeatureBridge::build(
          fixture.state,
          fixture.feature,
          options,
          result),
      "extrinsic-calibration mode was silently accepted");

  fixture.state->_options.do_calib_camera_pose =
      false;
  fixture.state->_options.do_calib_camera_intrinsics =
      true;

  require(
      !PoseOnlyFeatureBridge::build(
          fixture.state,
          fixture.feature,
          options,
          result),
      "intrinsic-calibration mode was silently accepted");

  std::cout
      << "PASS unsupported calibration-mode rejection\n";
}

} // namespace

int main() {
  try {
    testRealFeatureStateMapping();
    testFEOFfUsesCurrentPose();
    testMissingCloneRejected();
    testInvalidCameraRejected();
    testMismatchedArraysRejected();
    testCalibrationModesRejected();

    std::cout
        << "ALL POSE-ONLY FEATURE BRIDGE TESTS PASSED\n";
    return EXIT_SUCCESS;

  } catch (const std::exception &error) {
    std::cerr
        << "FAIL: " << error.what() << "\n";
    return EXIT_FAILURE;
  }
}
