#include "cam/CamRadtan.h"
#include "feat/Feature.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/PoseJPL.h"
#include "update/PoseOnlyGeometry.h"
#include "update/PoseOnlyFeatureBridge.h"
#include "update/UpdaterPOMSCKF.h"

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
using ov_msckf::PoseOnlyFeatureBuilderOptions;
using ov_msckf::PoseOnlyFeatureBridge;
using ov_msckf::PoseOnlyFeatureBridgeResult;
using ov_msckf::PoseOnlyGeometry;
using ov_msckf::State;
using ov_msckf::StateHelper;
using ov_msckf::StateOptions;
using ov_msckf::UpdaterOptions;
using ov_msckf::UpdaterPOMSCKF;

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

void setPose(
    const std::shared_ptr<ov_type::PoseJPL> &pose,
    const Eigen::Vector3d &current_position,
    const Eigen::Vector3d &fej_position) {

  pose->set_value(
      poseValue(current_position));
  pose->set_fej(
      poseValue(fej_position));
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
    const Eigen::Vector3d &landmark,
    const Eigen::Vector2d &pixel_offset =
        Eigen::Vector2d::Zero()) {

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
      (landmark - camera_pose.p_CinG);

  require(
      p_FinC.z() > 0.0,
      "landmark is behind synthetic camera");

  const Eigen::Vector2d normalized(
      p_FinC.x() / p_FinC.z(),
      p_FinC.y() / p_FinC.z());

  const Eigen::Vector2d pixel =
      camera->distort_d(normalized) +
      pixel_offset;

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
  StateOptions state_options;
  std::shared_ptr<State> state;

  Fixture() {
    state_options.num_cameras = 2;
    state_options.do_fej = true;
    state_options.do_calib_camera_pose = false;
    state_options.do_calib_camera_intrinsics = false;
    state_options.do_calib_camera_timeoffset = false;

    state = std::make_shared<State>(
        state_options);

    state->_cam_intrinsics_cameras[0] =
        makeCamera();
    state->_cam_intrinsics_cameras[1] =
        makeCamera();

    setPose(
        state->_calib_IMUtoCAM.at(0),
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    setPose(
        state->_calib_IMUtoCAM.at(1),
        Eigen::Vector3d(-0.30, 0.0, 0.0),
        Eigen::Vector3d(-0.30, 0.0, 0.0));

    addClone(
        10.0,
        Eigen::Vector3d(0.00, 0.00, 0.00),
        Eigen::Vector3d(0.01, -0.01, 0.00));

    addClone(
        10.1,
        Eigen::Vector3d(0.10, 0.01, 0.00),
        Eigen::Vector3d(0.11, 0.00, 0.00));

    addClone(
        10.2,
        Eigen::Vector3d(0.20, 0.02, 0.00),
        Eigen::Vector3d(0.21, 0.01, 0.00));
  }

  void addClone(
      double timestamp,
      const Eigen::Vector3d &current_position,
      const Eigen::Vector3d &fej_position) {

    setPose(
        state->_imu->pose(),
        current_position,
        fej_position);

    state->_timestamp = timestamp;

    StateHelper::augment_clone(
        state,
        Eigen::Vector3d::Zero());
  }

  std::shared_ptr<ov_core::Feature> makeFeature(
      std::size_t feature_id,
      const Eigen::Vector3d &landmark,
      const Eigen::Vector2d &target_offset =
          Eigen::Vector2d::Zero()) const {

    auto feature =
        std::make_shared<ov_core::Feature>();

    feature->featid = feature_id;
    feature->to_delete = false;

    // Deliberately poison conventional triangulated fields.
    // The pose-only updater must not read them.
    feature->p_FinG =
        Eigen::Vector3d::Constant(
            std::numeric_limits<double>::quiet_NaN());

    feature->p_FinA =
        Eigen::Vector3d::Constant(
            std::numeric_limits<double>::quiet_NaN());

    appendMeasurement(
        *feature, state, 0, 10.0, landmark);

    appendMeasurement(
        *feature, state, 1, 10.0, landmark);

    appendMeasurement(
        *feature, state, 0, 10.1, landmark);

    appendMeasurement(
        *feature,
        state,
        0,
        10.2,
        landmark,
        target_offset);

    return feature;
  }
};

PoseOnlyFeatureBuilderOptions builderOptions() {
  PoseOnlyFeatureBuilderOptions options;
  options.base_pair_override = {0, 1};
  return options;
}

void testAcceptedFeatureUpdatesState() {
  Fixture fixture;

  auto feature =
      fixture.makeFeature(
          1,
          Eigen::Vector3d(0.40, 0.15, 5.0),
          Eigen::Vector2d(0.30, -0.20));

  std::vector<std::shared_ptr<ov_core::Feature>>
      features{feature};

  PoseOnlyFeatureBridgeResult measurement_before;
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

  const Eigen::VectorXd current_before =
      fixture.state->_clones_IMU.at(10.2)->value();

  const Eigen::VectorXd fej_before =
      fixture.state->_clones_IMU.at(10.2)->fej();

  UpdaterOptions updater_options;
  updater_options.sigma_pix = 1.0;
  updater_options.chi2_multipler = 100.0;

  UpdaterPOMSCKF updater(
      updater_options,
      builderOptions());

  require(
      updater.update(
          fixture.state,
          features),
      "accepted PO feature did not apply an EKF update");

  const auto &stats = updater.lastStats();

  require(
      stats.features_input == 1 &&
      stats.features_accepted == 1,
      "accepted-feature statistics are incorrect");

  require(
      stats.raw_residual_rows == 4,
      "four observations must produce 2(n-2)=4 rows");

  require(
      stats.compressed_residual_rows == 4,
      "fat one-feature system should not be compressed");

  require(
      stats.active_state_columns == 18,
      "three clone blocks must produce 18 columns");

  require(
      stats.ekf_update_applied,
      "EKF update flag was not set");

  require(
      feature->to_delete,
      "consumed feature was not marked for deletion");

  const Eigen::VectorXd current_after =
      fixture.state->_clones_IMU.at(10.2)->value();

  require(
      (current_after - current_before).norm() > 0.0,
      "current clone estimate did not change");

  PoseOnlyFeatureBridgeResult measurement_after;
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
      << "\n";

  require(
      fixture.state->_clones_IMU.at(10.2)
          ->fej()
          .isApprox(fej_before, 0.0),
      "EKF update changed FEJ values");

  std::cout
      << "PASS accepted feature, DOF, EKF update, and FEJ invariance\n";
}

void testChiSquareRejectionCausesNoUpdate() {
  Fixture fixture;

  auto feature =
      fixture.makeFeature(
          2,
          Eigen::Vector3d(0.45, -0.10, 4.5),
          Eigen::Vector2d(200.0, -150.0));

  std::vector<std::shared_ptr<ov_core::Feature>>
      features{feature};

  const Eigen::VectorXd before =
      fixture.state->_clones_IMU.at(10.2)->value();

  UpdaterOptions updater_options;
  updater_options.sigma_pix = 1.0;
  updater_options.chi2_multipler = 1.0;

  UpdaterPOMSCKF updater(
      updater_options,
      builderOptions());

  require(
      !updater.update(
          fixture.state,
          features),
      "chi-square rejected system applied an update");

  const auto &stats = updater.lastStats();

  require(
      stats.features_chi2_rejected == 1 &&
      stats.features_accepted == 0,
      "chi-square rejection statistics are incorrect");

  require(
      fixture.state->_clones_IMU.at(10.2)
          ->value()
          .isApprox(before, 0.0),
      "state changed after complete rejection");

  std::cout
      << "PASS chi-square rejection and no-update behavior\n";
}

void testNumericalSafetyRejection() {
  Fixture fixture;

  auto feature =
      fixture.makeFeature(
          20,
          Eigen::Vector3d(0.40, 0.15, 5.0),
          Eigen::Vector2d(0.30, -0.20));

  std::vector<std::shared_ptr<ov_core::Feature>>
      features{feature};

  PoseOnlyFeatureBuilderOptions options =
      builderOptions();
  options.numerical_safety.maximum_residual_rms = 0.01;

  UpdaterOptions updater_options;
  updater_options.sigma_pix = 1.0;
  updater_options.chi2_multipler = 1000.0;

  UpdaterPOMSCKF updater(
      updater_options,
      options);

  require(
      !updater.update(
          fixture.state,
          features),
      "numerical-safety rejected feature applied an update");

  const auto &stats = updater.lastStats();

  require(
      stats.features_numerical_rejected == 1 &&
      stats.numerical_residual_rejected == 1,
      "numerical residual rejection was not counted");

  require(
      stats.features_build_rejected == 0 &&
      stats.features_chi2_rejected == 0 &&
      stats.features_accepted == 0,
      "numerical rejection was misclassified");

  require(
      feature->to_delete,
      "numerically rejected feature was not marked for deletion");

  std::cout
      << "PASS numerical-safety rejection before chi-square\n";
}

void testBridgeBuildRejection() {
  Fixture fixture;

  auto feature =
      fixture.makeFeature(
          3,
          Eigen::Vector3d(0.35, 0.12, 5.5));

  // Add a measurement under a camera ID that does not exist
  // in State. Its timestamp is valid, so normal old-measurement
  // cleaning will not remove it. The Feature/State bridge must
  // reject the feature.
  const Eigen::VectorXf uv =
      feature->uvs.at(0).front();

  const Eigen::VectorXf uv_norm =
      feature->uvs_norm.at(0).front();

  feature->timestamps[9] = {10.0};
  feature->uvs[9] = {uv};
  feature->uvs_norm[9] = {uv_norm};

  std::vector<std::shared_ptr<ov_core::Feature>>
      features{feature};

  UpdaterOptions updater_options;
  updater_options.chi2_multipler = 100.0;

  UpdaterPOMSCKF updater(
      updater_options,
      builderOptions());

  require(
      !updater.update(
          fixture.state,
          features),
      "invalid-camera feature applied an update");

  const auto &stats = updater.lastStats();

  require(
      stats.features_build_rejected == 1,
      "bridge build rejection was not counted");

  require(
      stats.features_accepted == 0,
      "rejected feature was counted as accepted");

  require(
      feature->to_delete,
      "rejected feature was not marked for deletion");

  std::cout
      << "PASS bridge/build rejection path\n";
}

void testMeasurementCompression() {
  Fixture fixture;

  std::vector<std::shared_ptr<ov_core::Feature>>
      features;

  for (std::size_t index = 0; index < 6; ++index) {
    features.push_back(
        fixture.makeFeature(
            100 + index,
            Eigen::Vector3d(
                0.25 + 0.04 * index,
                -0.10 + 0.03 * index,
                4.0 + 0.25 * index),
            Eigen::Vector2d(
                0.03 * static_cast<double>(index + 1),
                -0.02 * static_cast<double>(index + 1))));
  }

  UpdaterOptions updater_options;
  updater_options.sigma_pix = 1.0;
  updater_options.chi2_multipler = 1000.0;

  UpdaterPOMSCKF updater(
      updater_options,
      builderOptions());

  require(
      updater.update(
          fixture.state,
          features),
      "multi-feature PO update failed");

  const auto &stats = updater.lastStats();

  require(
      stats.features_accepted == 6,
      "not all compression-test features were accepted");

  require(
      stats.raw_residual_rows == 24,
      "six four-row tracks must produce 24 raw rows");

  require(
      stats.active_state_columns == 18,
      "compression test expected 18 active columns");

  require(
      stats.compressed_residual_rows == 18,
      "24x18 system was not compressed to 18 rows");

  std::cout
      << "PASS aggregate assembly and measurement compression\n";
}

void testTooShortTrackRejected() {
  Fixture fixture;

  auto feature =
      std::make_shared<ov_core::Feature>();

  feature->featid = 4;
  feature->to_delete = false;

  const Eigen::Vector3d landmark(
      0.4, 0.1, 5.0);

  appendMeasurement(
      *feature,
      fixture.state,
      0,
      10.0,
      landmark);

  appendMeasurement(
      *feature,
      fixture.state,
      1,
      10.0,
      landmark);

  std::vector<std::shared_ptr<ov_core::Feature>>
      features{feature};

  UpdaterOptions updater_options;

  UpdaterPOMSCKF updater(
      updater_options,
      builderOptions());

  require(
      !updater.update(
          fixture.state,
          features),
      "two-observation track incorrectly applied an update");

  require(
      updater.lastStats().features_too_short == 1,
      "short-track rejection was not counted");

  require(
      feature->to_delete,
      "short track was not marked for deletion");

  std::cout
      << "PASS minimum three-observation policy\n";
}

} // namespace

int main() {
  try {
    testAcceptedFeatureUpdatesState();
    testChiSquareRejectionCausesNoUpdate();
    testNumericalSafetyRejection();
    testBridgeBuildRejection();
    testMeasurementCompression();
    testTooShortTrackRejected();

    std::cout
        << "ALL POSE-ONLY UPDATER TESTS PASSED\n";
    return EXIT_SUCCESS;

  } catch (const std::exception &error) {
    std::cerr
        << "FAIL: " << error.what() << "\n";
    return EXIT_FAILURE;
  }
}
