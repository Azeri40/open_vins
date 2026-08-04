#include "cam/CamRadtan.h"
#include "update/PoseOnlyFeatureBuilder.h"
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
using ov_msckf::POFeatureObservation;
using ov_msckf::POImuPose;
using ov_msckf::PONumericalSafetyReason;
using ov_msckf::PoseOnlyFeatureBuilder;
using ov_msckf::PoseOnlyFeatureBuilderOptions;
using ov_msckf::PoseOnlyFeatureMeasurement;

namespace {

void require(bool condition, const std::string &message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

Eigen::Matrix3d euler(double rx, double ry, double rz) {
  const Eigen::AngleAxisd ax(rx, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd ay(ry, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd az(rz, Eigen::Vector3d::UnitZ());
  return (az * ay * ax).toRotationMatrix();
}

std::shared_ptr<ov_core::CamBase> makeCamera() {
  auto camera =
      std::make_shared<ov_core::CamRadtan>(640, 480);

  Eigen::Matrix<double, 8, 1> calibration;
  calibration <<
      276.0, 275.5, 318.0, 240.0,
      -0.012, 0.004, 0.0004, -0.0003;

  camera->set_value(calibration);
  return camera;
}

POFeatureObservation makeObservation(
    std::size_t camera_id,
    double timestamp,
    const POImuPose &imu_pose,
    const POCameraExtrinsics &extrinsics,
    const Eigen::Vector3d &p_FinG,
    const std::shared_ptr<ov_core::CamBase> &camera) {

  POFeatureObservation observation;
  observation.camera_id = camera_id;
  observation.timestamp = timestamp;
  observation.imu_current = imu_pose;
  observation.imu_linearization = imu_pose;
  observation.extrinsics_current = extrinsics;
  observation.camera = camera;

  const auto camera_pose =
      ov_msckf::PoseOnlyGeometry::cameraPoseFromImu(
          imu_pose, extrinsics);

  const Eigen::Vector3d p_FinC =
      camera_pose.R_GtoC *
      (p_FinG - camera_pose.p_CinG);

  require(p_FinC.z() > 0.0, "synthetic point behind camera");

  observation.bearing <<
      p_FinC.x() / p_FinC.z(),
      p_FinC.y() / p_FinC.z(),
      1.0;

  observation.measured_pixel =
      camera->distort_d(
          observation.bearing.head<2>());

  return observation;
}

std::vector<POFeatureObservation> makeMonocularTrack(
    std::size_t count) {

  const auto camera = makeCamera();
  const Eigen::Vector3d p_FinG(0.45, 0.17, 5.2);

  POCameraExtrinsics extrinsics;
  extrinsics.R_ItoC = Eigen::Matrix3d::Identity();
  extrinsics.p_IinC = Eigen::Vector3d::Zero();

  std::vector<POFeatureObservation> observations;

  for (std::size_t index = 0; index < count; ++index) {
    POImuPose imu;
    imu.R_GtoI =
        euler(
            0.002 * index,
            0.003 - 0.0005 * index,
            -0.004 + 0.001 * index);
    imu.p_IinG <<
        0.16 * index,
        0.01 * index,
        0.002 * index;

    observations.push_back(
        makeObservation(
            0,
            10.0 + 0.05 * index,
            imu,
            extrinsics,
            p_FinG,
            camera));
  }

  return observations;
}

void testRowCounts() {
  for (const std::size_t count : {3u, 4u, 7u}) {
    PoseOnlyFeatureMeasurement measurement;
    PoseOnlyFeatureBuilderOptions options;

    require(
        PoseOnlyFeatureBuilder::build(
            makeMonocularTrack(count),
            options,
            measurement),
        "row-count build failed: " + measurement.reason);

    const Eigen::Index expected_rows =
        static_cast<Eigen::Index>(2 * (count - 2));

    require(
        measurement.residual.rows() == expected_rows,
        "wrong residual row count");
    require(
        measurement.H_clones.rows() == expected_rows,
        "wrong Jacobian row count");
    require(
        measurement.target_observation_indices.size() ==
            count - 2,
        "wrong number of target observations");
    require(
        measurement.residual.norm() < 1e-3,
        "noise-free pixel residual is too large");
  }

  std::cout << "PASS row counts: 3->2, 4->4, 7->10\n";
}

void testBaseRowsOmitted() {
  PoseOnlyFeatureMeasurement measurement;
  PoseOnlyFeatureBuilderOptions options;

  require(
      PoseOnlyFeatureBuilder::build(
          makeMonocularTrack(5),
          options,
          measurement),
      "base-row omission build failed: " +
          measurement.reason);

  for (const auto target :
       measurement.target_observation_indices) {
    require(
        static_cast<int>(target) !=
            measurement.base_pair.first &&
        static_cast<int>(target) !=
            measurement.base_pair.second,
        "base observation generated a residual row");
  }

  require(
      measurement.target_observation_indices.size() == 3,
      "five observations must generate three targets");

  std::cout << "PASS base observations omitted\n";
}

void testStereoSameTimestampAccumulation() {
  const auto camera0 = makeCamera();
  const auto camera1 = makeCamera();
  const Eigen::Vector3d p_FinG(0.25, 0.08, 4.0);

  POCameraExtrinsics cam0;
  cam0.R_ItoC = Eigen::Matrix3d::Identity();
  cam0.p_IinC = Eigen::Vector3d::Zero();

  POCameraExtrinsics cam1;
  cam1.R_ItoC = Eigen::Matrix3d::Identity();
  cam1.p_IinC = Eigen::Vector3d(0.30, 0.0, 0.0);

  POImuPose imu0;
  imu0.R_GtoI = Eigen::Matrix3d::Identity();
  imu0.p_IinG = Eigen::Vector3d::Zero();

  POImuPose imu1 = imu0;
  imu1.p_IinG = Eigen::Vector3d(0.01, 0.0, 0.0);

  std::vector<POFeatureObservation> observations;
  observations.push_back(
      makeObservation(
          0, 20.0, imu0, cam0,
          p_FinG, camera0));
  observations.push_back(
      makeObservation(
          1, 20.0, imu0, cam1,
          p_FinG, camera1));
  observations.push_back(
      makeObservation(
          0, 20.1, imu1, cam0,
          p_FinG, camera0));

  PoseOnlyFeatureMeasurement measurement;
  PoseOnlyFeatureBuilderOptions options;
  options.base_pair_override = {0, 1};

  require(
      PoseOnlyFeatureBuilder::build(
          observations, options, measurement),
      "stereo build failed: " + measurement.reason);

  require(
      measurement.observations.size() == 3,
      "stereo observations were merged incorrectly");
  require(
      measurement.clone_timestamps.size() == 2,
      "same-timestamp stereo must use one clone block");
  require(
      measurement.H_clones.cols() == 12,
      "two unique clones must produce twelve columns");
  require(
      measurement.residual.rows() == 2,
      "three observations must produce two rows");
  require(
      measurement.residual.norm() < 1e-3,
      "stereo residual is too large");
  require(
      measurement.H_clones.block<2, 6>(0, 0)
              .cwiseAbs().maxCoeff() > 0.0,
      "same-timestamp base contributions were not accumulated");

  std::cout
      << "PASS stereo identity and same-clone accumulation\n";
}

void testNumericalSafetyRejection() {
  auto observations = makeMonocularTrack(4);

  PoseOnlyFeatureBuilderOptions options;
  options.base_pair_override = {0, 1};
  options.numerical_safety.maximum_residual_rms = 0.01;

  // Preserve finite inputs but force a residual above the deliberately
  // tiny test-only safety cap.
  observations.back().measured_pixel.x() += 10.0;

  PoseOnlyFeatureMeasurement measurement;

  require(
      !PoseOnlyFeatureBuilder::build(
          observations,
          options,
          measurement),
      "oversized finite residual should be rejected");

  require(
      measurement.numerical_safety_reason ==
          PONumericalSafetyReason::ResidualMagnitude,
      "residual safety reason was not propagated");

  require(
      std::isfinite(
          measurement.numerical_safety_observed) &&
      measurement.numerical_safety_observed >
          measurement.numerical_safety_limit,
      "residual safety diagnostics are inconsistent");

  std::cout
      << "PASS numerical residual safety rejection\n";
}

void testDegenerateRejection() {
  PoseOnlyFeatureMeasurement measurement;
  PoseOnlyFeatureBuilderOptions options;

  require(
      !PoseOnlyFeatureBuilder::build(
          makeMonocularTrack(2),
          options,
          measurement),
      "two-observation track should be rejected");

  auto observations = makeMonocularTrack(3);
  for (auto &observation : observations) {
    observation.imu_current.p_IinG.setZero();
    observation.imu_linearization.p_IinG.setZero();
  }

  require(
      !PoseOnlyFeatureBuilder::build(
          observations,
          options,
          measurement),
      "zero-baseline track should be rejected");

  observations = makeMonocularTrack(3);
  observations[1].measured_pixel.x() =
      std::numeric_limits<double>::quiet_NaN();

  require(
      !PoseOnlyFeatureBuilder::build(
          observations,
          options,
          measurement),
      "non-finite input should be rejected");

  std::cout << "PASS degenerate and invalid-input rejection\n";
}

} // namespace

int main() {
  try {
    testRowCounts();
    testBaseRowsOmitted();
    testStereoSameTimestampAccumulation();
    testNumericalSafetyRejection();
    testDegenerateRejection();

    std::cout
        << "ALL POSE-ONLY FEATURE BUILDER TESTS PASSED\n";
    return EXIT_SUCCESS;

  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << "\n";
    return EXIT_FAILURE;
  }
}
