#include "cam/CamBase.h"
#include "cam/CamEqui.h"
#include "cam/CamRadtan.h"
#include "update/PoseOnlyGeometry.h"
#include "update/PoseOnlyPixelModel.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using ov_msckf::POCameraPose;
using ov_msckf::PODepthResult;
using ov_msckf::PoseOnlyGeometry;
using ov_msckf::PoseOnlyPixelModel;

namespace {

struct Measurement {
  Eigen::Vector3d bearing;
  double depth = 0.0;
};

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

Measurement measure(
    const Eigen::Vector3d &p_FinG,
    const POCameraPose &pose) {

  const Eigen::Vector3d p_FinC =
      pose.R_GtoC * (p_FinG - pose.p_CinG);

  require(p_FinC.z() > 0.0, "feature is behind camera");

  Measurement result;
  result.bearing <<
      p_FinC.x() / p_FinC.z(),
      p_FinC.y() / p_FinC.z(),
      1.0;
  result.depth = p_FinC.z();
  return result;
}

std::vector<POCameraPose> makeScene() {
  std::vector<POCameraPose> poses;

  for (int k = 0; k < 3; ++k) {
    POCameraPose pose;
    pose.R_GtoC =
        euler(0.01 + 0.003 * k,
              0.02 - 0.002 * k,
             -0.015 + 0.004 * k);
    pose.p_CinG <<
        0.30 * k,
        0.012 * k,
        0.005 * k;
    poses.push_back(pose);
  }

  return poses;
}

std::vector<Eigen::Vector3d> bearingsFor(
    const Eigen::Vector3d &p_FinG,
    const std::vector<POCameraPose> &poses) {

  std::vector<Eigen::Vector3d> bearings;
  for (const auto &pose : poses) {
    bearings.push_back(measure(p_FinG, pose).bearing);
  }
  return bearings;
}

Eigen::Matrix<double, 2, 18> analyticNormalizedJacobian(
    const std::vector<Eigen::Vector3d> &bearings,
    const std::vector<POCameraPose> &poses,
    Eigen::Vector2d &predicted_normalized) {

  Eigen::Matrix<double, 2, 6> H_i;
  Eigen::Matrix<double, 2, 6> H_j;
  Eigen::Matrix<double, 2, 6> H_l;
  PODepthResult depth;

  require(
      PoseOnlyGeometry::allPoseJacobians(
          bearings[0], bearings[1], bearings[2],
          poses[0], poses[1], poses[2],
          H_i, H_j, H_l, &depth),
      "normalized all-pose Jacobian failed");

  require(
      PoseOnlyGeometry::predictNormalized(
          bearings[0], depth.depth,
          poses[0], poses[2],
          predicted_normalized),
      "normalized prediction failed");

  Eigen::Matrix<double, 2, 18> H;
  H << H_i, H_j, H_l;
  return H;
}

Eigen::Vector2d pixelResidual(
    const std::shared_ptr<ov_core::CamBase> &camera,
    const std::vector<Eigen::Vector3d> &bearings,
    const std::vector<POCameraPose> &poses,
    const Eigen::Vector2d &measured_pixel) {

  const PODepthResult depth =
      PoseOnlyGeometry::depthFromBasePair(
          bearings[0], bearings[1],
          poses[0], poses[1]);

  require(depth.valid, "depth failed in numerical residual");

  Eigen::Vector2d predicted_normalized;
  require(
      PoseOnlyGeometry::predictNormalized(
          bearings[0], depth.depth,
          poses[0], poses[2],
          predicted_normalized),
      "prediction failed in numerical residual");

  return measured_pixel -
         camera->distort_d(predicted_normalized);
}

std::vector<POCameraPose> perturbPose(
    const std::vector<POCameraPose> &poses,
    int column,
    double amount) {

  std::vector<POCameraPose> perturbed = poses;
  const int pose_index = column / 6;
  const int local_column = column % 6;

  if (local_column < 3) {
    Eigen::Vector3d dtheta = Eigen::Vector3d::Zero();
    dtheta(local_column) = amount;
    perturbed.at(pose_index).R_GtoC =
        (Eigen::Matrix3d::Identity() -
         PoseOnlyGeometry::skew(dtheta)) *
        perturbed.at(pose_index).R_GtoC;
  } else {
    perturbed.at(pose_index).p_CinG(local_column - 3) += amount;
  }

  return perturbed;
}

Eigen::Matrix<double, 2, 18> numericalPixelJacobian(
    const std::shared_ptr<ov_core::CamBase> &camera,
    const std::vector<Eigen::Vector3d> &bearings,
    const std::vector<POCameraPose> &poses,
    const Eigen::Vector2d &measured_pixel,
    double epsilon) {

  Eigen::Matrix<double, 2, 18> H;

  for (int column = 0; column < 18; ++column) {
    const auto plus =
        perturbPose(poses, column, epsilon);
    const auto minus =
        perturbPose(poses, column, -epsilon);

    H.col(column) =
        (pixelResidual(camera, bearings, plus, measured_pixel) -
         pixelResidual(camera, bearings, minus, measured_pixel)) /
        (2.0 * epsilon);
  }

  return H;
}

std::shared_ptr<ov_core::CamBase> makeRadtan() {
  auto camera =
      std::make_shared<ov_core::CamRadtan>(640, 480);

  Eigen::Matrix<double, 8, 1> calibration;
  calibration <<
      276.0, 275.5, 318.0, 240.0,
      -0.012, 0.004, 0.0004, -0.0003;

  camera->set_value(calibration);
  return camera;
}

std::shared_ptr<ov_core::CamBase> makeEqui() {
  auto camera =
      std::make_shared<ov_core::CamEqui>(640, 480);

  Eigen::Matrix<double, 8, 1> calibration;
  calibration <<
      276.0, 275.5, 318.0, 240.0,
      -0.010, 0.003, -0.0005, 0.0002;

  camera->set_value(calibration);
  return camera;
}

void testCameraModel(
    const std::string &name,
    const std::shared_ptr<ov_core::CamBase> &camera) {

  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  const auto poses = makeScene();
  const auto bearings = bearingsFor(p_FinG, poses);

  Eigen::Vector2d predicted_normalized;
  const Eigen::Matrix<double, 2, 18> H_normalized =
      analyticNormalizedJacobian(
          bearings, poses, predicted_normalized);

  const Eigen::Vector2d measured_pixel =
      camera->distort_d(bearings[2].head<2>());

  Eigen::Vector2d residual_pixel;
  Eigen::MatrixXd H_pixel_dynamic;
  Eigen::Vector2d predicted_pixel;
  Eigen::Matrix2d J_pixel_normalized;

  require(
      PoseOnlyPixelModel::evaluate(
          camera,
          measured_pixel,
          predicted_normalized,
          H_normalized,
          residual_pixel,
          H_pixel_dynamic,
          &predicted_pixel,
          &J_pixel_normalized),
      name + " pixel-model evaluation failed");

  require(
      H_pixel_dynamic.rows() == 2 &&
      H_pixel_dynamic.cols() == 18,
      name + " pixel Jacobian has wrong dimensions");

  require(
      residual_pixel.norm() < 1e-4,
      name + " exact pixel residual is not near zero");

  const Eigen::Matrix<double, 2, 18> H_pixel =
      H_pixel_dynamic;

  // CamBase::distort_d delegates through the float camera API. Test several
  // finite-difference steps and retain the best agreement to avoid judging
  // the analytical double Jacobian at a float-quantization-limited step.
  const std::vector<double> epsilons = {
      1e-3, 3e-4, 1e-4, 3e-5};

  double best_error =
      std::numeric_limits<double>::infinity();
  double best_epsilon = 0.0;

  for (double epsilon : epsilons) {
    const Eigen::Matrix<double, 2, 18> H_numerical =
        numericalPixelJacobian(
            camera, bearings, poses,
            measured_pixel, epsilon);

    const double error =
        (H_pixel - H_numerical)
            .cwiseAbs()
            .maxCoeff();

    if (error < best_error) {
      best_error = error;
      best_epsilon = epsilon;
    }
  }

  require(
      std::isfinite(best_error) && best_error < 5e-2,
      name + " pixel Jacobian finite-difference mismatch: " +
      std::to_string(best_error));

  require(
      predicted_pixel.allFinite() &&
      J_pixel_normalized.allFinite() &&
      H_pixel.allFinite(),
      name + " generated non-finite output");

  std::cout
      << "PASS " << name
      << " pixel model: residual=" << residual_pixel.norm()
      << " jacobian_error=" << best_error
      << " epsilon=" << best_epsilon
      << "\n";
}

void testInvalidInputs() {
  auto camera = makeRadtan();

  Eigen::Vector2d measured = Eigen::Vector2d::Zero();
  Eigen::Vector2d predicted = Eigen::Vector2d::Zero();
  Eigen::MatrixXd H_normalized =
      Eigen::MatrixXd::Zero(3, 18);
  Eigen::Vector2d residual;
  Eigen::MatrixXd H_pixel;

  require(
      !PoseOnlyPixelModel::evaluate(
          camera, measured, predicted,
          H_normalized, residual, H_pixel),
      "invalid normalized Jacobian row count must be rejected");

  std::shared_ptr<ov_core::CamBase> null_camera;
  H_normalized.resize(2, 18);
  H_normalized.setZero();

  require(
      !PoseOnlyPixelModel::evaluate(
          null_camera, measured, predicted,
          H_normalized, residual, H_pixel),
      "null camera must be rejected");

  std::cout << "PASS pixel-model invalid-input rejection\n";
}

} // namespace

int main() {
  try {
    testCameraModel("radtan", makeRadtan());
    testCameraModel("equi", makeEqui());
    testInvalidInputs();

    std::cout << "ALL POSE-ONLY PIXEL MODEL TESTS PASSED\n";
    return EXIT_SUCCESS;

  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << "\n";
    return EXIT_FAILURE;
  }
}
