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
#include <iomanip>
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
    const auto plus = perturbPose(poses, column, epsilon);
    const auto minus = perturbPose(poses, column, -epsilon);

    H.col(column) =
        (pixelResidual(camera, bearings, plus, measured_pixel) -
         pixelResidual(camera, bearings, minus, measured_pixel)) /
        (2.0 * epsilon);
  }

  return H;
}

Eigen::Matrix2d numericalProjectionJacobian(
    const std::shared_ptr<ov_core::CamBase> &camera,
    const Eigen::Vector2d &z_normalized,
    double epsilon) {

  Eigen::Matrix2d J;

  for (int column = 0; column < 2; ++column) {
    Eigen::Vector2d plus = z_normalized;
    Eigen::Vector2d minus = z_normalized;
    plus(column) += epsilon;
    minus(column) -= epsilon;

    J.col(column) =
        (camera->distort_d(plus) -
         camera->distort_d(minus)) /
        (2.0 * epsilon);
  }

  return J;
}

double maxAbsError(
    const Eigen::MatrixXd &analytic,
    const Eigen::MatrixXd &numeric) {

  return (analytic - numeric)
      .cwiseAbs()
      .maxCoeff();
}

// Hybrid scaled error: relative for values above one, absolute below one.
// This avoids meaningless huge "relative" errors for analytically zero terms.
double maxScaledError(
    const Eigen::MatrixXd &analytic,
    const Eigen::MatrixXd &numeric) {

  double worst = 0.0;

  for (Eigen::Index row = 0; row < analytic.rows(); ++row) {
    for (Eigen::Index col = 0; col < analytic.cols(); ++col) {
      const double scale = std::max(
          1.0,
          std::max(
              std::abs(analytic(row, col)),
              std::abs(numeric(row, col))));

      worst = std::max(
          worst,
          std::abs(analytic(row, col) - numeric(row, col)) /
              scale);
    }
  }

  return worst;
}

struct BlockMetrics {
  double abs_error = 0.0;
  double scaled_error = 0.0;
};

BlockMetrics blockMetrics(
    const Eigen::Matrix<double, 2, 18> &analytic,
    const Eigen::Matrix<double, 2, 18> &numeric,
    int first_column) {

  const Eigen::MatrixXd a = analytic.block(0, first_column, 2, 3);
  const Eigen::MatrixXd n = numeric.block(0, first_column, 2, 3);

  BlockMetrics result;
  result.abs_error = maxAbsError(a, n);
  result.scaled_error = maxScaledError(a, n);
  return result;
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

void diagnoseCamera(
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
  Eigen::Matrix2d J_projection;

  require(
      PoseOnlyPixelModel::evaluate(
          camera,
          measured_pixel,
          predicted_normalized,
          H_normalized,
          residual_pixel,
          H_pixel_dynamic,
          nullptr,
          &J_projection),
      name + " pixel-model evaluation failed");

  require(
      H_pixel_dynamic.rows() == 2 &&
      H_pixel_dynamic.cols() == 18,
      name + " pixel Jacobian has wrong dimensions");

  const Eigen::Matrix<double, 2, 18> H_pixel =
      H_pixel_dynamic;

  const std::vector<double> epsilons = {
      1e-2, 3e-3, 1e-3, 3e-4, 1e-4,
      3e-5, 1e-5, 3e-6, 1e-6, 3e-7,
      1e-7, 3e-8, 1e-8, 3e-9, 1e-9};

  double best_scaled =
      std::numeric_limits<double>::infinity();
  double best_abs =
      std::numeric_limits<double>::infinity();
  double best_h = 0.0;

  std::cout << "CAMERA " << name
            << " residual_norm=" << residual_pixel.norm()
            << " max_abs_H=" << H_pixel.cwiseAbs().maxCoeff()
            << "\n";

  for (const double h : epsilons) {
    const Eigen::Matrix2d J_projection_numeric =
        numericalProjectionJacobian(
            camera, predicted_normalized, h);

    const Eigen::Matrix<double, 2, 18> H_numeric =
        numericalPixelJacobian(
            camera, bearings, poses,
            measured_pixel, h);

    const double projection_abs =
        maxAbsError(J_projection, J_projection_numeric);
    const double projection_scaled =
        maxScaledError(J_projection, J_projection_numeric);
    const double overall_abs =
        maxAbsError(H_pixel, H_numeric);
    const double overall_scaled =
        maxScaledError(H_pixel, H_numeric);

    const BlockMetrics i_rot = blockMetrics(H_pixel, H_numeric, 0);
    const BlockMetrics i_pos = blockMetrics(H_pixel, H_numeric, 3);
    const BlockMetrics j_rot = blockMetrics(H_pixel, H_numeric, 6);
    const BlockMetrics j_pos = blockMetrics(H_pixel, H_numeric, 9);
    const BlockMetrics l_rot = blockMetrics(H_pixel, H_numeric, 12);
    const BlockMetrics l_pos = blockMetrics(H_pixel, H_numeric, 15);

    std::cout
        << std::scientific << std::setprecision(6)
        << "SWEEP camera=" << name
        << " h=" << h
        << " projection_abs=" << projection_abs
        << " projection_scaled=" << projection_scaled
        << " overall_abs=" << overall_abs
        << " overall_scaled=" << overall_scaled
        << " i_rot_abs=" << i_rot.abs_error
        << " i_rot_scaled=" << i_rot.scaled_error
        << " i_pos_abs=" << i_pos.abs_error
        << " i_pos_scaled=" << i_pos.scaled_error
        << " j_rot_abs=" << j_rot.abs_error
        << " j_rot_scaled=" << j_rot.scaled_error
        << " j_pos_abs=" << j_pos.abs_error
        << " j_pos_scaled=" << j_pos.scaled_error
        << " l_rot_abs=" << l_rot.abs_error
        << " l_rot_scaled=" << l_rot.scaled_error
        << " l_pos_abs=" << l_pos.abs_error
        << " l_pos_scaled=" << l_pos.scaled_error
        << "\n";

    if (overall_scaled < best_scaled) {
      best_scaled = overall_scaled;
      best_abs = overall_abs;
      best_h = h;
    }
  }

  std::cout
      << std::scientific << std::setprecision(6)
      << "BEST camera=" << name
      << " h=" << best_h
      << " overall_abs=" << best_abs
      << " overall_scaled=" << best_scaled
      << "\n";
}

} // namespace

int main() {
  try {
    diagnoseCamera("radtan", makeRadtan());
    diagnoseCamera("equi", makeEqui());

    std::cout << "PIXEL JACOBIAN DIAGNOSTIC COMPLETED\n";
    return EXIT_SUCCESS;

  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << "\n";
    return EXIT_FAILURE;
  }
}
