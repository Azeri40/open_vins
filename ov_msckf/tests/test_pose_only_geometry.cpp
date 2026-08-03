#include "update/PoseOnlyGeometry.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using ov_msckf::POCameraExtrinsics;
using ov_msckf::POCameraPose;
using ov_msckf::PODepthResult;
using ov_msckf::POImuPose;
using ov_msckf::PoseOnlyGeometry;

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

void requireNear(
    double actual,
    double expected,
    double tolerance,
    const std::string &message) {
  if (!std::isfinite(actual) ||
      std::abs(actual - expected) > tolerance) {
    throw std::runtime_error(
        message + ": actual=" + std::to_string(actual) +
        " expected=" + std::to_string(expected));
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

  Measurement measurement;
  measurement.bearing <<
      p_FinC.x() / p_FinC.z(),
      p_FinC.y() / p_FinC.z(),
      1.0;
  measurement.depth = p_FinC.z();
  return measurement;
}

std::vector<POCameraPose> makeScene(double baseline) {
  std::vector<POCameraPose> poses;
  const Eigen::Matrix3d R = euler(0.01, 0.02, -0.015);

  for (double t : {0.0, baseline, 2.0 * baseline}) {
    POCameraPose pose;
    pose.R_GtoC = R;
    pose.p_CinG << t, 0.02 * t, 0.0;
    poses.push_back(pose);
  }

  return poses;
}

std::vector<POImuPose> makeImuScene(double baseline) {
  std::vector<POImuPose> poses;
  const Eigen::Matrix3d R = euler(0.01, 0.02, -0.015);

  for (double t : {0.0, baseline, 2.0 * baseline}) {
    POImuPose pose;
    pose.R_GtoI = R;
    pose.p_IinG << t, 0.02 * t, 0.0;
    poses.push_back(pose);
  }

  return poses;
}

POCameraExtrinsics makeExtrinsics() {
  POCameraExtrinsics extrinsics;
  extrinsics.R_ItoC = euler(0.02, -0.01, 0.015);
  extrinsics.p_IinC << 0.05, -0.02, 0.01;
  return extrinsics;
}

std::vector<POCameraPose> cameraPosesFromImu(
    const std::vector<POImuPose> &imu_poses,
    const POCameraExtrinsics &extrinsics) {
  std::vector<POCameraPose> camera_poses;
  camera_poses.reserve(imu_poses.size());

  for (const auto &imu_pose : imu_poses) {
    camera_poses.push_back(
        PoseOnlyGeometry::cameraPoseFromImu(
            imu_pose, extrinsics));
  }

  return camera_poses;
}

std::vector<Eigen::Vector3d> bearingsFor(
    const Eigen::Vector3d &p_FinG,
    const std::vector<POCameraPose> &poses) {
  std::vector<Eigen::Vector3d> bearings;
  bearings.reserve(poses.size());

  for (const auto &pose : poses) {
    bearings.push_back(measure(p_FinG, pose).bearing);
  }

  return bearings;
}

Eigen::Matrix<double, 2, 6> numericalPoseJacobian(
    const std::vector<Eigen::Vector3d> &bearings,
    const std::vector<POCameraPose> &poses,
    int pose_index,
    double epsilon = 1e-7) {

  require(pose_index >= 0 && pose_index < 3, "invalid pose index");

  Eigen::Matrix<double, 2, 6> H_numeric;

  for (int column = 0; column < 6; ++column) {
    Eigen::Vector2d residual_plus;
    Eigen::Vector2d residual_minus;

    for (int sign : {1, -1}) {
      auto perturbed = poses;
      POCameraPose &pose = perturbed.at(static_cast<std::size_t>(pose_index));

      if (column < 3) {
        Eigen::Vector3d delta = Eigen::Vector3d::Zero();
        delta(column) = static_cast<double>(sign) * epsilon;
        pose.R_GtoC =
            (Eigen::Matrix3d::Identity() - PoseOnlyGeometry::skew(delta)) *
            pose.R_GtoC;
      } else {
        Eigen::Vector3d delta = Eigen::Vector3d::Zero();
        delta(column - 3) = static_cast<double>(sign) * epsilon;
        pose.p_CinG += delta;
      }

      Eigen::Vector2d residual;
      require(
          PoseOnlyGeometry::normalizedResidual(
              bearings[0], bearings[1], bearings[2],
              perturbed[0], perturbed[1], perturbed[2],
              residual),
          "finite-difference residual rejected");

      if (sign > 0) {
        residual_plus = residual;
      } else {
        residual_minus = residual;
      }
    }

    H_numeric.col(column) =
        (residual_plus - residual_minus) / (2.0 * epsilon);
  }

  return H_numeric;
}

Eigen::Matrix<double, 2, 6> numericalCloneJacobian(
    const std::vector<Eigen::Vector3d> &bearings,
    const std::vector<POImuPose> &imu_poses,
    const POCameraExtrinsics &extrinsics,
    int pose_index,
    double epsilon = 1e-7) {

  require(pose_index >= 0 && pose_index < 3, "invalid clone index");

  Eigen::Matrix<double, 2, 6> H_numeric;

  for (int column = 0; column < 6; ++column) {
    Eigen::Vector2d residual_plus;
    Eigen::Vector2d residual_minus;

    for (int sign : {1, -1}) {
      auto perturbed = imu_poses;
      POImuPose &pose =
          perturbed.at(static_cast<std::size_t>(pose_index));

      if (column < 3) {
        Eigen::Vector3d delta = Eigen::Vector3d::Zero();
        delta(column) = static_cast<double>(sign) * epsilon;
        pose.R_GtoI =
            (Eigen::Matrix3d::Identity() -
             PoseOnlyGeometry::skew(delta)) *
            pose.R_GtoI;
      } else {
        Eigen::Vector3d delta = Eigen::Vector3d::Zero();
        delta(column - 3) = static_cast<double>(sign) * epsilon;
        pose.p_IinG += delta;
      }

      const auto camera_poses =
          cameraPosesFromImu(perturbed, extrinsics);

      Eigen::Vector2d residual;
      require(
          PoseOnlyGeometry::normalizedResidual(
              bearings[0], bearings[1], bearings[2],
              camera_poses[0], camera_poses[1], camera_poses[2],
              residual),
          "clone finite-difference residual rejected");

      if (sign > 0) {
        residual_plus = residual;
      } else {
        residual_minus = residual;
      }
    }

    H_numeric.col(column) =
        (residual_plus - residual_minus) / (2.0 * epsilon);
  }

  return H_numeric;
}

void testCameraToCloneJacobianBridge() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  const auto imu_poses = makeImuScene(0.30);
  const auto extrinsics = makeExtrinsics();
  const auto camera_poses =
      cameraPosesFromImu(imu_poses, extrinsics);
  const auto bearings = bearingsFor(p_FinG, camera_poses);

  Eigen::Matrix<double, 2, 6> H_camera_i;
  Eigen::Matrix<double, 2, 6> H_camera_j;
  Eigen::Matrix<double, 2, 6> H_camera_l;

  require(
      PoseOnlyGeometry::allPoseJacobians(
          bearings[0], bearings[1], bearings[2],
          camera_poses[0], camera_poses[1], camera_poses[2],
          H_camera_i, H_camera_j, H_camera_l),
      "camera-pose Jacobians rejected");

  Eigen::Matrix<double, 2, 6> H_clone_i;
  Eigen::Matrix<double, 2, 6> H_clone_j;
  Eigen::Matrix<double, 2, 6> H_clone_l;

  require(
      PoseOnlyGeometry::mapCameraJacobianToClone(
          H_camera_i, imu_poses[0], extrinsics, H_clone_i),
      "base-i clone mapping rejected");
  require(
      PoseOnlyGeometry::mapCameraJacobianToClone(
          H_camera_j, imu_poses[1], extrinsics, H_clone_j),
      "base-j clone mapping rejected");
  require(
      PoseOnlyGeometry::mapCameraJacobianToClone(
          H_camera_l, imu_poses[2], extrinsics, H_clone_l),
      "target clone mapping rejected");

  const Eigen::Matrix<double, 2, 6> H_numeric_i =
      numericalCloneJacobian(
          bearings, imu_poses, extrinsics, 0);
  const Eigen::Matrix<double, 2, 6> H_numeric_j =
      numericalCloneJacobian(
          bearings, imu_poses, extrinsics, 1);
  const Eigen::Matrix<double, 2, 6> H_numeric_l =
      numericalCloneJacobian(
          bearings, imu_poses, extrinsics, 2);

  const double error_i =
      (H_clone_i - H_numeric_i).cwiseAbs().maxCoeff();
  const double error_j =
      (H_clone_j - H_numeric_j).cwiseAbs().maxCoeff();
  const double error_l =
      (H_clone_l - H_numeric_l).cwiseAbs().maxCoeff();
  const double max_error =
      std::max(error_i, std::max(error_j, error_l));

  require(max_error < 1e-6, "camera-to-clone Jacobian mismatch");

  std::cout
      << "PASS camera-to-clone Jacobian bridge: base_i_error="
      << error_i << " base_j_error=" << error_j
      << " target_error=" << error_l << "\n";
}

void testTargetPoseJacobian() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  const auto poses = makeScene(0.30);
  const auto bearings = bearingsFor(p_FinG, poses);

  const PODepthResult depth =
      PoseOnlyGeometry::depthFromBasePair(
          bearings[0], bearings[1], poses[0], poses[1]);
  require(depth.valid, "target-Jacobian depth rejected");

  Eigen::Matrix<double, 2, 6> H_analytic;
  require(
      PoseOnlyGeometry::targetPoseJacobian(
          bearings[0], depth.depth,
          poses[0], poses[2], H_analytic),
      "analytical target Jacobian rejected");

  const Eigen::Matrix<double, 2, 6> H_numeric =
      numericalPoseJacobian(bearings, poses, 2);

  const double max_error =
      (H_analytic - H_numeric).cwiseAbs().maxCoeff();

  require(H_analytic.allFinite(), "analytical target Jacobian non-finite");
  require(H_numeric.allFinite(), "numerical target Jacobian non-finite");
  require(max_error < 1e-6, "target-pose Jacobian mismatch");

  std::cout << "PASS target-pose Jacobian: max_error="
            << max_error << "\n";
  std::cout << "Analytical:\n" << H_analytic << "\n";
  std::cout << "Numerical:\n" << H_numeric << "\n";
}

void testAllPoseJacobians() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  const auto poses = makeScene(0.30);
  const auto bearings = bearingsFor(p_FinG, poses);

  Eigen::Matrix<double, 2, 6> H_base_i;
  Eigen::Matrix<double, 2, 6> H_base_j;
  Eigen::Matrix<double, 2, 6> H_target;

  require(
      PoseOnlyGeometry::allPoseJacobians(
          bearings[0], bearings[1], bearings[2],
          poses[0], poses[1], poses[2],
          H_base_i, H_base_j, H_target),
      "full analytical Jacobian rejected");

  const Eigen::Matrix<double, 2, 6> H_numeric_i =
      numericalPoseJacobian(bearings, poses, 0);
  const Eigen::Matrix<double, 2, 6> H_numeric_j =
      numericalPoseJacobian(bearings, poses, 1);
  const Eigen::Matrix<double, 2, 6> H_numeric_l =
      numericalPoseJacobian(bearings, poses, 2);

  const double error_i =
      (H_base_i - H_numeric_i).cwiseAbs().maxCoeff();
  const double error_j =
      (H_base_j - H_numeric_j).cwiseAbs().maxCoeff();
  const double error_l =
      (H_target - H_numeric_l).cwiseAbs().maxCoeff();
  const double max_error = std::max(error_i, std::max(error_j, error_l));

  require(H_base_i.allFinite(), "base-i Jacobian non-finite");
  require(H_base_j.allFinite(), "base-j Jacobian non-finite");
  require(H_target.allFinite(), "target Jacobian non-finite");
  require(max_error < 1e-6, "full pose Jacobian mismatch");

  Eigen::Matrix<double, 2, 18> H_full;
  H_full << H_base_i, H_base_j, H_target;

  std::cout << "PASS all-pose Jacobian: base_i_error="
            << error_i << " base_j_error=" << error_j
            << " target_error=" << error_l << "\n";
  std::cout << "Full analytical 2x18 Jacobian:\n"
            << H_full << "\n";
}

void testRandomizedPoseJacobians() {
  std::mt19937 generator(7);
  std::uniform_real_distribution<double> angle(-0.08, 0.08);
  std::uniform_real_distribution<double> baseline_distribution(0.15, 0.65);
  std::uniform_real_distribution<double> lateral(-0.15, 0.15);
  std::uniform_real_distribution<double> feature_xy(-1.0, 1.0);
  std::uniform_real_distribution<double> feature_z(4.0, 12.0);

  constexpr int kTrials = 30;
  double worst_error = 0.0;

  for (int trial = 0; trial < kTrials; ++trial) {
    const double baseline = baseline_distribution(generator);
    std::vector<POCameraPose> poses(3);

    for (int index = 0; index < 3; ++index) {
      poses[index].R_GtoC =
          euler(angle(generator), angle(generator), angle(generator));
      poses[index].p_CinG <<
          static_cast<double>(index) * baseline,
          lateral(generator),
          lateral(generator) * 0.25;
    }

    const Eigen::Vector3d p_FinG(
        feature_xy(generator),
        feature_xy(generator),
        feature_z(generator));
    const auto bearings = bearingsFor(p_FinG, poses);

    Eigen::Matrix<double, 2, 6> H_base_i;
    Eigen::Matrix<double, 2, 6> H_base_j;
    Eigen::Matrix<double, 2, 6> H_target;

    require(
        PoseOnlyGeometry::allPoseJacobians(
            bearings[0], bearings[1], bearings[2],
            poses[0], poses[1], poses[2],
            H_base_i, H_base_j, H_target,
            nullptr, 1e-10, 1e-10, 1e-10),
        "random analytical Jacobian rejected");

    const Eigen::Matrix<double, 2, 6> H_numeric_i =
        numericalPoseJacobian(bearings, poses, 0);
    const Eigen::Matrix<double, 2, 6> H_numeric_j =
        numericalPoseJacobian(bearings, poses, 1);
    const Eigen::Matrix<double, 2, 6> H_numeric_l =
        numericalPoseJacobian(bearings, poses, 2);

    const double trial_error = std::max(
        (H_base_i - H_numeric_i).cwiseAbs().maxCoeff(),
        std::max(
            (H_base_j - H_numeric_j).cwiseAbs().maxCoeff(),
            (H_target - H_numeric_l).cwiseAbs().maxCoeff()));

    require(trial_error < 5e-6, "randomized pose Jacobian mismatch");
    worst_error = std::max(worst_error, trial_error);
  }

  std::cout << "PASS randomized all-pose Jacobians: trials="
            << kTrials << " worst_error=" << worst_error << "\n";
}

void testExactForwardModel() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  const auto poses = makeScene(0.30);
  const auto bearings = bearingsFor(p_FinG, poses);
  const double true_depth = measure(p_FinG, poses[0]).depth;

  Eigen::Vector2d residual;
  PODepthResult depth;

  require(
      PoseOnlyGeometry::normalizedResidual(
          bearings[0], bearings[1], bearings[2],
          poses[0], poses[1], poses[2],
          residual, &depth),
      "exact forward model rejected");

  require(depth.valid, "depth result invalid");
  requireNear(depth.depth, true_depth, 1e-10, "depth mismatch");
  require(residual.norm() < 1e-10, "non-zero exact residual");

  std::cout << "PASS exact forward model: depth_error="
            << std::abs(depth.depth - true_depth)
            << " residual=" << residual.norm() << "\n";
}

void testFarLandmark() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 50.0);
  const auto poses = makeScene(0.30);
  const auto bearings = bearingsFor(p_FinG, poses);

  Eigen::Vector2d residual;
  PODepthResult depth;

  require(
      PoseOnlyGeometry::normalizedResidual(
          bearings[0], bearings[1], bearings[2],
          poses[0], poses[1], poses[2],
          residual, &depth),
      "far landmark rejected");

  require(residual.norm() < 1e-10, "far-landmark residual too large");

  std::cout << "PASS far landmark: residual="
            << residual.norm()
            << " parallax=" << depth.parallax << "\n";
}

void testPureRotationRejected() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  auto poses = makeScene(0.30);

  for (auto &pose : poses) {
    pose.p_CinG.setZero();
  }

  const auto bearings = bearingsFor(p_FinG, poses);
  const PODepthResult depth =
      PoseOnlyGeometry::depthFromBasePair(
          bearings[0], bearings[1], poses[0], poses[1]);

  require(!depth.valid, "pure rotation must be rejected");

  std::cout << "PASS pure rotation rejected: "
            << depth.reason << "\n";
}

void testBasePairSwap() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  const auto poses = makeScene(0.30);
  const auto bearings = bearingsFor(p_FinG, poses);

  Eigen::Vector2d residual;
  PODepthResult depth;

  require(
      PoseOnlyGeometry::normalizedResidual(
          bearings[1], bearings[0], bearings[2],
          poses[1], poses[0], poses[2],
          residual, &depth),
      "swapped base pair rejected");

  require(residual.norm() < 1e-10, "swapped-pair residual too large");

  std::cout << "PASS base-pair swap: residual="
            << residual.norm() << "\n";
}

void testBaselineSweep() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);

  double previous_parallax = std::numeric_limits<double>::infinity();

  for (double baseline :
       {3e-1, 1e-1, 3e-2, 1e-2, 3e-3, 1e-3, 1e-4, 1e-6}) {
    const auto poses = makeScene(baseline);
    const auto bearings = bearingsFor(p_FinG, poses);
    const double true_depth = measure(p_FinG, poses[0]).depth;

    const PODepthResult depth =
        PoseOnlyGeometry::depthFromBasePair(
            bearings[0], bearings[1], poses[0], poses[1]);

    require(depth.valid, "baseline sweep unexpectedly rejected");
    require(depth.parallax < previous_parallax,
            "parallax should decrease with baseline");
    requireNear(depth.depth, true_depth, 1e-7,
                "baseline-sweep depth mismatch");

    previous_parallax = depth.parallax;

    std::cout << "SWEEP baseline=" << baseline
              << " parallax=" << depth.parallax
              << " depth_error="
              << std::abs(depth.depth - true_depth)
              << "\n";
  }

  std::cout << "PASS baseline sweep\n";
}

void testMaxParallaxSelection() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  const auto poses = makeScene(0.30);
  const auto bearings = bearingsFor(p_FinG, poses);

  const auto pair =
      PoseOnlyGeometry::selectMaxParallaxPair(bearings, poses);

  require(pair.first >= 0 && pair.second >= 0,
          "no base pair selected");
  require(pair.first != pair.second,
          "base pair indices must differ");

  std::cout << "PASS max-parallax selection: pair=("
            << pair.first << "," << pair.second << ")\n";
}

void testNonFiniteRejected() {
  const Eigen::Vector3d p_FinG(0.4, 0.15, 5.0);
  const auto poses = makeScene(0.30);
  auto bearings = bearingsFor(p_FinG, poses);
  bearings[0].x() = std::numeric_limits<double>::quiet_NaN();

  const PODepthResult depth =
      PoseOnlyGeometry::depthFromBasePair(
          bearings[0], bearings[1], poses[0], poses[1]);

  require(!depth.valid, "NaN input must be rejected");

  std::cout << "PASS non-finite input rejected\n";
}

} // namespace

int main() {
  try {
    testExactForwardModel();
    testTargetPoseJacobian();
    testAllPoseJacobians();
    testCameraToCloneJacobianBridge();
    testRandomizedPoseJacobians();
    testFarLandmark();
    testPureRotationRejected();
    testBasePairSwap();
    testBaselineSweep();
    testMaxParallaxSelection();
    testNonFiniteRejected();

    std::cout << "ALL C++ GEOMETRY TESTS PASSED\n";
    return EXIT_SUCCESS;

  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << "\n";
    return EXIT_FAILURE;
  }
}
