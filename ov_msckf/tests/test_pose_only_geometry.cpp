#include "update/PoseOnlyGeometry.h"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using ov_msckf::POCameraPose;
using ov_msckf::PODepthResult;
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

Eigen::Matrix<double, 2, 6> numericalTargetPoseJacobian(
    const std::vector<Eigen::Vector3d> &bearings,
    const std::vector<POCameraPose> &poses,
    double epsilon = 1e-7) {

  Eigen::Matrix<double, 2, 6> H_numeric;

  for (int column = 0; column < 6; ++column) {
    Eigen::Vector2d residual_plus;
    Eigen::Vector2d residual_minus;

    for (int sign : {1, -1}) {
      auto perturbed = poses;
      POCameraPose &target = perturbed[2];

      if (column < 3) {
        Eigen::Vector3d delta = Eigen::Vector3d::Zero();
        delta(column) = static_cast<double>(sign) * epsilon;
        target.R_GtoC =
            (Eigen::Matrix3d::Identity() - PoseOnlyGeometry::skew(delta)) *
            target.R_GtoC;
      } else {
        Eigen::Vector3d delta = Eigen::Vector3d::Zero();
        delta(column - 3) = static_cast<double>(sign) * epsilon;
        target.p_CinG += delta;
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
      numericalTargetPoseJacobian(bearings, poses);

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
