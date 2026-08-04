#include "PoseOnlyNumericalSafety.h"

#include <Eigen/Dense>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

using ov_msckf::PONumericalSafetyReason;
using ov_msckf::PoseOnlyNumericalSafety;

namespace {

void require(bool condition, const std::string &message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

} // namespace

int main() {
  try {
    ov_msckf::PONumericalSafetyLimits limits;

    require(
        PoseOnlyNumericalSafety::validLimits(limits),
        "default limits are invalid");

    require(
        PoseOnlyNumericalSafety::checkBaseDepth(
            100.0, limits).valid,
        "normal depth was rejected");

    require(
        PoseOnlyNumericalSafety::checkBaseDepth(
            2e6, limits).reason ==
            PONumericalSafetyReason::BaseDepthMagnitude,
        "oversized base depth was not rejected");

    Eigen::Vector3d target(1.0, 0.5, 1e-13);
    Eigen::Vector2d normalized(1e13, 5e12);

    require(
        PoseOnlyNumericalSafety::checkTargetPrediction(
            target, normalized, 1e-12, limits).reason ==
            PONumericalSafetyReason::TargetDepthBelowThreshold,
        "near projection plane was not rejected");

    target << 1.0, 0.5, 1.0;
    normalized << 2e4, 1.0;

    require(
        PoseOnlyNumericalSafety::checkTargetPrediction(
            target, normalized, 1e-12, limits).reason ==
            PONumericalSafetyReason::NormalizedPredictionMagnitude,
        "oversized normalized prediction was not rejected");

    Eigen::Vector2d residual(2e4, -2e4);

    require(
        PoseOnlyNumericalSafety::checkResidual(
            residual, limits).reason ==
            PONumericalSafetyReason::ResidualMagnitude,
        "oversized residual was not rejected");

    Eigen::Matrix<double, 2, 6> jacobian =
        Eigen::Matrix<double, 2, 6>::Zero();
    jacobian(0, 0) = 2e12;

    require(
        PoseOnlyNumericalSafety::checkJacobian(
            jacobian, limits).reason ==
            PONumericalSafetyReason::JacobianMagnitude,
        "oversized Jacobian was not rejected");

    residual << 0.5, -0.25;
    jacobian.setIdentity();

    require(
        PoseOnlyNumericalSafety::checkResidual(
            residual, limits).valid,
        "normal residual was rejected");

    require(
        PoseOnlyNumericalSafety::checkJacobian(
            jacobian, limits).valid,
        "normal Jacobian was rejected");

    std::cout
        << "PASS base-depth magnitude guard\n"
        << "PASS target projection-plane guard\n"
        << "PASS normalized prediction guard\n"
        << "PASS residual magnitude guard\n"
        << "PASS Jacobian magnitude guard\n"
        << "PASS normal measurement unchanged\n"
        << "ALL PO NUMERICAL SAFETY TESTS PASSED\n";

    return EXIT_SUCCESS;

  } catch (const std::exception &error) {
    std::cerr << "FAIL: " << error.what() << "\n";
    return EXIT_FAILURE;
  }
}
