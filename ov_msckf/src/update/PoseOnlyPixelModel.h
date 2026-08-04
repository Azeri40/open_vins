/*
 * OpenVINS pose-only pixel measurement bridge.
 *
 * This module converts a validated normalized-plane pose-only residual and
 * Jacobian into the distorted pixel domain used by OpenVINS.
 */

#pragma once

#include <Eigen/Dense>

#include <memory>

namespace ov_core {
class CamBase;
}

namespace ov_msckf {

class PoseOnlyPixelModel {
public:
  /**
   * @brief Convert a normalized prediction/Jacobian into pixel units.
   *
   * Residual convention:
   *   residual_pixel = measured_pixel - predicted_pixel
   *
   * The supplied H_normalized must already be the derivative of the
   * normalized residual (measured minus predicted) with respect to the
   * selected state variables. Therefore:
   *
   *   H_pixel = (d pixel / d normalized) * H_normalized
   */
  static bool evaluate(
      const std::shared_ptr<ov_core::CamBase> &camera,
      const Eigen::Vector2d &measured_pixel,
      const Eigen::Vector2d &predicted_normalized,
      const Eigen::MatrixXd &H_normalized,
      Eigen::Vector2d &residual_pixel,
      Eigen::MatrixXd &H_pixel,
      Eigen::Vector2d *predicted_pixel = nullptr,
      Eigen::Matrix2d *J_pixel_normalized = nullptr);
};

} // namespace ov_msckf
