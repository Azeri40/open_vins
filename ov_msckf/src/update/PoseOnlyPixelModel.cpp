#include "PoseOnlyPixelModel.h"

#include "cam/CamBase.h"

namespace ov_msckf {

bool PoseOnlyPixelModel::evaluate(
    const std::shared_ptr<ov_core::CamBase> &camera,
    const Eigen::Vector2d &measured_pixel,
    const Eigen::Vector2d &predicted_normalized,
    const Eigen::MatrixXd &H_normalized,
    Eigen::Vector2d &residual_pixel,
    Eigen::MatrixXd &H_pixel,
    Eigen::Vector2d *predicted_pixel,
    Eigen::Matrix2d *J_pixel_normalized) {

  if (!camera || !measured_pixel.allFinite() ||
      !predicted_normalized.allFinite() ||
      H_normalized.rows() != 2 ||
      !H_normalized.allFinite()) {
    return false;
  }

  const Eigen::Vector2d z_hat_pixel =
      camera->distort_d(predicted_normalized);

  Eigen::MatrixXd dz_dzn;
  Eigen::MatrixXd dz_dzeta;
  camera->compute_distort_jacobian(
      predicted_normalized, dz_dzn, dz_dzeta);

  if (!z_hat_pixel.allFinite() ||
      dz_dzn.rows() != 2 || dz_dzn.cols() != 2 ||
      !dz_dzn.allFinite()) {
    return false;
  }

  residual_pixel = measured_pixel - z_hat_pixel;
  H_pixel = dz_dzn * H_normalized;

  if (!residual_pixel.allFinite() || !H_pixel.allFinite()) {
    return false;
  }

  if (predicted_pixel != nullptr) {
    *predicted_pixel = z_hat_pixel;
  }

  if (J_pixel_normalized != nullptr) {
    *J_pixel_normalized = dz_dzn;
  }

  return true;
}

} // namespace ov_msckf
