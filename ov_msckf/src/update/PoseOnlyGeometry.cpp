#include "PoseOnlyGeometry.h"

#include <cmath>
#include <limits>

namespace ov_msckf {

Eigen::Matrix3d PoseOnlyGeometry::skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d S;
  S << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
       -v.y(), v.x(), 0.0;
  return S;
}

POCameraPose PoseOnlyGeometry::cameraPoseFromImu(
    const POImuPose &imu_pose,
    const POCameraExtrinsics &extrinsics) {

  POCameraPose camera_pose;
  camera_pose.R_GtoC = extrinsics.R_ItoC * imu_pose.R_GtoI;
  camera_pose.p_CinG =
      imu_pose.p_IinG -
      camera_pose.R_GtoC.transpose() * extrinsics.p_IinC;
  return camera_pose;
}

bool PoseOnlyGeometry::cameraPoseErrorJacobian(
    const POImuPose &imu_pose,
    const POCameraExtrinsics &extrinsics,
    Eigen::Matrix<double, 6, 6> &J_camera_clone) {

  if (!imu_pose.R_GtoI.allFinite() ||
      !imu_pose.p_IinG.allFinite() ||
      !extrinsics.R_ItoC.allFinite() ||
      !extrinsics.p_IinC.allFinite()) {
    return false;
  }

  const POCameraPose camera_pose =
      cameraPoseFromImu(imu_pose, extrinsics);

  J_camera_clone.setZero();
  J_camera_clone.block<3, 3>(0, 0) = extrinsics.R_ItoC;
  J_camera_clone.block<3, 3>(3, 0) =
      camera_pose.R_GtoC.transpose() *
      skew(extrinsics.p_IinC) *
      extrinsics.R_ItoC;
  J_camera_clone.block<3, 3>(3, 3).setIdentity();

  return J_camera_clone.allFinite();
}

bool PoseOnlyGeometry::mapCameraJacobianToClone(
    const Eigen::Matrix<double, 2, 6> &H_camera,
    const POImuPose &imu_pose,
    const POCameraExtrinsics &extrinsics,
    Eigen::Matrix<double, 2, 6> &H_clone) {

  Eigen::Matrix<double, 6, 6> J_camera_clone;
  if (!H_camera.allFinite() ||
      !cameraPoseErrorJacobian(
          imu_pose, extrinsics, J_camera_clone)) {
    return false;
  }

  H_clone = H_camera * J_camera_clone;
  return H_clone.allFinite();
}

PODepthResult PoseOnlyGeometry::depthFromBasePair(
    const Eigen::Vector3d &x_i,
    const Eigen::Vector3d &x_j,
    const POCameraPose &pose_i,
    const POCameraPose &pose_j,
    double min_parallax,
    double min_baseline) {

  PODepthResult result;

  if (!x_i.allFinite() || !x_j.allFinite() ||
      !pose_i.R_GtoC.allFinite() || !pose_j.R_GtoC.allFinite() ||
      !pose_i.p_CinG.allFinite() || !pose_j.p_CinG.allFinite()) {
    result.reason = "non-finite input";
    return result;
  }

  result.baseline = (pose_i.p_CinG - pose_j.p_CinG).norm();
  if (!(result.baseline > min_baseline)) {
    result.reason = "baseline below threshold";
    return result;
  }

  const Eigen::Matrix3d R_CitoCj =
      pose_j.R_GtoC * pose_i.R_GtoC.transpose();
  const Eigen::Vector3d p_CiinCj =
      pose_j.R_GtoC * (pose_i.p_CinG - pose_j.p_CinG);

  const Eigen::Matrix3d Sxj = skew(x_j);
  const double numerator = (Sxj * p_CiinCj).norm();
  result.parallax = (Sxj * R_CitoCj * x_i).norm();

  if (!std::isfinite(numerator) || !std::isfinite(result.parallax)) {
    result.reason = "non-finite depth terms";
    return result;
  }

  if (!(result.parallax > min_parallax)) {
    result.reason = "parallax below threshold";
    return result;
  }

  result.depth = numerator / result.parallax;
  if (!std::isfinite(result.depth) || !(result.depth > 0.0)) {
    result.reason = "invalid depth";
    return result;
  }

  result.valid = true;
  return result;
}

bool PoseOnlyGeometry::predictNormalized(
    const Eigen::Vector3d &x_i,
    double depth_i,
    const POCameraPose &pose_i,
    const POCameraPose &pose_l,
    Eigen::Vector2d &z_hat,
    Eigen::Vector3d *p_FinCl,
    double min_target_z) {

  if (!x_i.allFinite() || !std::isfinite(depth_i) ||
      !(depth_i > 0.0) || !pose_i.R_GtoC.allFinite() ||
      !pose_l.R_GtoC.allFinite() || !pose_i.p_CinG.allFinite() ||
      !pose_l.p_CinG.allFinite()) {
    return false;
  }

  const Eigen::Vector3d p_feature_in_Cl =
      pose_l.R_GtoC *
      (pose_i.R_GtoC.transpose() * (depth_i * x_i) +
       pose_i.p_CinG - pose_l.p_CinG);

  if (p_FinCl != nullptr) {
    *p_FinCl = p_feature_in_Cl;
  }

  if (!p_feature_in_Cl.allFinite() ||
      !(p_feature_in_Cl.z() > min_target_z)) {
    return false;
  }

  z_hat << p_feature_in_Cl.x() / p_feature_in_Cl.z(),
           p_feature_in_Cl.y() / p_feature_in_Cl.z();

  return z_hat.allFinite();
}

bool PoseOnlyGeometry::normalizationJacobian(
    const Eigen::Vector3d &p_FinC,
    Eigen::Matrix<double, 2, 3> &J_pi,
    double min_target_z) {

  if (!p_FinC.allFinite() || !(p_FinC.z() > min_target_z)) {
    return false;
  }

  const double inv_z = 1.0 / p_FinC.z();
  const double inv_z_squared = inv_z * inv_z;

  J_pi << inv_z, 0.0, -p_FinC.x() * inv_z_squared,
          0.0, inv_z, -p_FinC.y() * inv_z_squared;

  return J_pi.allFinite();
}

bool PoseOnlyGeometry::targetPoseJacobian(
    const Eigen::Vector3d &x_i,
    double depth_i,
    const POCameraPose &pose_i,
    const POCameraPose &pose_l,
    Eigen::Matrix<double, 2, 6> &H_target,
    Eigen::Vector3d *p_FinCl,
    double min_target_z) {

  Eigen::Vector2d z_hat;
  Eigen::Vector3d p_feature_in_Cl;

  if (!predictNormalized(
          x_i, depth_i, pose_i, pose_l,
          z_hat, &p_feature_in_Cl, min_target_z)) {
    return false;
  }

  Eigen::Matrix<double, 2, 3> J_pi;
  if (!normalizationJacobian(p_feature_in_Cl, J_pi, min_target_z)) {
    return false;
  }

  // Residual convention: measured minus predicted.
  // Rotation perturbation: R' = (I - [dtheta]x) R.
  H_target.template block<2, 3>(0, 0) =
      -J_pi * skew(p_feature_in_Cl);
  H_target.template block<2, 3>(0, 3) =
      J_pi * pose_l.R_GtoC;

  if (p_FinCl != nullptr) {
    *p_FinCl = p_feature_in_Cl;
  }

  return H_target.allFinite();
}

bool PoseOnlyGeometry::depthJacobians(
    const Eigen::Vector3d &x_i,
    const Eigen::Vector3d &x_j,
    const POCameraPose &pose_i,
    const POCameraPose &pose_j,
    Eigen::Matrix<double, 1, 6> &J_depth_i,
    Eigen::Matrix<double, 1, 6> &J_depth_j,
    PODepthResult *depth_result,
    double min_parallax,
    double min_baseline) {

  const PODepthResult depth = depthFromBasePair(
      x_i, x_j, pose_i, pose_j, min_parallax, min_baseline);

  if (depth_result != nullptr) {
    *depth_result = depth;
  }

  if (!depth.valid) {
    return false;
  }

  const Eigen::Matrix3d R_CitoCj =
      pose_j.R_GtoC * pose_i.R_GtoC.transpose();
  const Eigen::Vector3d p_CiinCj =
      pose_j.R_GtoC * (pose_i.p_CinG - pose_j.p_CinG);
  const Eigen::Vector3d rotated_bearing = R_CitoCj * x_i;
  const Eigen::Matrix3d Sxj = skew(x_j);
  const Eigen::Vector3d a = Sxj * p_CiinCj;
  const Eigen::Vector3d b = Sxj * rotated_bearing;
  const double numerator = a.norm();
  const double denominator = b.norm();

  if (!(numerator > 0.0) || !(denominator > min_parallax) ||
      !std::isfinite(numerator) || !std::isfinite(denominator)) {
    return false;
  }

  const Eigen::Matrix<double, 1, 3> coefficient_a =
      a.transpose() / (numerator * denominator);
  const Eigen::Matrix<double, 1, 3> coefficient_b =
      -(numerator / (denominator * denominator * denominator)) *
      b.transpose();

  const Eigen::Matrix3d da_dtheta_i = Eigen::Matrix3d::Zero();
  const Eigen::Matrix3d da_dposition_i = Sxj * pose_j.R_GtoC;
  const Eigen::Matrix3d db_dtheta_i =
      -Sxj * R_CitoCj * skew(x_i);
  const Eigen::Matrix3d db_dposition_i = Eigen::Matrix3d::Zero();

  const Eigen::Matrix3d da_dtheta_j = Sxj * skew(p_CiinCj);
  const Eigen::Matrix3d da_dposition_j = -Sxj * pose_j.R_GtoC;
  const Eigen::Matrix3d db_dtheta_j = Sxj * skew(rotated_bearing);
  const Eigen::Matrix3d db_dposition_j = Eigen::Matrix3d::Zero();

  J_depth_i.template block<1, 3>(0, 0) =
      coefficient_a * da_dtheta_i + coefficient_b * db_dtheta_i;
  J_depth_i.template block<1, 3>(0, 3) =
      coefficient_a * da_dposition_i +
      coefficient_b * db_dposition_i;

  J_depth_j.template block<1, 3>(0, 0) =
      coefficient_a * da_dtheta_j + coefficient_b * db_dtheta_j;
  J_depth_j.template block<1, 3>(0, 3) =
      coefficient_a * da_dposition_j +
      coefficient_b * db_dposition_j;

  return J_depth_i.allFinite() && J_depth_j.allFinite();
}

bool PoseOnlyGeometry::allPoseJacobians(
    const Eigen::Vector3d &x_i,
    const Eigen::Vector3d &x_j,
    const Eigen::Vector3d &x_l,
    const POCameraPose &pose_i,
    const POCameraPose &pose_j,
    const POCameraPose &pose_l,
    Eigen::Matrix<double, 2, 6> &H_base_i,
    Eigen::Matrix<double, 2, 6> &H_base_j,
    Eigen::Matrix<double, 2, 6> &H_target,
    PODepthResult *depth_result,
    double min_parallax,
    double min_baseline,
    double min_target_z) {

  if (!x_l.allFinite()) {
    return false;
  }

  Eigen::Matrix<double, 1, 6> J_depth_i;
  Eigen::Matrix<double, 1, 6> J_depth_j;
  PODepthResult depth;

  if (!depthJacobians(
          x_i, x_j, pose_i, pose_j,
          J_depth_i, J_depth_j, &depth,
          min_parallax, min_baseline)) {
    return false;
  }

  if (depth_result != nullptr) {
    *depth_result = depth;
  }

  Eigen::Vector3d p_feature_in_Cl;
  if (!targetPoseJacobian(
          x_i, depth.depth, pose_i, pose_l,
          H_target, &p_feature_in_Cl, min_target_z)) {
    return false;
  }

  Eigen::Matrix<double, 2, 3> J_pi;
  if (!normalizationJacobian(p_feature_in_Cl, J_pi, min_target_z)) {
    return false;
  }

  const Eigen::Vector3d bearing_in_global =
      pose_i.R_GtoC.transpose() * x_i;

  const Eigen::Matrix3d dq_dtheta_i =
      pose_l.R_GtoC *
      (-pose_i.R_GtoC.transpose() * skew(depth.depth * x_i) +
       bearing_in_global *
           J_depth_i.template block<1, 3>(0, 0));

  const Eigen::Matrix3d dq_dposition_i =
      pose_l.R_GtoC *
      (Eigen::Matrix3d::Identity() +
       bearing_in_global *
           J_depth_i.template block<1, 3>(0, 3));

  const Eigen::Matrix3d dq_dtheta_j =
      pose_l.R_GtoC *
      (bearing_in_global *
       J_depth_j.template block<1, 3>(0, 0));

  const Eigen::Matrix3d dq_dposition_j =
      pose_l.R_GtoC *
      (bearing_in_global *
       J_depth_j.template block<1, 3>(0, 3));

  H_base_i.template block<2, 3>(0, 0) = -J_pi * dq_dtheta_i;
  H_base_i.template block<2, 3>(0, 3) = -J_pi * dq_dposition_i;
  H_base_j.template block<2, 3>(0, 0) = -J_pi * dq_dtheta_j;
  H_base_j.template block<2, 3>(0, 3) = -J_pi * dq_dposition_j;

  return H_base_i.allFinite() && H_base_j.allFinite() &&
         H_target.allFinite();
}

bool PoseOnlyGeometry::normalizedResidual(
    const Eigen::Vector3d &x_i,
    const Eigen::Vector3d &x_j,
    const Eigen::Vector3d &x_l,
    const POCameraPose &pose_i,
    const POCameraPose &pose_j,
    const POCameraPose &pose_l,
    Eigen::Vector2d &residual,
    PODepthResult *depth_result,
    double min_parallax,
    double min_baseline,
    double min_target_z) {

  const PODepthResult depth = depthFromBasePair(
      x_i, x_j, pose_i, pose_j, min_parallax, min_baseline);

  if (depth_result != nullptr) {
    *depth_result = depth;
  }

  if (!depth.valid || !x_l.allFinite()) {
    return false;
  }

  Eigen::Vector2d z_hat;
  if (!predictNormalized(
          x_i, depth.depth, pose_i, pose_l, z_hat, nullptr, min_target_z)) {
    return false;
  }

  residual = x_l.head<2>() - z_hat;
  return residual.allFinite();
}

std::pair<int, int> PoseOnlyGeometry::selectMaxParallaxPair(
    const std::vector<Eigen::Vector3d> &bearings,
    const std::vector<POCameraPose> &poses,
    double min_parallax,
    double min_baseline) {

  if (bearings.size() != poses.size() || bearings.size() < 2) {
    return {-1, -1};
  }

  double best_score = -std::numeric_limits<double>::infinity();
  std::pair<int, int> best_pair{-1, -1};

  for (std::size_t i = 0; i + 1 < bearings.size(); ++i) {
    for (std::size_t j = i + 1; j < bearings.size(); ++j) {
      const PODepthResult result = depthFromBasePair(
          bearings[i], bearings[j], poses[i], poses[j],
          min_parallax, min_baseline);

      if (result.valid && result.parallax > best_score) {
        best_score = result.parallax;
        best_pair = {
            static_cast<int>(i),
            static_cast<int>(j)};
      }
    }
  }

  return best_pair;
}

} // namespace ov_msckf
