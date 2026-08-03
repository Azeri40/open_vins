/*
 * OpenVINS Pose-Only geometry prototype.
 *
 * This module contains only the forward geometry used to validate the
 * pose-only construction. It does not perform gating, EKF updates,
 * feature deletion, or state modification.
 */

#pragma once

#include <Eigen/Dense>

#include <string>
#include <utility>
#include <vector>

namespace ov_msckf {

struct POCameraPose {
  Eigen::Matrix3d R_GtoC = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_CinG = Eigen::Vector3d::Zero();
};

struct POImuPose {
  Eigen::Matrix3d R_GtoI = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_IinG = Eigen::Vector3d::Zero();
};

struct POCameraExtrinsics {
  Eigen::Matrix3d R_ItoC = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p_IinC = Eigen::Vector3d::Zero();
};

struct PODepthResult {
  bool valid = false;
  double depth = 0.0;
  double parallax = 0.0;
  double baseline = 0.0;
  std::string reason;
};

class PoseOnlyGeometry {
public:
  static Eigen::Matrix3d skew(const Eigen::Vector3d &v);

  static POCameraPose cameraPoseFromImu(
      const POImuPose &imu_pose,
      const POCameraExtrinsics &extrinsics);

  static bool cameraPoseErrorJacobian(
      const POImuPose &imu_pose,
      const POCameraExtrinsics &extrinsics,
      Eigen::Matrix<double, 6, 6> &J_camera_clone);

  static bool mapCameraJacobianToClone(
      const Eigen::Matrix<double, 2, 6> &H_camera,
      const POImuPose &imu_pose,
      const POCameraExtrinsics &extrinsics,
      Eigen::Matrix<double, 2, 6> &H_clone);

  static PODepthResult depthFromBasePair(
      const Eigen::Vector3d &x_i,
      const Eigen::Vector3d &x_j,
      const POCameraPose &pose_i,
      const POCameraPose &pose_j,
      double min_parallax = 1e-12,
      double min_baseline = 1e-12);

  static bool predictNormalized(
      const Eigen::Vector3d &x_i,
      double depth_i,
      const POCameraPose &pose_i,
      const POCameraPose &pose_l,
      Eigen::Vector2d &z_hat,
      Eigen::Vector3d *p_FinCl = nullptr,
      double min_target_z = 1e-12);

  static bool normalizationJacobian(
      const Eigen::Vector3d &p_FinC,
      Eigen::Matrix<double, 2, 3> &J_pi,
      double min_target_z = 1e-12);

  static bool targetPoseJacobian(
      const Eigen::Vector3d &x_i,
      double depth_i,
      const POCameraPose &pose_i,
      const POCameraPose &pose_l,
      Eigen::Matrix<double, 2, 6> &H_target,
      Eigen::Vector3d *p_FinCl = nullptr,
      double min_target_z = 1e-12);

  static bool depthJacobians(
      const Eigen::Vector3d &x_i,
      const Eigen::Vector3d &x_j,
      const POCameraPose &pose_i,
      const POCameraPose &pose_j,
      Eigen::Matrix<double, 1, 6> &J_depth_i,
      Eigen::Matrix<double, 1, 6> &J_depth_j,
      PODepthResult *depth_result = nullptr,
      double min_parallax = 1e-12,
      double min_baseline = 1e-12);

  static bool allPoseJacobians(
      const Eigen::Vector3d &x_i,
      const Eigen::Vector3d &x_j,
      const Eigen::Vector3d &x_l,
      const POCameraPose &pose_i,
      const POCameraPose &pose_j,
      const POCameraPose &pose_l,
      Eigen::Matrix<double, 2, 6> &H_base_i,
      Eigen::Matrix<double, 2, 6> &H_base_j,
      Eigen::Matrix<double, 2, 6> &H_target,
      PODepthResult *depth_result = nullptr,
      double min_parallax = 1e-12,
      double min_baseline = 1e-12,
      double min_target_z = 1e-12);

  static bool normalizedResidual(
      const Eigen::Vector3d &x_i,
      const Eigen::Vector3d &x_j,
      const Eigen::Vector3d &x_l,
      const POCameraPose &pose_i,
      const POCameraPose &pose_j,
      const POCameraPose &pose_l,
      Eigen::Vector2d &residual,
      PODepthResult *depth_result = nullptr,
      double min_parallax = 1e-12,
      double min_baseline = 1e-12,
      double min_target_z = 1e-12);

  static std::pair<int, int> selectMaxParallaxPair(
      const std::vector<Eigen::Vector3d> &bearings,
      const std::vector<POCameraPose> &poses,
      double min_parallax = 1e-12,
      double min_baseline = 1e-12);
};

} // namespace ov_msckf
