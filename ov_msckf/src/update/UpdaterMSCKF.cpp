/*
 * OpenVINS: An Open Platform for Visual-Inertial Research
 * Copyright (C) 2018-2023 Patrick Geneva
 * Copyright (C) 2018-2023 Guoquan Huang
 * Copyright (C) 2018-2023 OpenVINS Contributors
 * Copyright (C) 2018-2019 Kevin Eckenhoff
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "UpdaterMSCKF.h"

#include "UpdaterHelper.h"

#include "feat/Feature.h"
#include "feat/FeatureInitializer.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/LandmarkRepresentation.h"
#include "utils/colors.h"
#include "utils/print.h"
#include "utils/quat_ops.h"

#include <boost/date_time/posix_time/posix_time.hpp>
#include <boost/math/distributions/chi_squared.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <utility>
#include <vector>

using namespace ov_core;
using namespace ov_type;
using namespace ov_msckf;

namespace {

int countFeatureMeasurements(const Feature &feature) {
  int count = 0;
  for (const auto &camera_entry : feature.timestamps) {
    count += static_cast<int>(camera_entry.second.size());
  }
  return count;
}

int countFeatureCameras(const Feature &feature) {
  int count = 0;
  for (const auto &camera_entry : feature.timestamps) {
    if (!camera_entry.second.empty()) {
      ++count;
    }
  }
  return count;
}

double firstFeatureTimestamp(const Feature &feature) {
  double value = std::numeric_limits<double>::infinity();
  for (const auto &camera_entry : feature.timestamps) {
    for (double timestamp : camera_entry.second) {
      value = std::min(value, timestamp);
    }
  }
  return std::isfinite(value)
      ? value
      : std::numeric_limits<double>::quiet_NaN();
}

double lastFeatureTimestamp(const Feature &feature) {
  double value = -std::numeric_limits<double>::infinity();
  for (const auto &camera_entry : feature.timestamps) {
    for (double timestamp : camera_entry.second) {
      value = std::max(value, timestamp);
    }
  }
  return std::isfinite(value)
      ? value
      : std::numeric_limits<double>::quiet_NaN();
}

std::uint64_t featureObservationSignature(const Feature &feature) {
  std::vector<std::pair<std::size_t, double>> observations;
  for (const auto &camera_entry : feature.timestamps) {
    for (double timestamp : camera_entry.second) {
      observations.emplace_back(camera_entry.first, timestamp);
    }
  }

  std::sort(
      observations.begin(),
      observations.end(),
      [](const auto &lhs, const auto &rhs) {
        if (lhs.first != rhs.first) {
          return lhs.first < rhs.first;
        }
        return lhs.second < rhs.second;
      });

  std::uint64_t hash = 1469598103934665603ULL;
  const std::uint64_t prime = 1099511628211ULL;

  for (const auto &observation : observations) {
    const std::uint64_t camera =
        static_cast<std::uint64_t>(observation.first);
    std::uint64_t timestamp_bits = 0;
    static_assert(
        sizeof(timestamp_bits) == sizeof(observation.second),
        "double and uint64_t size mismatch");
    std::memcpy(
        &timestamp_bits,
        &observation.second,
        sizeof(timestamp_bits));

    hash ^= camera;
    hash *= prime;
    hash ^= timestamp_bits;
    hash *= prime;
  }
  return hash;
}

double featureAnchorDepth(const Feature &feature) {
  return feature.p_FinA(2);
}

double residualRms(const Eigen::VectorXd &residual) {
  if (residual.rows() < 1 || !residual.allFinite()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return std::sqrt(
      residual.squaredNorm() /
      static_cast<double>(residual.rows()));
}

void printFeatureDecision(
    std::size_t update_id,
    double update_timestamp,
    const Feature &feature,
    const char *decision,
    const char *reason,
    double depth,
    double residual_rms,
    double chi2,
    int dof,
    double chi2_threshold) {

  const double chi2_per_dof =
      dof > 0
          ? chi2 / static_cast<double>(dof)
          : std::numeric_limits<double>::quiet_NaN();

  PRINT_ALL(
      "[MSCKF-QUALITY]: update=%llu timestamp=%.9f "
      "feature=%llu decision=%s reason=%s "
      "observations=%d cameras=%d first_ts=%.9f last_ts=%.9f "
      "signature=%llu depth=%.9e residual_rms=%.9e "
      "chi2=%.9e dof=%d chi2_per_dof=%.9e threshold=%.9e\n",
      static_cast<unsigned long long>(update_id),
      update_timestamp,
      static_cast<unsigned long long>(feature.featid),
      decision,
      reason,
      countFeatureMeasurements(feature),
      countFeatureCameras(feature),
      firstFeatureTimestamp(feature),
      lastFeatureTimestamp(feature),
      static_cast<unsigned long long>(
          featureObservationSignature(feature)),
      depth,
      residual_rms,
      chi2,
      dof,
      chi2_per_dof,
      chi2_threshold);
}

} // namespace

UpdaterMSCKF::UpdaterMSCKF(UpdaterOptions &options, ov_core::FeatureInitializerOptions &feat_init_options) : _options(options) {

  // Save our raw pixel noise squared
  _options.sigma_pix_sq = std::pow(_options.sigma_pix, 2);

  // Save our feature initializer
  initializer_feat = std::shared_ptr<ov_core::FeatureInitializer>(new ov_core::FeatureInitializer(feat_init_options));

  // Initialize the chi squared test table with confidence level 0.95
  // https://github.com/KumarRobotics/msckf_vio/blob/050c50defa5a7fd9a04c1eed5687b405f02919b5/src/msckf_vio.cpp#L215-L221
  for (int i = 1; i < 500; i++) {
    boost::math::chi_squared chi_squared_dist(i);
    chi_squared_table[i] = boost::math::quantile(chi_squared_dist, 0.95);
  }
}

void UpdaterMSCKF::update(std::shared_ptr<State> state, std::vector<std::shared_ptr<Feature>> &feature_vec) {

  // Return if no features
  if (feature_vec.empty())
    return;

  // Start timing
  boost::posix_time::ptime rT0, rT1, rT2, rT3, rT4, rT5;
  rT0 = boost::posix_time::microsec_clock::local_time();

  const std::size_t diagnostic_update_id =
      ++diagnostic_update_counter;
  const double diagnostic_timestamp = state->_timestamp;
  const std::size_t diagnostic_input = feature_vec.size();
  std::size_t diagnostic_too_short = 0;
  std::size_t diagnostic_triangulation_fail = 0;
  std::size_t diagnostic_refinement_fail = 0;
  std::size_t diagnostic_chi2_reject = 0;
  std::size_t diagnostic_accepted = 0;

  const auto printSummary =
      [&](const char *stage,
          std::size_t raw_rows,
          std::size_t compressed_rows,
          bool ekf_update) {
        const std::size_t terminal_total =
            diagnostic_too_short +
            diagnostic_triangulation_fail +
            diagnostic_refinement_fail +
            diagnostic_chi2_reject +
            diagnostic_accepted;
        const long long accounting_delta =
            static_cast<long long>(diagnostic_input) -
            static_cast<long long>(terminal_total);

        PRINT_ALL(
            "[MSCKF-DIAG]: update=%llu timestamp=%.9f stage=%s "
            "input=%d too_short=%d triangulation_fail=%d "
            "refinement_fail=%d chi2_reject=%d accepted=%d "
            "raw_rows=%d compressed_rows=%d accounting_delta=%lld "
            "accounting_ok=%d ekf=%d\n",
            static_cast<unsigned long long>(diagnostic_update_id),
            diagnostic_timestamp,
            stage,
            static_cast<int>(diagnostic_input),
            static_cast<int>(diagnostic_too_short),
            static_cast<int>(diagnostic_triangulation_fail),
            static_cast<int>(diagnostic_refinement_fail),
            static_cast<int>(diagnostic_chi2_reject),
            static_cast<int>(diagnostic_accepted),
            static_cast<int>(raw_rows),
            static_cast<int>(compressed_rows),
            accounting_delta,
            static_cast<int>(accounting_delta == 0),
            static_cast<int>(ekf_update));
      };

  // 0. Get all timestamps our clones are at (and thus valid measurement times)
  std::vector<double> clonetimes;
  for (const auto &clone_imu : state->_clones_IMU) {
    clonetimes.emplace_back(clone_imu.first);
  }

  // 1. Clean all feature measurements and make sure they all have valid clone times
  auto it0 = feature_vec.begin();
  while (it0 != feature_vec.end()) {

    // Clean the feature
    (*it0)->clean_old_measurements(clonetimes);

    // Count how many measurements
    int ct_meas = 0;
    for (const auto &pair : (*it0)->timestamps) {
      ct_meas += (*it0)->timestamps[pair.first].size();
    }

    // Remove if we don't have enough
    if (ct_meas < 2) {
      printFeatureDecision(
          diagnostic_update_id,
          diagnostic_timestamp,
          *(*it0),
          "too_short",
          "fewer_than_two_measurements",
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          0,
          std::numeric_limits<double>::quiet_NaN());
      ++diagnostic_too_short;
      (*it0)->to_delete = true;
      it0 = feature_vec.erase(it0);
    } else {
      it0++;
    }
  }
  rT1 = boost::posix_time::microsec_clock::local_time();

  // 2. Create vector of cloned *CAMERA* poses at each of our clone timesteps
  std::unordered_map<size_t, std::unordered_map<double, FeatureInitializer::ClonePose>> clones_cam;
  for (const auto &clone_calib : state->_calib_IMUtoCAM) {

    // For this camera, create the vector of camera poses
    std::unordered_map<double, FeatureInitializer::ClonePose> clones_cami;
    for (const auto &clone_imu : state->_clones_IMU) {

      // Get current camera pose
      Eigen::Matrix<double, 3, 3> R_GtoCi = clone_calib.second->Rot() * clone_imu.second->Rot();
      Eigen::Matrix<double, 3, 1> p_CioinG = clone_imu.second->pos() - R_GtoCi.transpose() * clone_calib.second->pos();

      // Append to our map
      clones_cami.insert({clone_imu.first, FeatureInitializer::ClonePose(R_GtoCi, p_CioinG)});
    }

    // Append to our map
    clones_cam.insert({clone_calib.first, clones_cami});
  }

  // 3. Try to triangulate all MSCKF or new SLAM features that have measurements
  auto it1 = feature_vec.begin();
  while (it1 != feature_vec.end()) {

    // Triangulate the feature and remove if it fails
    bool success_tri = true;
    if (initializer_feat->config().triangulate_1d) {
      success_tri = initializer_feat->single_triangulation_1d(*it1, clones_cam);
    } else {
      success_tri = initializer_feat->single_triangulation(*it1, clones_cam);
    }
    const FeatureInitializerFailureReason triangulation_reason =
        initializer_feat->last_failure_reason();

    // Gauss-newton refine the feature. This remains in its original
    // location to ensure the instrumentation does not alter behavior.
    bool success_refine = true;
    if (initializer_feat->config().refine_features) {
      success_refine = initializer_feat->single_gaussnewton(*it1, clones_cam);
    }
    const FeatureInitializerFailureReason refinement_reason =
        initializer_feat->last_failure_reason();

    // Remove the feature if not a success
    if (!success_tri || !success_refine) {
      const bool triangulation_failed = !success_tri;
      const char *decision = triangulation_failed
          ? "triangulation_fail"
          : "refinement_fail";
      const FeatureInitializerFailureReason failure_reason =
          triangulation_failed
              ? triangulation_reason
              : refinement_reason;

      printFeatureDecision(
          diagnostic_update_id,
          diagnostic_timestamp,
          *(*it1),
          decision,
          featureInitializerFailureReasonToken(failure_reason),
          success_tri
              ? featureAnchorDepth(*(*it1))
              : std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          0,
          std::numeric_limits<double>::quiet_NaN());

      if (triangulation_failed) {
        ++diagnostic_triangulation_fail;
      } else {
        ++diagnostic_refinement_fail;
      }

      (*it1)->to_delete = true;
      it1 = feature_vec.erase(it1);
      continue;
    }
    it1++;
  }
  rT2 = boost::posix_time::microsec_clock::local_time();

  // Calculate the max possible measurement size
  size_t max_meas_size = 0;
  for (size_t i = 0; i < feature_vec.size(); i++) {
    for (const auto &pair : feature_vec.at(i)->timestamps) {
      max_meas_size += 2 * feature_vec.at(i)->timestamps[pair.first].size();
    }
  }

  // Calculate max possible state size (i.e. the size of our covariance)
  // NOTE: that when we have the single inverse depth representations, those are only 1dof in size
  size_t max_hx_size = state->max_covariance_size();
  for (auto &landmark : state->_features_SLAM) {
    max_hx_size -= landmark.second->size();
  }

  // Large Jacobian and residual of *all* features for this update
  Eigen::VectorXd res_big = Eigen::VectorXd::Zero(max_meas_size);
  Eigen::MatrixXd Hx_big = Eigen::MatrixXd::Zero(max_meas_size, max_hx_size);
  std::unordered_map<std::shared_ptr<Type>, size_t> Hx_mapping;
  std::vector<std::shared_ptr<Type>> Hx_order_big;
  size_t ct_jacob = 0;
  size_t ct_meas = 0;

  // 4. Compute linear system for each feature, nullspace project, and reject
  auto it2 = feature_vec.begin();
  while (it2 != feature_vec.end()) {

    // Convert our feature into our current format
    UpdaterHelper::UpdaterHelperFeature feat;
    feat.featid = (*it2)->featid;
    feat.uvs = (*it2)->uvs;
    feat.uvs_norm = (*it2)->uvs_norm;
    feat.timestamps = (*it2)->timestamps;

    // If we are using single inverse depth, then it is equivalent to using the msckf inverse depth
    feat.feat_representation = state->_options.feat_rep_msckf;
    if (state->_options.feat_rep_msckf == LandmarkRepresentation::Representation::ANCHORED_INVERSE_DEPTH_SINGLE) {
      feat.feat_representation = LandmarkRepresentation::Representation::ANCHORED_MSCKF_INVERSE_DEPTH;
    }

    // Save the position and its fej value
    if (LandmarkRepresentation::is_relative_representation(feat.feat_representation)) {
      feat.anchor_cam_id = (*it2)->anchor_cam_id;
      feat.anchor_clone_timestamp = (*it2)->anchor_clone_timestamp;
      feat.p_FinA = (*it2)->p_FinA;
      feat.p_FinA_fej = (*it2)->p_FinA;
    } else {
      feat.p_FinG = (*it2)->p_FinG;
      feat.p_FinG_fej = (*it2)->p_FinG;
    }

    // Our return values (feature jacobian, state jacobian, residual, and order of state jacobian)
    Eigen::MatrixXd H_f;
    Eigen::MatrixXd H_x;
    Eigen::VectorXd res;
    std::vector<std::shared_ptr<Type>> Hx_order;

    // Get the Jacobian for this feature
    UpdaterHelper::get_feature_jacobian_full(state, feat, H_f, H_x, res, Hx_order);

    // Nullspace project
    UpdaterHelper::nullspace_project_inplace(H_f, H_x, res);

    /// Chi2 distance check
    Eigen::MatrixXd P_marg = StateHelper::get_marginal_covariance(state, Hx_order);
    Eigen::MatrixXd S = H_x * P_marg * H_x.transpose();
    S.diagonal() += _options.sigma_pix_sq * Eigen::VectorXd::Ones(S.rows());
    double chi2 = res.dot(S.llt().solve(res));

    // Get our threshold (we precompute up to 500 but handle the case that it is more)
    double chi2_check;
    if (res.rows() < 500) {
      chi2_check = chi_squared_table[res.rows()];
    } else {
      boost::math::chi_squared chi_squared_dist(res.rows());
      chi2_check = boost::math::quantile(chi_squared_dist, 0.95);
      PRINT_WARNING(YELLOW "chi2_check over the residual limit - %d\n" RESET, (int)res.rows());
    }

    const double diagnostic_residual_rms = residualRms(res);
    const double diagnostic_depth = featureAnchorDepth(*(*it2));
    const double diagnostic_threshold =
        _options.chi2_multipler * chi2_check;

    // Check if we should delete or not
    if (chi2 > diagnostic_threshold) {
      printFeatureDecision(
          diagnostic_update_id,
          diagnostic_timestamp,
          *(*it2),
          "chi2_reject",
          "chi2_gate",
          diagnostic_depth,
          diagnostic_residual_rms,
          chi2,
          static_cast<int>(res.rows()),
          diagnostic_threshold);
      ++diagnostic_chi2_reject;
      (*it2)->to_delete = true;
      it2 = feature_vec.erase(it2);
      // PRINT_DEBUG("featid = %d\n", feat.featid);
      // PRINT_DEBUG("chi2 = %f > %f\n", chi2, _options.chi2_multipler*chi2_check);
      // std::stringstream ss;
      // ss << "res = " << std::endl << res.transpose() << std::endl;
      // PRINT_DEBUG(ss.str().c_str());
      continue;
    }

    printFeatureDecision(
        diagnostic_update_id,
        diagnostic_timestamp,
        *(*it2),
        "accepted",
        "passed_chi2",
        diagnostic_depth,
        diagnostic_residual_rms,
        chi2,
        static_cast<int>(res.rows()),
        diagnostic_threshold);
    ++diagnostic_accepted;

    // We are good!!! Append to our large H vector
    size_t ct_hx = 0;
    for (const auto &var : Hx_order) {

      // Ensure that this variable is in our Jacobian
      if (Hx_mapping.find(var) == Hx_mapping.end()) {
        Hx_mapping.insert({var, ct_jacob});
        Hx_order_big.push_back(var);
        ct_jacob += var->size();
      }

      // Append to our large Jacobian
      Hx_big.block(ct_meas, Hx_mapping[var], H_x.rows(), var->size()) = H_x.block(0, ct_hx, H_x.rows(), var->size());
      ct_hx += var->size();
    }

    // Append our residual and move forward
    res_big.block(ct_meas, 0, res.rows(), 1) = res;
    ct_meas += res.rows();
    it2++;
  }
  rT3 = boost::posix_time::microsec_clock::local_time();

  // We have appended all features to our Hx_big, res_big
  // Delete it so we do not reuse information
  for (size_t f = 0; f < feature_vec.size(); f++) {
    feature_vec[f]->to_delete = true;
  }

  // Return if we don't have anything and resize our matrices
  if (ct_meas < 1) {
    printSummary("no_accepted_rows", 0, 0, false);
    return;
  }
  assert(ct_meas <= max_meas_size);
  assert(ct_jacob <= max_hx_size);
  res_big.conservativeResize(ct_meas, 1);
  Hx_big.conservativeResize(ct_meas, ct_jacob);

  const std::size_t diagnostic_raw_rows =
      static_cast<std::size_t>(Hx_big.rows());

  // 5. Perform measurement compression
  UpdaterHelper::measurement_compress_inplace(Hx_big, res_big);
  if (Hx_big.rows() < 1) {
    printSummary(
        "compressed_empty",
        diagnostic_raw_rows,
        0,
        false);
    return;
  }
  rT4 = boost::posix_time::microsec_clock::local_time();

  // Our noise is isotropic, so make it here after our compression
  Eigen::MatrixXd R_big = _options.sigma_pix_sq * Eigen::MatrixXd::Identity(res_big.rows(), res_big.rows());

  // 6. With all good features update the state
  StateHelper::EKFUpdate(state, Hx_order_big, Hx_big, res_big, R_big);
  rT5 = boost::posix_time::microsec_clock::local_time();

  printSummary(
      "ekf_update",
      diagnostic_raw_rows,
      static_cast<std::size_t>(Hx_big.rows()),
      true);

  // Debug print timing information
  PRINT_ALL("[MSCKF-UP]: %.4f seconds to clean\n", (rT1 - rT0).total_microseconds() * 1e-6);
  PRINT_ALL("[MSCKF-UP]: %.4f seconds to triangulate\n", (rT2 - rT1).total_microseconds() * 1e-6);
  PRINT_ALL("[MSCKF-UP]: %.4f seconds create system (%d features)\n", (rT3 - rT2).total_microseconds() * 1e-6, (int)feature_vec.size());
  PRINT_ALL("[MSCKF-UP]: %.4f seconds compress system\n", (rT4 - rT3).total_microseconds() * 1e-6);
  PRINT_ALL("[MSCKF-UP]: %.4f seconds update state (%d size)\n", (rT5 - rT4).total_microseconds() * 1e-6, (int)res_big.rows());
  PRINT_ALL("[MSCKF-UP]: %.4f seconds total\n", (rT5 - rT1).total_microseconds() * 1e-6);
}
