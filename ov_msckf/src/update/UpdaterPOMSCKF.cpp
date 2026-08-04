#include "UpdaterPOMSCKF.h"

#include "PoseOnlyFeatureBridge.h"
#include "UpdaterHelper.h"

#include "feat/Feature.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/Type.h"
#include "utils/colors.h"
#include "utils/print.h"

#include <boost/math/distributions/chi_squared.hpp>

#include <Eigen/Cholesky>

#include <algorithm>
#include <cassert>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ov_msckf {
namespace {

std::size_t countMeasurements(
    const ov_core::Feature &feature) {

  std::size_t count = 0;
  for (const auto &entry : feature.timestamps) {
    count += entry.second.size();
  }
  return count;
}

std::size_t countMeasurementCameras(
    const ov_core::Feature &feature) {

  std::size_t count = 0;
  for (const auto &entry : feature.timestamps) {
    if (!entry.second.empty()) {
      ++count;
    }
  }
  return count;
}

double firstMeasurementTimestamp(
    const ov_core::Feature &feature) {

  double value =
      std::numeric_limits<double>::infinity();

  for (const auto &entry : feature.timestamps) {
    for (double timestamp : entry.second) {
      value = std::min(value, timestamp);
    }
  }

  return std::isfinite(value)
      ? value
      : std::numeric_limits<double>::quiet_NaN();
}

double lastMeasurementTimestamp(
    const ov_core::Feature &feature) {

  double value =
      -std::numeric_limits<double>::infinity();

  for (const auto &entry : feature.timestamps) {
    for (double timestamp : entry.second) {
      value = std::max(value, timestamp);
    }
  }

  return std::isfinite(value)
      ? value
      : std::numeric_limits<double>::quiet_NaN();
}

std::uint64_t featureObservationSignature(
    const ov_core::Feature &feature) {

  std::vector<std::pair<std::size_t, double>>
      observations;

  for (const auto &entry : feature.timestamps) {
    for (double timestamp : entry.second) {
      observations.emplace_back(
          entry.first,
          timestamp);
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
        static_cast<std::uint64_t>(
            observation.first);

    std::uint64_t timestamp_bits = 0;
    static_assert(
        sizeof(timestamp_bits) ==
            sizeof(observation.second),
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

bool finitePositive(double value) {
  return std::isfinite(value) && value > 0.0;
}

// PO_QUALITY_DIAGNOSTICS_V1
void countNumericalReason(
    PONumericalSafetyReason reason,
    UpdaterPOMSCKFStats &stats) {
  ++stats.features_numerical_rejected;

  switch (reason) {
    case PONumericalSafetyReason::BaseDepthMagnitude:
      ++stats.numerical_base_depth_rejected;
      break;

    case PONumericalSafetyReason::TargetPointNonfinite:
    case PONumericalSafetyReason::TargetDepthBelowThreshold:
    case PONumericalSafetyReason::NormalizedPredictionNonfinite:
    case PONumericalSafetyReason::NormalizedPredictionMagnitude:
      ++stats.numerical_target_projection_rejected;
      break;

    case PONumericalSafetyReason::ResidualNonfinite:
    case PONumericalSafetyReason::ResidualMagnitude:
      ++stats.numerical_residual_rejected;
      break;

    case PONumericalSafetyReason::JacobianNonfinite:
    case PONumericalSafetyReason::JacobianMagnitude:
      ++stats.numerical_jacobian_rejected;
      break;

    case PONumericalSafetyReason::None:
      break;
  }
}

std::string qualityToken(std::string value) {
  for (char &character : value) {
    const unsigned char byte =
        static_cast<unsigned char>(character);
    if (std::isspace(byte) || character == '=') {
      character = '_';
    }
  }
  return value.empty() ? std::string("none") : value;
}

} // namespace

UpdaterPOMSCKF::UpdaterPOMSCKF(
    const UpdaterOptions &options,
    const PoseOnlyFeatureBuilderOptions &builder_options)
    : _options(options),
      _builder_options(builder_options) {

  _options.sigma_pix_sq =
      _options.sigma_pix * _options.sigma_pix;

  for (int dof = 1; dof < 500; ++dof) {
    boost::math::chi_squared distribution(dof);
    _chi_squared_table[dof] =
        boost::math::quantile(distribution, 0.95);
  }
}

double UpdaterPOMSCKF::chiSquaredThreshold(
    int degrees_of_freedom) const {

  if (degrees_of_freedom < 1) {
    return std::numeric_limits<double>::quiet_NaN();
  }

  const auto cached =
      _chi_squared_table.find(degrees_of_freedom);

  if (cached != _chi_squared_table.end()) {
    return cached->second;
  }

  boost::math::chi_squared distribution(
      degrees_of_freedom);
  return boost::math::quantile(distribution, 0.95);
}

bool UpdaterPOMSCKF::update(
    const std::shared_ptr<State> &state,
    std::vector<std::shared_ptr<ov_core::Feature>> &feature_vec) {

  _last_stats = UpdaterPOMSCKFStats{};
  _last_stats.features_input = feature_vec.size();

  // PO_FUNCTIONAL_DIAGNOSTICS_V1
  const auto emit_stats = [&](const char *stage) {
    PRINT_ALL(
        "[PO-MSCKF]: stage=%s input=%d remaining=%d clean=%d "
        "too_short=%d build_reject=%d numerical_reject=%d "
        "num_base_depth=%d num_target_projection=%d "
        "num_residual=%d num_jacobian=%d "
        "chi2_reject=%d accepted=%d rows=%d->%d cols=%d ekf=%d\n",
        stage,
        static_cast<int>(_last_stats.features_input),
        static_cast<int>(feature_vec.size()),
        static_cast<int>(_last_stats.features_after_cleaning),
        static_cast<int>(_last_stats.features_too_short),
        static_cast<int>(_last_stats.features_build_rejected),
        static_cast<int>(_last_stats.features_numerical_rejected),
        static_cast<int>(_last_stats.numerical_base_depth_rejected),
        static_cast<int>(_last_stats.numerical_target_projection_rejected),
        static_cast<int>(_last_stats.numerical_residual_rejected),
        static_cast<int>(_last_stats.numerical_jacobian_rejected),
        static_cast<int>(_last_stats.features_chi2_rejected),
        static_cast<int>(_last_stats.features_accepted),
        static_cast<int>(_last_stats.raw_residual_rows),
        static_cast<int>(_last_stats.compressed_residual_rows),
        static_cast<int>(_last_stats.active_state_columns),
        static_cast<int>(_last_stats.ekf_update_applied));
  };

  if (!state || feature_vec.empty()) {
    emit_stats("invalid_or_empty_input");
    return false;
  }

  if (!finitePositive(_options.sigma_pix_sq) ||
      !std::isfinite(_options.chi2_multipler) ||
      _options.chi2_multipler < 0.0) {
    PRINT_WARNING(
        YELLOW
        "[PO-MSCKF]: invalid updater noise or chi-square options\n"
        RESET);
    emit_stats("invalid_options");
    return false;
  }

  // PO_OBSERVATION_SIGNATURE_V1
  const std::size_t diagnostic_update_id =
      ++_diagnostic_update_counter;
  const double diagnostic_timestamp =
      state->_timestamp;

  // Keep only measurements that correspond to active clone times.
  std::vector<double> clone_times;
  clone_times.reserve(state->_clones_IMU.size());

  for (const auto &entry : state->_clones_IMU) {
    clone_times.push_back(entry.first);
  }

  auto clean_it = feature_vec.begin();
  while (clean_it != feature_vec.end()) {
    const auto &feature = *clean_it;

    if (!feature) {
      clean_it = feature_vec.erase(clean_it);
      ++_last_stats.features_build_rejected;
      continue;
    }

    feature->clean_old_measurements(clone_times);

    // Two observations define the base pair; at least one additional
    // target observation is required to produce a residual.
    if (countMeasurements(*feature) < 3) {
      PRINT_ALL(
          "[PO-QUALITY]: update=%llu timestamp=%.9f "
          "feature=%llu decision=too_short "
          "observations=%d cameras=%d "
          "first_ts=%.9f last_ts=%.9f signature=%llu "
          "reason=fewer_than_three_measurements\n",
          static_cast<unsigned long long>(
              diagnostic_update_id),
          diagnostic_timestamp,
          static_cast<unsigned long long>(
              feature->featid),
          static_cast<int>(countMeasurements(*feature)),
          static_cast<int>(
              countMeasurementCameras(*feature)),
          firstMeasurementTimestamp(*feature),
          lastMeasurementTimestamp(*feature),
          static_cast<unsigned long long>(
              featureObservationSignature(*feature)));

      feature->to_delete = true;
      clean_it = feature_vec.erase(clean_it);
      ++_last_stats.features_too_short;
      continue;
    }

    ++clean_it;
  }

  _last_stats.features_after_cleaning =
      feature_vec.size();

  if (feature_vec.empty()) {
    emit_stats("after_cleaning_empty");
    return false;
  }

  std::size_t max_measurement_rows = 0;
  for (const auto &feature : feature_vec) {
    const std::size_t observations =
        countMeasurements(*feature);
    max_measurement_rows +=
        2 * (observations - 2);
  }

  const std::size_t max_state_columns =
      static_cast<std::size_t>(
          state->max_covariance_size());

  if (max_measurement_rows == 0 ||
      max_state_columns == 0) {
    emit_stats("zero_capacity");
    return false;
  }

  Eigen::VectorXd residual_big =
      Eigen::VectorXd::Zero(max_measurement_rows);

  Eigen::MatrixXd H_big =
      Eigen::MatrixXd::Zero(
          max_measurement_rows,
          max_state_columns);

  std::unordered_map<
      std::shared_ptr<ov_type::Type>,
      std::size_t>
      column_mapping;

  std::vector<std::shared_ptr<ov_type::Type>>
      state_order_big;

  std::size_t used_rows = 0;
  std::size_t used_columns = 0;

  auto feature_it = feature_vec.begin();
  while (feature_it != feature_vec.end()) {
    const auto &feature = *feature_it;

    PoseOnlyFeatureBridgeResult bridge_result;

    if (!PoseOnlyFeatureBridge::build(
            state,
            feature,
            _builder_options,
            bridge_result)) {
      const std::string reason =
          qualityToken(bridge_result.reason);

      const auto numerical_reason =
          bridge_result.measurement.numerical_safety_reason;

      if (numerical_reason !=
          PONumericalSafetyReason::None) {
        PRINT_ALL(
            "[PO-QUALITY]: update=%llu timestamp=%.9f "
            "feature=%llu decision=numerical_reject "
            "observations=%d cameras=%d "
            "first_ts=%.9f last_ts=%.9f signature=%llu "
            "numerical_reason=%s observed=%.9e limit=%.9e "
            "reason=%s\n",
            static_cast<unsigned long long>(
                diagnostic_update_id),
            diagnostic_timestamp,
            static_cast<unsigned long long>(feature->featid),
            static_cast<int>(countMeasurements(*feature)),
            static_cast<int>(
                countMeasurementCameras(*feature)),
            firstMeasurementTimestamp(*feature),
            lastMeasurementTimestamp(*feature),
            static_cast<unsigned long long>(
                featureObservationSignature(*feature)),
            poNumericalSafetyReasonToken(numerical_reason),
            bridge_result.measurement.numerical_safety_observed,
            bridge_result.measurement.numerical_safety_limit,
            reason.c_str());

        countNumericalReason(
            numerical_reason,
            _last_stats);
      } else {
        PRINT_ALL(
            "[PO-QUALITY]: update=%llu timestamp=%.9f "
            "feature=%llu decision=build_reject "
            "observations=%d cameras=%d "
            "first_ts=%.9f last_ts=%.9f signature=%llu "
            "reason=%s\n",
            static_cast<unsigned long long>(
                diagnostic_update_id),
            diagnostic_timestamp,
            static_cast<unsigned long long>(feature->featid),
            static_cast<int>(countMeasurements(*feature)),
            static_cast<int>(
                countMeasurementCameras(*feature)),
            firstMeasurementTimestamp(*feature),
            lastMeasurementTimestamp(*feature),
            static_cast<unsigned long long>(
                featureObservationSignature(*feature)),
            reason.c_str());

        ++_last_stats.features_build_rejected;
      }

      feature->to_delete = true;
      feature_it = feature_vec.erase(feature_it);
      continue;
    }

    // PO_EKF_SIGN_FIX_V1
    // The geometry/builder layer returns the finite-difference Jacobian
    // of r = z_measured - h(x), i.e. dr/dx. OpenVINS EKFUpdate consumes
    // the same innovation r together with H = dh/dx, so negate once at
    // this boundary. H*P*H^T and chi-square gating are sign-invariant.
    Eigen::MatrixXd H =
        -bridge_result.measurement.H_clones;
    Eigen::VectorXd residual =
        bridge_result.measurement.residual;
    const auto &state_order =
        bridge_result.x_order;

    const auto emit_feature_quality =
        [&](const char *decision,
            double chi2_value,
            double threshold_value,
            const char *reason_text) {

      const auto &measurement =
          bridge_result.measurement;
      const int base_i = measurement.base_pair.first;
      const int base_j = measurement.base_pair.second;

      if (base_i < 0 || base_j < 0 ||
          static_cast<std::size_t>(base_i) >=
              measurement.observations.size() ||
          static_cast<std::size_t>(base_j) >=
              measurement.observations.size()) {
        return;
      }

      const auto &observation_i =
          measurement.observations.at(
              static_cast<std::size_t>(base_i));
      const auto &observation_j =
          measurement.observations.at(
              static_cast<std::size_t>(base_j));

      double residual_rms =
          std::numeric_limits<double>::quiet_NaN();
      if (residual.rows() > 0 && residual.allFinite()) {
        residual_rms = std::sqrt(
            residual.squaredNorm() /
            static_cast<double>(residual.rows()));
      }

      const int dof =
          static_cast<int>(residual.rows());
      const double chi2_per_dof =
          (dof > 0 && std::isfinite(chi2_value))
              ? chi2_value / static_cast<double>(dof)
              : std::numeric_limits<double>::quiet_NaN();
      const double gate_limit =
          std::isfinite(threshold_value)
              ? _options.chi2_multipler * threshold_value
              : std::numeric_limits<double>::quiet_NaN();
      const std::string reason = qualityToken(
          reason_text == nullptr
              ? std::string("none")
              : std::string(reason_text));

      PRINT_ALL(
          "[PO-QUALITY]: update=%llu timestamp=%.9f "
          "feature=%llu decision=%s "
          "observations=%d cameras=%d "
          "first_ts=%.9f last_ts=%.9f signature=%llu "
          "targets=%d "
          "base_i=%d base_j=%d "
          "base_i_time=%.9f base_j_time=%.9f "
          "base_i_cam=%llu base_j_cam=%llu "
          "baseline=%.9e parallax=%.9e depth=%.9e "
          "residual_rms=%.9e chi2=%.9e dof=%d "
          "chi2_per_dof=%.9e threshold=%.9e "
          "gate_limit=%.9e reason=%s\n",
          static_cast<unsigned long long>(
              diagnostic_update_id),
          diagnostic_timestamp,
          static_cast<unsigned long long>(feature->featid),
          decision,
          static_cast<int>(countMeasurements(*feature)),
          static_cast<int>(
              countMeasurementCameras(*feature)),
          firstMeasurementTimestamp(*feature),
          lastMeasurementTimestamp(*feature),
          static_cast<unsigned long long>(
              featureObservationSignature(*feature)),
          static_cast<int>(
              measurement.target_observation_indices.size()),
          base_i,
          base_j,
          observation_i.timestamp,
          observation_j.timestamp,
          static_cast<unsigned long long>(
              observation_i.camera_id),
          static_cast<unsigned long long>(
              observation_j.camera_id),
          measurement.depth_current.baseline,
          measurement.depth_current.parallax,
          measurement.depth_current.depth,
          residual_rms,
          chi2_value,
          dof,
          chi2_per_dof,
          threshold_value,
          gate_limit,
          reason.c_str());
    };

    if (H.rows() < 1 ||
        H.cols() < 1 ||
        H.rows() != residual.rows() ||
        !H.allFinite() ||
        !residual.allFinite()) {
      emit_feature_quality(
          "numerical_reject",
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          "invalid_measurement");
      feature->to_delete = true;
      feature_it = feature_vec.erase(feature_it);
      ++_last_stats.features_numerical_rejected;
      continue;
    }

    Eigen::Index expected_columns = 0;
    for (const auto &variable : state_order) {
      if (!variable) {
        expected_columns = -1;
        break;
      }
      expected_columns += variable->size();
    }

    if (expected_columns < 1 ||
        H.cols() != expected_columns) {
      emit_feature_quality(
          "numerical_reject",
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          "column_mismatch");
      feature->to_delete = true;
      feature_it = feature_vec.erase(feature_it);
      ++_last_stats.features_numerical_rejected;
      continue;
    }

    const Eigen::MatrixXd marginal_covariance =
        StateHelper::get_marginal_covariance(
            state,
            state_order);

    Eigen::MatrixXd innovation_covariance =
        H * marginal_covariance * H.transpose();

    innovation_covariance.diagonal().array() +=
        _options.sigma_pix_sq;

    Eigen::LLT<Eigen::MatrixXd> llt(
        innovation_covariance);

    if (llt.info() != Eigen::Success) {
      emit_feature_quality(
          "numerical_reject",
          std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::quiet_NaN(),
          "innovation_llt_failed");
      feature->to_delete = true;
      feature_it = feature_vec.erase(feature_it);
      ++_last_stats.features_numerical_rejected;
      continue;
    }

    const Eigen::VectorXd solved =
        llt.solve(residual);

    const double chi2 =
        residual.dot(solved);

    const int degrees_of_freedom =
        static_cast<int>(residual.rows());

    const double threshold =
        chiSquaredThreshold(degrees_of_freedom);

    if (!std::isfinite(chi2) ||
        !std::isfinite(threshold)) {
      emit_feature_quality(
          "numerical_reject",
          chi2,
          threshold,
          "nonfinite_chi2_or_threshold");
      feature->to_delete = true;
      feature_it = feature_vec.erase(feature_it);
      ++_last_stats.features_numerical_rejected;
      continue;
    }

    if (chi2 >
        _options.chi2_multipler * threshold) {
      emit_feature_quality(
          "chi2_reject",
          chi2,
          threshold,
          "chi2_gate");
      feature->to_delete = true;
      feature_it = feature_vec.erase(feature_it);
      ++_last_stats.features_chi2_rejected;
      continue;
    }

    emit_feature_quality(
        "accepted",
        chi2,
        threshold,
        "accepted");

    std::size_t local_column = 0;

    for (const auto &variable : state_order) {
      auto mapping_it =
          column_mapping.find(variable);

      if (mapping_it == column_mapping.end()) {
        column_mapping.insert(
            {variable, used_columns});

        state_order_big.push_back(variable);
        mapping_it =
            column_mapping.find(variable);

        used_columns +=
            static_cast<std::size_t>(
                variable->size());
      }

      const std::size_t destination_column =
          mapping_it->second;

      H_big.block(
          static_cast<Eigen::Index>(used_rows),
          static_cast<Eigen::Index>(
              destination_column),
          H.rows(),
          variable->size()) =
          H.block(
              0,
              static_cast<Eigen::Index>(
                  local_column),
              H.rows(),
              variable->size());

      local_column +=
          static_cast<std::size_t>(
              variable->size());
    }

    residual_big.segment(
        static_cast<Eigen::Index>(used_rows),
        residual.rows()) = residual;

    used_rows +=
        static_cast<std::size_t>(
            residual.rows());

    ++_last_stats.features_accepted;
    ++feature_it;
  }

  // Match the conventional MSCKF feature lifecycle: accepted tracks
  // have now been consumed and must not be reused.
  for (const auto &feature : feature_vec) {
    if (feature) {
      feature->to_delete = true;
    }
  }

  if (used_rows == 0 ||
      used_columns == 0) {
    emit_stats("no_accepted_rows");
    return false;
  }

  assert(used_rows <= max_measurement_rows);
  assert(used_columns <= max_state_columns);

  residual_big.conservativeResize(
      static_cast<Eigen::Index>(used_rows));

  H_big.conservativeResize(
      static_cast<Eigen::Index>(used_rows),
      static_cast<Eigen::Index>(used_columns));

  _last_stats.raw_residual_rows = used_rows;
  _last_stats.active_state_columns =
      used_columns;

  UpdaterHelper::measurement_compress_inplace(
      H_big,
      residual_big);

  if (H_big.rows() < 1 ||
      residual_big.rows() < 1 ||
      H_big.rows() != residual_big.rows() ||
      !H_big.allFinite() ||
      !residual_big.allFinite()) {
    emit_stats("compression_invalid");
    return false;
  }

  _last_stats.compressed_residual_rows =
      static_cast<std::size_t>(
          residual_big.rows());

  const Eigen::MatrixXd R =
      _options.sigma_pix_sq *
      Eigen::MatrixXd::Identity(
          residual_big.rows(),
          residual_big.rows());

  StateHelper::EKFUpdate(
      state,
      state_order_big,
      H_big,
      residual_big,
      R);

  _last_stats.ekf_update_applied = true;

  emit_stats("ekf_update");

  return true;
}

} // namespace ov_msckf
