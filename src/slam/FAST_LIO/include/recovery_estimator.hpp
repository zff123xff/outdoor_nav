#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "fast_lio_state_validation.hpp"
#include "recovery_data.hpp"
#include "local_map_matcher.hpp"

// Include src/IMU_Processing.hpp before this header; that implementation header
// currently has no include guard and defines the propagation API used here.

struct LastValidEstimatorSnapshot {
  bool valid = false;
  bool lidar_constrained = false;
  state_ikfom state;
  FastLioFilter::cov covariance = FastLioFilter::cov::Identity();
  int64_t integration_end_ns = 0;
  SO3 extrinsic_rotation;
  V3D extrinsic_translation = V3D::Zero();
  V3D gravity = V3D::Zero();
  V3D gyro_bias = V3D::Zero();
  V3D accel_bias = V3D::Zero();
};

struct RecoveryPriorConfig {
  double position_variance = 4.0;
  double orientation_variance = 0.25;
  double velocity_variance = 4.0;
  // Candidate lifetime is deliberately independent of the quality window.
  // 25 scans = 2.5 s at 10 Hz, i.e. 5 acceptance frames plus ~20 tolerated
  // observation failures, and it still fits inside the watchdog overall bound.
  size_t maximum_scans = 25;
  int64_t maximum_duration_ns = 3000000000LL;
  int64_t candidate_timeout_ns = 500000000LL;
  // A commit that keeps failing on the same candidate cannot make progress;
  // after this many attempts the candidate is discarded (never the formal
  // estimator, filter or map).
  size_t maximum_commit_failures = 3;
};

struct RecoveryEstimatorContext {
  std::unique_ptr<FastLioFilter> filter;
  std::unique_ptr<ImuProcess> imu_process;
  ImuTrajectoryHistory::NodeDeque history_snapshot;
  PointCloudXYZI::Ptr candidate_cloud{new PointCloudXYZI()};
  uint64_t source_generation = 0;
  uint64_t last_processed_frame_id = 0;
  int64_t timebase_start_ns = 0;
  int64_t consumed_imu_time_ns = 0;
  int64_t last_progress_wall_ns = 0;
  size_t propagated_scans = 0;
  int64_t last_lidar_update_ns = 0;
  int64_t first_lidar_update_ns = 0;
  // Actual LiDAR timing, kept separate from integration cursors: the end stamp
  // of the deskewed scan and the end stamp of the last accepted observation.
  int64_t last_deskewed_scan_end_ns = 0;
  int64_t last_accepted_scan_end_ns = 0;
  // Candidate lifetime bookkeeping (budget) is independent of acceptance.
  size_t processed_scans = 0;
  size_t skipped_scans = 0;
  size_t observation_failures = 0;
  size_t consecutive_observation_failures = 0;
  size_t commit_failures = 0;
  uint64_t last_observation_attempt_frame = 0;
  size_t valid_lidar_updates = 0;
  size_t effective_observations = 0;
  V3D last_lidar_position = V3D::Zero();
  V3D last_lidar_velocity = V3D::Zero();
  double velocity_consistency_mps = INFINITY;
  double residual_mean_m = INFINITY;
  double geometry_ratio = 0.;
  bool initialized = false;
  bool candidate_valid = false;
  bool speed_unverified = true;
  bool propagation_limited = false;
  bool candidate_scan_usable = false;
};

inline void destroy_recovery_estimator(RecoveryEstimatorContext &candidate);

inline int64_t recovery_wall_time_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline bool save_last_valid_estimator(LastValidEstimatorSnapshot &snapshot,
    const FastLioFilter &filter, const ImuProcess &imu_process,
    bool lidar_constrained) {
  state_ikfom state = filter.get_x();
  FastLioFilter::cov covariance = filter.get_P();
  const int64_t end_ns = imu_process.integration_end_time_ns();
  if (!lidar_constrained || end_ns <= 0 || !fast_lio_state_finite(state) ||
      !fast_lio_covariance_finite(covariance)) return false;
  snapshot.state = state;
  snapshot.covariance = covariance;
  snapshot.integration_end_ns = end_ns;
  snapshot.extrinsic_rotation = state.offset_R_L_I;
  snapshot.extrinsic_translation = state.offset_T_L_I;
  snapshot.gravity = V3D(state.grav[0], state.grav[1], state.grav[2]);
  snapshot.gyro_bias = state.bg;
  snapshot.accel_bias = state.ba;
  snapshot.lidar_constrained = true;
  snapshot.valid = true;
  return true;
}

inline bool save_successful_propagation_snapshot(LastValidEstimatorSnapshot &snapshot,
    const FastLioFilter &filter, const ImuProcess &imu_process) {
  state_ikfom state = filter.get_x();
  FastLioFilter::cov covariance = filter.get_P();
  const int64_t end_ns = imu_process.integration_end_time_ns();
  if (end_ns <= 0 || !fast_lio_state_finite(state) ||
      !fast_lio_covariance_finite(covariance)) return false;
  snapshot.state = state;
  snapshot.covariance = covariance;
  snapshot.integration_end_ns = end_ns;
  snapshot.extrinsic_rotation = state.offset_R_L_I;
  snapshot.extrinsic_translation = state.offset_T_L_I;
  snapshot.gravity = V3D(state.grav[0], state.grav[1], state.grav[2]);
  snapshot.gyro_bias = state.bg;
  snapshot.accel_bias = state.ba;
  snapshot.lidar_constrained = false;
  snapshot.valid = true;
  return true;
}

inline bool create_recovery_estimator(RecoveryEstimatorContext &candidate,
    const LastValidEstimatorSnapshot &snapshot) {
  if (!snapshot.valid || !snapshot.lidar_constrained ||
      snapshot.integration_end_ns <= 0 ||
      !fast_lio_state_finite(snapshot.state) ||
      !fast_lio_covariance_finite(snapshot.covariance)) return false;
  destroy_recovery_estimator(candidate);
  try {
    candidate.filter = std::make_unique<FastLioFilter>(snapshot.state, snapshot.covariance);
    candidate.imu_process = std::make_unique<ImuProcess>();
    candidate.candidate_cloud.reset(new PointCloudXYZI());
  } catch (const std::exception &) {
    destroy_recovery_estimator(candidate);
    return false;
  }
  candidate.last_progress_wall_ns = recovery_wall_time_ns();
  candidate.candidate_valid = true;
  return true;
}

inline bool initialize_recovery_prior(RecoveryEstimatorContext &candidate,
    const LastValidEstimatorSnapshot &snapshot, const RecoveryPriorConfig &config) {
  if (!candidate.filter || !snapshot.valid || !snapshot.lidar_constrained ||
      !std::isfinite(config.position_variance) || config.position_variance <= 0.0 ||
      !std::isfinite(config.orientation_variance) || config.orientation_variance <= 0.0 ||
      !std::isfinite(config.velocity_variance) || config.velocity_variance <= 0.0)
    return false;
  state_ikfom prior = snapshot.state;
  // No stationary evidence is inferred. Retain prior velocity as an uncertain,
  // explicitly unverified candidate mean.
  FastLioFilter::cov covariance = snapshot.covariance;
  covariance.template block<3, 3>(0, 0).diagonal().array() += config.position_variance;
  covariance.template block<3, 3>(3, 3).diagonal().array() += config.orientation_variance;
  covariance.template block<3, 3>(12, 12).diagonal().array() += config.velocity_variance;
  covariance = 0.5 * (covariance + covariance.transpose()).eval();
  if (!fast_lio_state_finite(prior) || !fast_lio_covariance_finite(covariance)) return false;
  Eigen::SelfAdjointEigenSolver<FastLioFilter::cov> eigen(covariance);
  if (eigen.info() != Eigen::Success || !eigen.eigenvalues().allFinite() ||
      eigen.eigenvalues().minCoeff() <= 0.0) return false;
  candidate.filter->change_x(prior);
  candidate.filter->change_P(covariance);
  candidate.speed_unverified = true;
  return true;
}

template<class ValidatedScanDeque, class ImuMap>
inline bool initialize_recovery_timebase(RecoveryEstimatorContext &candidate,
    const ValidatedScanDeque &scans, const ImuMap &imu_samples) {
  if (!candidate.filter || !candidate.imu_process || scans.empty() || imu_samples.empty())
    return false;
  const auto &scan = scans.front();
  if (!scan.scan.cloud || scan.scan.begin_ns <= 0 || scan.scan.end_ns <= scan.scan.begin_ns)
    return false;
  auto right = imu_samples.upper_bound(scan.scan.begin_ns);
  if (right == imu_samples.begin()) return false;
  --right;  // Start on a real sample at or before the first scan boundary.
  const auto &imu = right->second;
  if (!finite_imu_measurement(imu)) return false;
  const int64_t t0 = right->first;
  auto &propagation = candidate.imu_process->propagation_context();
  propagation.integration_end_ns = t0;
  propagation.boundary_time_ns = t0;
  propagation.last_imu = imu;
  propagation.has_imu_reference = true;
  propagation.raw_imu_history.clear();
  propagation.raw_imu_history.push_back(imu);
  const auto &a = imu->linear_acceleration;
  const auto &g = imu->angular_velocity;
  propagation.boundary_acc = V3D(a.x, a.y, a.z);
  propagation.boundary_gyr = V3D(g.x, g.y, g.z);
  propagation.acc_s_last = candidate.filter->get_x().rot *
      (propagation.boundary_acc * G_m_s2 /
       std::max(propagation.mean_acc.norm(), 1e-6) - candidate.filter->get_x().ba) +
      V3D(candidate.filter->get_x().grav[0], candidate.filter->get_x().grav[1],
          candidate.filter->get_x().grav[2]);
  propagation.angvel_last = propagation.boundary_gyr - candidate.filter->get_x().bg;
  ImuTrajectoryHistory::Node start;
  const auto &state = candidate.filter->get_x();
  start.time_ns = t0;
  start.rotation = state.rot;
  start.position = state.pos;
  start.velocity = state.vel;
  start.acceleration_world = propagation.acc_s_last;
  start.angular_velocity_body = propagation.angvel_last;
  propagation.history.clear();
  if (!propagation.history.append(start)) return false;
  candidate.source_generation = 0;
  candidate.last_processed_frame_id = scan.scan.frame_id - 1;
  candidate.timebase_start_ns = t0;
  candidate.consumed_imu_time_ns = t0;
  candidate.last_progress_wall_ns = recovery_wall_time_ns();
  candidate.initialized = true;
  candidate.candidate_valid = true;
  return true;
}

template<class ValidatedScanDeque, class ImuMap>
inline bool get_next_recovery_measurement(RecoveryEstimatorContext &candidate,
    const ValidatedScanDeque &scans, const ImuMap &imu_samples,
    MeasureGroup &measurement, uint64_t &frame_id) {
  if (!candidate.initialized || !candidate.imu_process) return false;
  const auto &context = candidate.imu_process->propagation_context();
  for (const auto &entry : scans) {
    if (entry.scan.frame_id <= candidate.last_processed_frame_id) continue;
    if (entry.scan.end_ns <= candidate.consumed_imu_time_ns) {
      candidate.last_processed_frame_id = entry.scan.frame_id;
      continue;
    }
    if (!context.last_imu) return false;
    const int64_t boundary_ns = imu_stamp_ns(context.last_imu);
    auto begin = imu_samples.lower_bound(boundary_ns);
    if (begin == imu_samples.end() || begin->first != boundary_ns) return false;
    auto end = imu_samples.lower_bound(entry.scan.end_ns);
    if (end == imu_samples.end()) return false;
    measurement = MeasureGroup{};
    measurement.lidar = entry.scan.cloud;
    measurement.lidar_beg_time_ns = entry.scan.begin_ns;
    measurement.lidar_end_time_ns = entry.scan.end_ns;
    measurement.lidar_beg_time = static_cast<double>(entry.scan.begin_ns) * 1e-9;
    measurement.lidar_end_time = static_cast<double>(entry.scan.end_ns) * 1e-9;
    for (auto it = begin; it != std::next(end); ++it) measurement.imu.push_back(it->second);
    if (measurement.imu.size() < 2) return false;
    frame_id = entry.scan.frame_id;
    return true;
  }
  return false;
}

inline ImuPropagationResult propagate_recovery_estimator(
    RecoveryEstimatorContext &candidate, const MeasureGroup &measurement) {
  ImuPropagationResult failure;
  if (!candidate.initialized || !candidate.filter || !candidate.imu_process) return failure;
  auto timing = validate_mid360_imu_timing(measurement,
      candidate.imu_process->propagation_context(), true,
      static_cast<double>(candidate.imu_process->propagation_context().max_tolerable_gap_ns) * 1e-9,
      static_cast<double>(candidate.imu_process->propagation_context().normal_gap_ns) * 1e-9);
  failure.status = timing.status;
  if (timing.status == ImuTimingStatus::kTimeDiscontinuity ||
      timing.status == ImuTimingStatus::kClockReset ||
      timing.status == ImuTimingStatus::kMissingLeftCoverage) return failure;
  auto result = candidate.imu_process->propagate_imu_to(
      *candidate.filter, timing, timing.integration_end_ns);
  if (!result.success) return result;
  candidate.speed_unverified = true;
  candidate.consumed_imu_time_ns = result.committed_time_ns;
  candidate.last_progress_wall_ns = recovery_wall_time_ns();
  candidate.candidate_valid = true;
  return result;
}

inline LidarDeskewResult deskew_recovery_scan(RecoveryEstimatorContext &candidate,
    const MeasureGroup &measurement) {
  LidarDeskewResult result;
  candidate.last_deskewed_scan_end_ns = measurement.lidar_end_time_ns != 0
      ? measurement.lidar_end_time_ns
      : static_cast<int64_t>(std::llround(measurement.lidar_end_time * 1e9));
  if (!candidate.filter || !candidate.imu_process || !candidate.candidate_cloud) return result;
  result = candidate.imu_process->deskew_lidar_scan(
      measurement, *candidate.filter, *candidate.candidate_cloud);
  candidate.candidate_scan_usable = result.lidar_usable;
  return result;
}

// Failure classification for the recovery propagation step. Every branch must
// answer exactly one question: wait for more data, consume/skip this scan,
// discard the candidate, or abort the attempt.
enum class RecoveryPropagationFailure
{
  kSuccess,
  kWaitForData,
  kConsumeScan,
  kResetCandidate
};

inline RecoveryPropagationFailure classify_recovery_propagation(
    const ImuPropagationResult &result) {
  if (result.success) return RecoveryPropagationFailure::kSuccess;
  if (result.numerical_failure) return RecoveryPropagationFailure::kResetCandidate;
  switch (result.status) {
    case ImuTimingStatus::kTimeDiscontinuity:
    case ImuTimingStatus::kClockReset:
    case ImuTimingStatus::kMissingLeftCoverage:
      return RecoveryPropagationFailure::kResetCandidate;
    case ImuTimingStatus::kWaitForImu:
      // Fresh samples may still cover the scan end; do not consume or retry
      // the same frame aggressively. The watchdog bounds this wait.
      return RecoveryPropagationFailure::kWaitForData;
    case ImuTimingStatus::kInvalidLidar:
    case ImuTimingStatus::kInvalidImuSequence:
      return RecoveryPropagationFailure::kConsumeScan;
    case ImuTimingStatus::kNormal:
    case ImuTimingStatus::kSmallGap:
      // Propagation did not reach the target or the history could not be
      // staged. Retrying the identical inputs cannot help: skip this scan.
      return RecoveryPropagationFailure::kConsumeScan;
  }
  return RecoveryPropagationFailure::kConsumeScan;
}

inline bool validate_recovery_estimator(const RecoveryEstimatorContext &candidate) {
  if (!candidate.initialized || !candidate.candidate_valid || !candidate.filter ||
      !candidate.imu_process || !candidate.candidate_cloud ||
      candidate.consumed_imu_time_ns <= 0) return false;
  const auto &state = candidate.filter->get_x();
  const auto &covariance = candidate.filter->get_P();
  const auto &propagation = candidate.imu_process->propagation_context();
  if (!fast_lio_state_finite(state) || !fast_lio_covariance_finite(covariance) ||
      !covariance.isApprox(covariance.transpose(), 1e-8) ||
      !state.rot.coeffs().allFinite() || std::abs(state.rot.norm() - 1.0) > 1e-6 ||
      propagation.integration_end_ns != candidate.consumed_imu_time_ns ||
      propagation.boundary_time_ns != propagation.integration_end_ns ||
      !propagation.has_imu_reference || !propagation.last_imu ||
      imu_stamp_ns(propagation.last_imu) > propagation.integration_end_ns ||
      propagation.history.size() < (candidate.propagated_scans == 0 ? 1U : 2U) ||
      propagation.history.end_ns() != propagation.integration_end_ns) return false;
  Eigen::SelfAdjointEigenSolver<FastLioFilter::cov> eigen(covariance);
  if (eigen.info() != Eigen::Success || !eigen.eigenvalues().allFinite() ||
      eigen.eigenvalues().minCoeff() < -1e-10) return false;
  return true;
}

inline void destroy_recovery_estimator(RecoveryEstimatorContext &candidate) {
  candidate.filter.reset();
  candidate.imu_process.reset();
  candidate.history_snapshot.clear();
  if (candidate.candidate_cloud) candidate.candidate_cloud->clear();
  candidate.candidate_cloud.reset();
  candidate.source_generation = 0;
  candidate.last_processed_frame_id = 0;
  candidate.timebase_start_ns = 0;
  candidate.consumed_imu_time_ns = 0;
  candidate.last_progress_wall_ns = 0;
  candidate.propagated_scans = 0;
  candidate.last_lidar_update_ns = 0;
  candidate.first_lidar_update_ns = 0;
  candidate.last_deskewed_scan_end_ns = 0;
  candidate.last_accepted_scan_end_ns = 0;
  candidate.processed_scans = 0;
  candidate.skipped_scans = 0;
  candidate.observation_failures = 0;
  candidate.consecutive_observation_failures = 0;
  candidate.commit_failures = 0;
  candidate.last_observation_attempt_frame = 0;
  candidate.valid_lidar_updates = 0;
  candidate.effective_observations = 0;
  candidate.residual_mean_m = INFINITY;
  candidate.geometry_ratio = 0.;
  candidate.last_lidar_position.setZero();
  candidate.last_lidar_velocity.setZero();
  candidate.velocity_consistency_mps = INFINITY;
  candidate.initialized = false;
  candidate.candidate_valid = false;
  candidate.speed_unverified = true;
  candidate.propagation_limited = false;
  candidate.candidate_scan_usable = false;
}


// A scoped callback input is necessary because IKFoM accepts a function pointer.
// No formal filter uses this callback. Each trial keeps the propagated prior;
// internal IEKF iterations relinearize ONE observation update, never predict.
inline thread_local const std::vector<fast_lio::local_map_matcher::Observation> *
    recovery_observations = nullptr;

inline void recovery_plane_measurement(state_ikfom &state,
    esekfom::dyn_share_datastruct<double> &data) {
  namespace lm = fast_lio::local_map_matcher;
  data.valid = recovery_observations && !recovery_observations->empty();
  if (!data.valid) return;
  data.h_x = Eigen::MatrixXd::Zero(recovery_observations->size(), 12);
  data.h.resize(recovery_observations->size());
  lm::ImuPose pose{state.rot.toRotationMatrix(), state.pos};
  for (size_t i = 0; i < recovery_observations->size(); ++i) {
    const auto &o = (*recovery_observations)[i];
    const double w = std::sqrt(o.weight_inverse_m2);
    // Whiten residual and J: scalar measurement noise passed to IKFoM is 1.
    data.h_x.block<1, 6>(i, 0) = w * lm::jacobian(pose, o.p_imu, o.plane.n_map);
    data.h(i) = -w * (o.plane.n_map.dot(pose.R_map_imu * o.p_imu + pose.t_map_imu) + o.plane.d);
  }
  data.valid = data.h_x.allFinite() && data.h.allFinite();
}

struct RecoveryObservationConfig {
  fast_lio::local_map_matcher::Config matcher;
  size_t minimum_velocity_frames = 5;
  double minimum_velocity_span_s = 0.4;
  double maximum_velocity_variance = 0.04;  // (m/s)^2, all world directions
  double maximum_velocity_consistency_mps = 0.3;
  double maximum_gyro_bias_change = 0.05;  // rad/s per observation
  double maximum_accel_bias_change = 0.5;  // m/s^2 per observation
  double maximum_gravity_change = 0.1;  // m/s^2 per observation
};

enum class RecoveryObservationStatus { kSkipped, kMatchRejected, kPosteriorRejected, kApplied };

// Diagnostics only: identifies the exact blocking stage of one observation
// attempt. Never affects filtering decisions.
struct RecoveryObservationDiagnostics {
  const char *stage = "NOT_RUN";
  size_t input_points = 0;
  size_t matched_points = 0;
  int iterations = 0;
  double match_ratio = 0.;
  double residual_mean_m = INFINITY;
  double residual_threshold_m = INFINITY;
  double geometry_ratio = 0.;
  double geometry_threshold = 0.;
  double position_correction_m = 0.;
  double velocity_correction_mps = 0.;
  double velocity_variance_max = INFINITY;
  double velocity_consistency_mps = INFINITY;
  size_t valid_lidar_updates = 0;
  double velocity_span_s = 0.;
  bool speed_trusted = false;
  int64_t accepted_scan_end_ns = 0;
  double lidar_age_s = 0.;
};

inline RecoveryObservationStatus update_recovery_observation(
    RecoveryEstimatorContext &candidate,
    const fast_lio::local_map_matcher::PlaneQuery &map,
    const RecoveryObservationConfig &config = RecoveryObservationConfig(),
    RecoveryObservationDiagnostics *diagnostics = nullptr) {
  namespace lm = fast_lio::local_map_matcher;
  RecoveryObservationDiagnostics local_diagnostics;
  RecoveryObservationDiagnostics &diag = diagnostics ? *diagnostics : local_diagnostics;
  if (!candidate.candidate_scan_usable) {
    diag.stage = "SCAN_NOT_USABLE";
    return RecoveryObservationStatus::kSkipped;
  }
  if (!validate_recovery_estimator(candidate)) {
    diag.stage = "ESTIMATOR_INVALID";
    return RecoveryObservationStatus::kSkipped;
  }
  if (candidate.last_processed_frame_id <= candidate.last_observation_attempt_frame) {
    diag.stage = "FRAME_ALREADY_ATTEMPTED";
    return RecoveryObservationStatus::kSkipped;
  }
  if (candidate.consumed_imu_time_ns <= candidate.last_lidar_update_ns) {
    diag.stage = "INTEGRATION_TIME_NOT_ADVANCED";
    return RecoveryObservationStatus::kSkipped;
  }
  candidate.last_observation_attempt_frame = candidate.last_processed_frame_id;
  candidate.effective_observations = 0;
  candidate.residual_mean_m = INFINITY;
  candidate.geometry_ratio = 0.;
  candidate.speed_unverified = true;
  diag.stage = "MATCHING";
  const auto prior = candidate.filter->get_x();
  const auto prior_cov = candidate.filter->get_P();
  // Matcher calls its map frame "map". Here it is exactly the frozen ikd-tree
  // odom frame; state.pos/rot are T_odom_imu. Deskew output is end-LiDAR frame.
  lm::ImuPose pose{prior.rot.toRotationMatrix(), prior.pos};
  lm::LidarToImu extrinsic{prior.offset_R_L_I.toRotationMatrix(), prior.offset_T_L_I};
  std::vector<Eigen::Vector3d> points;
  points.reserve(candidate.candidate_cloud->size());
  for (const auto &p : *candidate.candidate_cloud) points.emplace_back(p.x, p.y, p.z);
  auto match = lm::optimize_pose_point_to_plane(pose, points, extrinsic, map,
      config.matcher, prior_cov.block<6, 6>(0, 0), candidate.consumed_imu_time_ns * 1e-9);
  diag.input_points = match.quality.input_count;
  diag.matched_points = match.quality.match_count;
  diag.iterations = match.iterations;
  diag.match_ratio = match.quality.match_ratio;
  diag.geometry_ratio = match.quality.information.eigenvalue_ratio;
  diag.geometry_threshold = config.matcher.degeneracy_ratio;
  if (std::isfinite(match.quality.residuals.mean_abs))
    diag.residual_mean_m = match.quality.residuals.mean_abs;
  // Conservatively reject rank-deficient scans; never regularize them into
  // fictitious information. Keep the legal propagated state and its covariance.
  if (!match.success) {
    if (!match.converged) diag.stage = "MATCHER_NOT_CONVERGED";
    else if (match.quality.match_count < config.matcher.min_matches)
      diag.stage = "MATCHER_TOO_FEW_MATCHES";
    else if (match.quality.match_ratio < config.matcher.min_ratio)
      diag.stage = "MATCHER_LOW_MATCH_RATIO";
    else if (!std::isfinite(match.quality.residuals.mean_abs) ||
        match.quality.residuals.mean_abs > config.matcher.max_mean_abs_residual_m) {
      diag.stage = "MATCHER_RESIDUAL_GATE";
      diag.residual_threshold_m = config.matcher.max_mean_abs_residual_m;
    } else if (match.quality.information.degenerate) diag.stage = "MATCHER_GEOMETRY_DEGENERATE";
    else if (!match.quality.state_valid || !match.quality.covariance_valid)
      diag.stage = "MATCHER_STATE_OR_COVARIANCE";
    else diag.stage = "MATCHER_REJECTED";
    ++candidate.observation_failures;
    ++candidate.consecutive_observation_failures;
    return RecoveryObservationStatus::kMatchRejected;
  }
  diag.stage = "POSTERIOR_CHECKS";
  const auto reject_posterior = [&candidate, &diag](const char *stage) {
    diag.stage = stage;
    ++candidate.observation_failures;
    ++candidate.consecutive_observation_failures;
    return RecoveryObservationStatus::kPosteriorRejected;
  };
  // init_dyn_share appends manifold index metadata, so initialize a fresh
  // state and then install the prior (which already has its index lists).
  FastLioFilter trial;
  double eps[23];
  std::fill(std::begin(eps), std::end(eps), 1e-4);
  trial.init_dyn_share(get_f, df_dx, df_dw, recovery_plane_measurement, 8, eps);
  auto trial_state = prior;
  auto trial_covariance = prior_cov;
  trial.change_x(trial_state);
  trial.change_P(trial_covariance);
  struct ObservationScope {
    explicit ObservationScope(const std::vector<lm::Observation> &observations) {
      recovery_observations = &observations;
    }
    ~ObservationScope() { recovery_observations = nullptr; }
  } scope(match.final_observations);
  double solve_time = 0.;
  if (!trial.update_iterated_dyn_share_modified(1., solve_time))
    return reject_posterior("POSTERIOR_SOLVE_REJECTED");
  auto posterior = trial.get_x();
  auto covariance = trial.get_P();
  diag.position_correction_m = (posterior.pos - prior.pos).norm();
  diag.velocity_correction_mps = (posterior.vel - prior.vel).norm();
  if (!fast_lio_state_finite(posterior) || !covariance.allFinite() ||
      !covariance.isApprox(covariance.transpose(), 1e-8))
    return reject_posterior("POSTERIOR_STATE_OR_COVARIANCE_INVALID");
  if (posterior.offset_R_L_I.angularDistance(prior.offset_R_L_I) > 1e-12 ||
      (posterior.offset_T_L_I - prior.offset_T_L_I).norm() > 1e-12)
    return reject_posterior("POSTERIOR_EXTRINSIC_CHANGED");
  if ((posterior.bg - prior.bg).norm() > config.maximum_gyro_bias_change ||
      (posterior.ba - prior.ba).norm() > config.maximum_accel_bias_change)
    return reject_posterior("POSTERIOR_BIAS_JUMP");
  if ((V3D(posterior.grav[0], posterior.grav[1], posterior.grav[2]) -
       V3D(prior.grav[0], prior.grav[1], prior.grav[2])).norm() > config.maximum_gravity_change)
    return reject_posterior("POSTERIOR_GRAVITY_JUMP");
  Eigen::SelfAdjointEigenSolver<FastLioFilter::cov> eigen(covariance);
  if (eigen.info() != Eigen::Success || eigen.eigenvalues().minCoeff() < -1e-10)
    return reject_posterior("POSTERIOR_COVARIANCE_NOT_PSD");
  // Check the residual at the actual filter posterior, not the optimizer pose.
  double residual = 0.;
  for (const auto &o : match.final_observations)
    residual += std::abs(o.plane.n_map.dot(posterior.rot * o.p_imu + posterior.pos) + o.plane.d);
  if (!std::isfinite(residual) || residual / match.final_observations.size() >
      config.matcher.max_mean_abs_residual_m) {
    diag.stage = "POSTERIOR_RESIDUAL_GATE";
    diag.residual_mean_m = std::isfinite(residual) ?
        residual / static_cast<double>(match.final_observations.size()) : INFINITY;
    diag.residual_threshold_m = config.matcher.max_mean_abs_residual_m;
    return reject_posterior("POSTERIOR_RESIDUAL_GATE");
  }
  diag.residual_mean_m = residual / static_cast<double>(match.final_observations.size());
  diag.residual_threshold_m = config.matcher.max_mean_abs_residual_m;
  auto history = candidate.imu_process->propagation_context().history;
  if (!history.align_endpoint(posterior.rot, posterior.pos, posterior.vel))
    return reject_posterior("POSTERIOR_HISTORY_ALIGN_FAILED");
  // Commit only after ALL checks; no formal state/history/tree is reachable.
  candidate.filter->change_x(posterior);
  candidate.filter->change_P(covariance);
  candidate.imu_process->propagation_context().history = std::move(history);
  auto &context = candidate.imu_process->propagation_context();
  context.angvel_last = context.boundary_gyr - posterior.bg;
  context.acc_s_last = posterior.rot * (context.boundary_acc * G_m_s2 /
      std::max(context.mean_acc.norm(), 1e-6) - posterior.ba) +
      V3D(posterior.grav[0], posterior.grav[1], posterior.grav[2]);
  const int64_t now = candidate.consumed_imu_time_ns;
  if (candidate.last_lidar_update_ns > 0) {
    const double dt = (now - candidate.last_lidar_update_ns) * 1e-9;
    candidate.velocity_consistency_mps = ((posterior.pos - candidate.last_lidar_position) / dt -
        0.5 * (posterior.vel + candidate.last_lidar_velocity)).norm();
  } else candidate.first_lidar_update_ns = now;
  candidate.last_lidar_update_ns = now;
  candidate.last_lidar_position = posterior.pos;
  candidate.last_lidar_velocity = posterior.vel;  // odom/world velocity, never body velocity
  ++candidate.valid_lidar_updates;
  candidate.effective_observations = match.final_observations.size();
  candidate.residual_mean_m = residual / match.final_observations.size();
  candidate.geometry_ratio = match.quality.information.eigenvalue_ratio;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> velocity_eigen(covariance.block<3, 3>(12, 12));
  candidate.speed_unverified = !(candidate.valid_lidar_updates >= config.minimum_velocity_frames &&
      (now - candidate.first_lidar_update_ns) * 1e-9 >= config.minimum_velocity_span_s &&
      velocity_eigen.info() == Eigen::Success &&
      velocity_eigen.eigenvalues().maxCoeff() <= config.maximum_velocity_variance &&
      candidate.velocity_consistency_mps <= config.maximum_velocity_consistency_mps);
  diag.stage = "APPLIED";
  candidate.last_accepted_scan_end_ns = candidate.last_deskewed_scan_end_ns > 0
      ? candidate.last_deskewed_scan_end_ns : candidate.consumed_imu_time_ns;
  candidate.consecutive_observation_failures = 0;
  diag.accepted_scan_end_ns = candidate.last_accepted_scan_end_ns;
  diag.lidar_age_s = (candidate.consumed_imu_time_ns - candidate.last_accepted_scan_end_ns) * 1e-9;
  diag.valid_lidar_updates = candidate.valid_lidar_updates;
  diag.velocity_span_s = (now - candidate.first_lidar_update_ns) * 1e-9;
  diag.velocity_variance_max = velocity_eigen.info() == Eigen::Success &&
      velocity_eigen.eigenvalues().allFinite() ? velocity_eigen.eigenvalues().maxCoeff() : INFINITY;
  diag.velocity_consistency_mps = candidate.velocity_consistency_mps;
  diag.speed_trusted = !candidate.speed_unverified;
  diag.geometry_ratio = candidate.geometry_ratio;
  diag.matched_points = candidate.effective_observations;
  diag.residual_mean_m = candidate.residual_mean_m;
  return RecoveryObservationStatus::kApplied;
}
