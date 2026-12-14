#pragma once
#include "recovery_estimator.hpp"

// Engineering acceptance bounds, not hardware calibration. All configurable at
// recovery.quality.*; see test/RECOVERY_COMMIT.md for units and rationale.
struct RecoveryQualityConfig {
  int minimum_frames = 5;
  double minimum_span_s = .4;
  double maximum_residual_m = .15;
  int minimum_planes = 20;
  double minimum_geometry_ratio = 1e-5;
  double maximum_speed_mps = 3.;
  double maximum_acceleration_mps2 = 3.;
  double maximum_position_error_m = .15;
  double maximum_angular_rate_radps = 2.;
  double maximum_gyro_bias_radps = .2;
  double maximum_accel_bias_mps2 = 2.;
  double maximum_gravity_tilt_rad = .2;
  double covariance_symmetry_tolerance = 1e-8;
  double covariance_psd_tolerance = 1e-10;
  // True observation age: candidate integration end minus the *accepted scan
  // end stamp*, not minus an integration cursor that trivially equals it.
  double maximum_lidar_age_s = .015;
  // A tolerable IMU gap is integrated with inflated process noise and remains a
  // legal propagation; rejecting it here would make a jittery IMU stream
  // uncommittable even though the propagation path already prices the gap.
  bool accept_tolerable_gap_propagation = true;
};

struct RecoveryQualityWindow {
  size_t frames = 0;
  int64_t begin_ns = 0, last_ns = 0;
  state_ikfom previous;
  // Diagnostics only: the blocking condition of the most recent rejection and
  // the window size that rejection discarded.
  const char *last_blocker = "NONE";
  size_t last_reset_frames = 0;
  double last_value = 0.;
  double last_threshold = 0.;
  void reset() { frames = 0; begin_ns = last_ns = 0; }
  bool observe(const RecoveryEstimatorContext &c, RecoveryObservationStatus status,
      ImuPropagationQuality propagation, uint64_t generation,
      const RecoveryQualityConfig &q) {
    const auto reject = [this](const char *blocker, double value = 0., double threshold = 0.) {
      last_blocker = blocker;
      last_reset_frames = frames;
      last_value = value;
      last_threshold = threshold;
      reset();
      return false;
    };
    // A skipped scan produced no observation attempt at all (deskew unusable or
    // no new frame): it cannot extend the window, but it is not evidence that
    // the candidate lost continuity, so the accepted frames are kept.
    if (status == RecoveryObservationStatus::kSkipped)
      return not_yet("OBSERVATION_SKIPPED");
    if (status != RecoveryObservationStatus::kApplied)
      return reject("OBSERVATION_REJECTED", static_cast<double>(status), 3.);
    if (propagation == ImuPropagationQuality::kNone)
      return reject("PROPAGATION_NOT_AVAILABLE", static_cast<double>(propagation), 1.);
    if (propagation == ImuPropagationQuality::kTolerableGap &&
        !q.accept_tolerable_gap_propagation)
      return reject("PROPAGATION_TOLERABLE_GAP", static_cast<double>(propagation), 1.);
    if (generation != c.source_generation) return reject("GENERATION_CHANGED");
    if (!validate_recovery_estimator(c)) return reject("CANDIDATE_INVALID");
    if (c.last_lidar_update_ns <= last_ns)
      return reject("LIDAR_UPDATE_NOT_ADVANCING", static_cast<double>(c.last_lidar_update_ns), static_cast<double>(last_ns));
    if (c.effective_observations < static_cast<size_t>(q.minimum_planes))
      return reject("TOO_FEW_PLANES", static_cast<double>(c.effective_observations), static_cast<double>(q.minimum_planes));
    if (!std::isfinite(c.residual_mean_m) || c.residual_mean_m > q.maximum_residual_m)
      return reject("RESIDUAL_TOO_LARGE", c.residual_mean_m, q.maximum_residual_m);
    if (!std::isfinite(c.geometry_ratio) || c.geometry_ratio < q.minimum_geometry_ratio)
      return reject("GEOMETRY_DEGENERATE", c.geometry_ratio, q.minimum_geometry_ratio);
    if (c.consumed_imu_time_ns < c.last_lidar_update_ns) return reject("LIDAR_UPDATE_IN_FUTURE");
    if (c.last_accepted_scan_end_ns <= 0) return reject("NO_ACCEPTED_LIDAR_OBSERVATION");
    if (c.last_accepted_scan_end_ns > c.consumed_imu_time_ns)
      return reject("LIDAR_OBSERVATION_IN_FUTURE",
          static_cast<double>(c.last_accepted_scan_end_ns), static_cast<double>(c.consumed_imu_time_ns));
    const double lidar_age_s = (c.consumed_imu_time_ns - c.last_accepted_scan_end_ns) * 1e-9;
    if (lidar_age_s > q.maximum_lidar_age_s)
      return reject("LIDAR_AGE_EXCEEDED", lidar_age_s, q.maximum_lidar_age_s);
    const auto &x = c.filter->get_x();
    const auto &P = c.filter->get_P();
    V3D gravity(x.grav[0], x.grav[1], x.grav[2]);
    Eigen::SelfAdjointEigenSolver<FastLioFilter::cov> eigen(P);
    if (!P.isApprox(P.transpose(), q.covariance_symmetry_tolerance)) return reject("COVARIANCE_ASYMMETRIC");
    if (eigen.info() != Eigen::Success || !eigen.eigenvalues().allFinite())
      return reject("COVARIANCE_EIGEN_FAILED");
    if (eigen.eigenvalues().minCoeff() < -q.covariance_psd_tolerance)
      return reject("COVARIANCE_NOT_PSD", eigen.eigenvalues().minCoeff(), -q.covariance_psd_tolerance);
    if (x.vel.norm() > q.maximum_speed_mps)
      return reject("SPEED_LIMIT", x.vel.norm(), q.maximum_speed_mps);
    if (x.bg.norm() > q.maximum_gyro_bias_radps)
      return reject("GYRO_BIAS_LIMIT", x.bg.norm(), q.maximum_gyro_bias_radps);
    if (x.ba.norm() > q.maximum_accel_bias_mps2)
      return reject("ACCEL_BIAS_LIMIT", x.ba.norm(), q.maximum_accel_bias_mps2);
    if (gravity.norm() <= 0. ||
        gravity.normalized().dot(-V3D::UnitZ()) < std::cos(q.maximum_gravity_tilt_rad))
      return reject("GRAVITY_TILT", gravity.norm(), q.maximum_gravity_tilt_rad);
    if (frames) {
      double dt = (c.last_lidar_update_ns - last_ns) * 1e-9;
      if ((x.vel - previous.vel).norm() > q.maximum_acceleration_mps2 * dt)
        return reject("ACCELERATION_JUMP", (x.vel - previous.vel).norm(), q.maximum_acceleration_mps2 * dt);
      if ((x.pos - previous.pos - .5 * (x.vel + previous.vel) * dt).norm() > q.maximum_position_error_m)
        return reject("POSITION_INCONSISTENT",
            (x.pos - previous.pos - .5 * (x.vel + previous.vel) * dt).norm(), q.maximum_position_error_m);
      if (x.rot.angularDistance(previous.rot) > q.maximum_angular_rate_radps * dt)
        return reject("ANGULAR_RATE_JUMP", x.rot.angularDistance(previous.rot), q.maximum_angular_rate_radps * dt);
    } else begin_ns = c.last_lidar_update_ns;
    previous = x;
    last_ns = c.last_lidar_update_ns;
    ++frames;
    // The window intentionally keeps accumulating while the velocity prior is
    // still untrusted; only the final acceptance requires a trusted velocity.
    if (c.speed_unverified) return not_yet("SPEED_NOT_TRUSTED");
    if (frames < static_cast<size_t>(q.minimum_frames))
      return not_yet("WAITING_FRAMES", static_cast<double>(frames), static_cast<double>(q.minimum_frames));
    if ((last_ns - begin_ns) * 1e-9 < q.minimum_span_s)
      return not_yet("WAITING_SPAN", (last_ns - begin_ns) * 1e-9, q.minimum_span_s);
    last_blocker = "NONE";
    return true;
  }

 private:
  // A not-yet-satisfied frame is not a rejection: the observation was good and
  // stays in the window; the blocker only reports what is still missing.
  bool not_yet(const char *blocker, double value = 0., double threshold = 0.) {
    last_blocker = blocker;
    last_value = value;
    last_threshold = threshold;
    return false;
  }
};

struct RecoveryCommitSnapshot {
  state_ikfom state;
  FastLioFilter::cov covariance;
  ImuRuntimeSnapshot imu;
  uint64_t generation = 0, consumed_frame = 0;
  int64_t consumed_lidar_ns = 0, last_valid_lidar_ns = 0;
};

inline RecoveryCommitSnapshot make_recovery_commit_snapshot(
    const RecoveryEstimatorContext &c, const ImuProcess &formal) {
  RecoveryCommitSnapshot s;
  s.state = c.filter->get_x(); s.covariance = c.filter->get_P();
  // Preserve formal initialization, calibration and diagnostic epoch; replace
  // the entire integration/deskew context including real boundary sample.
  s.imu = formal.export_runtime();
  s.imu.propagation = c.imu_process->propagation_context();
  s.imu.needs_initialization = false; s.imu.first_frame = false;
  s.imu.diagnostic_start = s.imu.diagnostic_end = 0.; s.imu.diagnostic_count = 0;
  s.generation = c.source_generation; s.consumed_frame = c.last_processed_frame_id;
  s.consumed_lidar_ns = c.consumed_imu_time_ns;
  s.last_valid_lidar_ns = c.last_accepted_scan_end_ns;
  return s;
}

struct RecoveryCommitCursor {
  uint64_t frame = 0;
  int64_t lidar_ns = 0, valid_lidar_ns = 0;
};
enum class RecoveryCommitFailure { kNone, kState, kCovariance, kImu };

// Caller holds the estimator callback lock and sensor queue lock. No map API is
// accepted here. Failure injection is test-only and never a ROS parameter.
inline bool commit_recovery_snapshot(const RecoveryCommitSnapshot &s,
    uint64_t current_generation, FastLioFilter &formal,
    std::shared_ptr<ImuProcess> &imu, RecoveryCommitCursor &cursor,
    RecoveryCommitFailure fail = RecoveryCommitFailure::kNone,
    const char **failure_reason = nullptr,
    int64_t maximum_lidar_age_ns = 15000000LL) {
  const auto reject = [failure_reason](const char *why) {
    if (failure_reason) *failure_reason = why;
    return false;
  };
  if (current_generation != s.generation) return reject("GENERATION_CHANGED");
  if (s.consumed_lidar_ns <= cursor.lidar_ns) return reject("CURSOR_NOT_ADVANCING");
  if (s.last_valid_lidar_ns <= 0) return reject("NO_ACCEPTED_LIDAR_OBSERVATION");
  if (s.last_valid_lidar_ns > s.consumed_lidar_ns) return reject("LIDAR_OBSERVATION_IN_FUTURE");
  if (maximum_lidar_age_ns > 0 && s.consumed_lidar_ns - s.last_valid_lidar_ns > maximum_lidar_age_ns)
    return reject("LIDAR_OBSERVATION_STALE");
  if (s.imu.propagation.integration_end_ns != s.consumed_lidar_ns)
    return reject("IMU_INTEGRATION_END_MISMATCH");
  if (!fast_lio_state_finite(s.state)) return reject("STATE_NOT_FINITE");
  if (!s.covariance.allFinite()) return reject("COVARIANCE_NOT_FINITE");
  if (!s.covariance.isApprox(s.covariance.transpose(), 1e-8)) return reject("COVARIANCE_NOT_SYMMETRIC");
  Eigen::SelfAdjointEigenSolver<FastLioFilter::cov> eigen(s.covariance);
  if (eigen.info()!=Eigen::Success || eigen.eigenvalues().minCoeff() < -1e-10)
    return reject("COVARIANCE_NOT_PSD");
  // All allocation/validation happens before touching the formal estimator.
  // A prepared processor is installed with shared_ptr::swap (noexcept).
  auto staged_imu = std::make_shared<ImuProcess>();
  staged_imu->set_extrinsic(s.state.offset_T_L_I, s.state.offset_R_L_I.toRotationMatrix());
  if (!staged_imu->load_runtime(s.imu)) return reject("IMU_RUNTIME_LOAD_FAILED");
  auto old_x = formal.get_x(); auto old_P = formal.get_P();
  auto new_x = s.state; auto new_P = s.covariance;
  try {
    if (!formal.load_initialized_state(new_x)) return reject("STATE_LOAD_REJECTED");
    if (fail == RecoveryCommitFailure::kState) throw std::runtime_error("state load");
    formal.change_P(new_P);
    if (fail == RecoveryCommitFailure::kCovariance) throw std::runtime_error("covariance load");
    if (fail == RecoveryCommitFailure::kImu) throw std::runtime_error("IMU load");
  } catch (...) {
    formal.load_initialized_state(old_x); formal.change_P(old_P);
    return reject(fail == RecoveryCommitFailure::kState ? "STATE_STAGE_FAILED_ROLLED_BACK" :
        fail == RecoveryCommitFailure::kCovariance ? "COVARIANCE_STAGE_FAILED_ROLLED_BACK" :
        fail == RecoveryCommitFailure::kImu ? "IMU_STAGE_FAILED_ROLLED_BACK" :
        "COMMIT_THROW_ROLLED_BACK");
  }
  imu.swap(staged_imu);
  cursor = {s.consumed_frame, s.consumed_lidar_ns, s.last_valid_lidar_ns};
  if (failure_reason) *failure_reason = nullptr;
  return true;
}
