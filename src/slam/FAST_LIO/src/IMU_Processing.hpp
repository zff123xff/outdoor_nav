#include <cmath>
#include <cstring>
#include <math.h>
#include <deque>
#include <mutex>
#include <thread>
#include <fstream>
#include <csignal>
#include <so3_math.h>
#include <Eigen/Eigen>
#include <common_lib.h>
#include <pcl/common/io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <condition_variable>
#include <limits>
#include <vector>
#include <Eigen/Eigenvalues>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/transforms.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "use-ikfom.hpp"
#include "imu_trajectory_history.hpp"
#include "fast_lio_state_validation.hpp"
#include "initial_odom_frame.hpp"

/// *************Preconfiguration

#define MAX_INI_COUNT (10)

// MID360 IMU output is approximately 200 Hz (about 5 ms per sample). Allow
// up to 80 ms between samples to absorb the observed delivery jitter and
// several missed samples, while still rejecting the 160 ms+ gaps seen during
// the lockout. This bound is based on IMU cadence, not the 100 ms LiDAR scan.
constexpr int64_t MID360_IMU_MAX_SAMPLE_GAP_NS = 80000000LL;
constexpr int64_t IMU_NORMAL_SAMPLE_GAP_NS = 15000000LL;
constexpr double MID360_IMU_MAX_SAMPLE_GAP_S = 0.08;
constexpr double IMU_NORMAL_SAMPLE_GAP_S = 0.015;

inline bool clip_mid360_imu_interval(int64_t sample_begin_ns, int64_t sample_end_ns,
    int64_t state_begin_ns, int64_t scan_end_ns, int64_t &from_ns, int64_t &to_ns)
{
  from_ns = std::max(sample_begin_ns, state_begin_ns);
  to_ns = std::min(sample_end_ns, scan_end_ns);
  return sample_end_ns > sample_begin_ns && to_ns > from_ns;
}

using ImuMessagePtr = sensor_msgs::msg::Imu::ConstSharedPtr;
using FastLioFilter = esekfom::esekf<state_ikfom, 12, input_ikfom>;

enum class ImuTimingStatus
{
  kNormal,
  kSmallGap,
  kWaitForImu,
  kInvalidLidar,
  kMissingLeftCoverage,
  kInvalidImuSequence,
  kTimeDiscontinuity,
  kClockReset
};

enum class ImuGapLevel { kNormal, kTolerableGap, kDiscontinuity };
enum class ImuPropagationQuality { kNone, kNormal, kTolerableGap };

class ImuDegradationGuard
{
 public:
  void configure(double max_duration_s, size_t max_frames)
  {
    max_duration_ns_ = static_cast<int64_t>(std::llround(max_duration_s * 1e9));
    max_frames_ = max_frames;
    reset();
  }
  bool note(int64_t committed_time_ns)
  {
    if (count_ == 0) begin_ns_ = committed_time_ns;
    ++count_;
    if (committed_time_ns < begin_ns_) return true;
    return count_ >= max_frames_ || committed_time_ns - begin_ns_ >= max_duration_ns_;
  }
  void reset() { begin_ns_ = 0; count_ = 0; }
  size_t count() const { return count_; }

 private:
  int64_t begin_ns_ = 0;
  int64_t max_duration_ns_ = 1000000000LL;
  size_t count_ = 0;
  size_t max_frames_ = 10;
};

inline ImuGapLevel classify_imu_gap(int64_t dt_ns,
    int64_t normal_gap_ns = IMU_NORMAL_SAMPLE_GAP_NS,
    int64_t max_tolerable_gap_ns = MID360_IMU_MAX_SAMPLE_GAP_NS)
{
  if (dt_ns <= normal_gap_ns) return ImuGapLevel::kNormal;
  return dt_ns <= max_tolerable_gap_ns ? ImuGapLevel::kTolerableGap :
      ImuGapLevel::kDiscontinuity;
}

struct ImuGapInterval
{
  int64_t sample_begin_ns = 0;
  int64_t sample_end_ns = 0;
  int64_t integration_begin_ns = 0;
  int64_t integration_end_ns = 0;
  ImuGapLevel level = ImuGapLevel::kNormal;
};

enum class ImuProcessResult
{
  kLidarReady,
  kPredictionOnly,
  kInitializing,
  kWaitForImu,
  kDropLidar,
  kTimeDiscontinuity,
  kNumericalFailure
};

struct ImuPropagationContext
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  int64_t integration_end_ns = 0;
  ImuMessagePtr last_imu;
  bool has_imu_reference = false;
  V3D mean_acc = V3D(0.0, 0.0, -1.0);
  V3D mean_gyr = V3D::Zero();
  V3D cov_acc = V3D::Constant(0.1);
  V3D cov_gyr = V3D::Constant(0.1);
  V3D cov_acc_scale = V3D::Constant(0.1);
  V3D cov_gyr_scale = V3D::Constant(0.1);
  V3D cov_bias_gyr = V3D::Constant(0.0001);
  V3D cov_bias_acc = V3D::Constant(0.0001);
  V3D angvel_last = V3D::Zero();
  V3D acc_s_last = V3D::Zero();
  int64_t boundary_time_ns = 0;
  V3D boundary_acc = V3D::Zero();
  V3D boundary_gyr = V3D::Zero();
  Eigen::Matrix<double, 12, 12> Q = process_noise_cov();
  ImuTrajectoryHistory history;
  std::deque<ImuMessagePtr> raw_imu_history;
  size_t raw_imu_history_max_samples = 256;
  int64_t normal_gap_ns = IMU_NORMAL_SAMPLE_GAP_NS;
  int64_t max_tolerable_gap_ns = MID360_IMU_MAX_SAMPLE_GAP_NS;
  // Engineering approximation used only for the unobserved portion of a
  // tolerable gap. These are continuous-time gyro/acceleration noise
  // intensities, with units (rad/s)^2/Hz and (m/s^2)^2/Hz respectively.
  // They have not been calibrated on hardware.
  double gap_gyr_noise_density_sq = 0.01;
  double gap_acc_noise_density_sq = 0.25;
};

struct ImuTimingCheckResult
{
  ImuTimingStatus status = ImuTimingStatus::kInvalidLidar;
  int64_t integration_begin_ns = 0;
  int64_t integration_end_ns = 0;
  int64_t max_sample_gap_ns = 0;
  int64_t normal_gap_ns = IMU_NORMAL_SAMPLE_GAP_NS;
  int64_t max_tolerable_gap_ns = MID360_IMU_MAX_SAMPLE_GAP_NS;
  bool propagation_valid = false;
  bool scan_timing_valid = false;
  bool deskew_coverage_valid = false;
  bool has_tolerable_gap = false;
  bool has_discontinuity = false;
  std::vector<ImuGapInterval> gap_intervals;
  std::vector<ImuGapInterval> discontinuity_intervals;
  std::deque<ImuMessagePtr> ordered_samples;
};

struct ImuPropagationResult
{
  bool success = false;
  bool numerical_failure = false;
  ImuTimingStatus status = ImuTimingStatus::kNormal;
  int64_t committed_time_ns = 0;
  int64_t max_sample_gap_ns = 0;
  ImuPropagationQuality quality = ImuPropagationQuality::kNone;
};

struct LidarDeskewResult
{
  bool success = false;
  bool lidar_usable = false;
  bool rejected_for_gap_quality = false;
  size_t valid_points = 0;
};

struct ImuProcessOutput
{
  ImuProcessResult result = ImuProcessResult::kWaitForImu;
  int64_t committed_time_ns = 0;
  bool state_advanced = false;
  bool lidar_usable = false;
  ImuPropagationQuality propagation_quality = ImuPropagationQuality::kNone;
};

inline int64_t imu_stamp_ns(const ImuMessagePtr &imu);
inline bool finite_imu_measurement(const ImuMessagePtr &imu);

inline bool interpolate_imu_measurement(const ImuMessagePtr &a, const ImuMessagePtr &b,
    int64_t time_ns, V3D &acc, V3D &gyr,
    int64_t max_tolerable_gap_ns = MID360_IMU_MAX_SAMPLE_GAP_NS)
{
  if (!finite_imu_measurement(a) || !finite_imu_measurement(b)) return false;
  const int64_t a_ns = imu_stamp_ns(a), b_ns = imu_stamp_ns(b);
  if (b_ns <= a_ns || time_ns < a_ns || time_ns > b_ns ||
      classify_imu_gap(b_ns - a_ns, IMU_NORMAL_SAMPLE_GAP_NS,
          max_tolerable_gap_ns) == ImuGapLevel::kDiscontinuity) return false;
  const double alpha = static_cast<double>(time_ns - a_ns) /
      static_cast<double>(b_ns - a_ns);
  const V3D acc_a(a->linear_acceleration.x, a->linear_acceleration.y, a->linear_acceleration.z);
  const V3D acc_b(b->linear_acceleration.x, b->linear_acceleration.y, b->linear_acceleration.z);
  const V3D gyr_a(a->angular_velocity.x, a->angular_velocity.y, a->angular_velocity.z);
  const V3D gyr_b(b->angular_velocity.x, b->angular_velocity.y, b->angular_velocity.z);
  acc = (1.0 - alpha) * acc_a + alpha * acc_b;
  gyr = (1.0 - alpha) * gyr_a + alpha * gyr_b;
  return std::isfinite(alpha) && alpha >= 0.0 && alpha <= 1.0 &&
      acc.allFinite() && gyr.allFinite();
}

inline Eigen::Matrix<double, 12, 12> compute_gap_process_noise(
    const Eigen::Matrix<double, 12, 12> &base_Q, int64_t real_interval_ns,
    int64_t integrated_interval_ns, int64_t normal_gap_ns,
    double gap_gyr_density_sq, double gap_acc_density_sq)
{
  Eigen::Matrix<double, 12, 12> Q = base_Q;
  if (real_interval_ns <= normal_gap_ns || integrated_interval_ns <= 0 ||
      real_interval_ns <= 0 || !base_Q.allFinite()) return Q;
  const long double dt = static_cast<long double>(integrated_interval_ns) * 1e-9L;
  // real_interval_ns classifies the complete pair of physical samples;
  // integrated_interval_ns is only this scan's overlap.  The equivalent
  // missing duration is partitioned in that same overlap ratio.
  const long double missing_s =
      static_cast<long double>(real_interval_ns - normal_gap_ns) * 1e-9L *
      static_cast<long double>(integrated_interval_ns) /
      static_cast<long double>(real_interval_ns);
  if (!(dt > 0.0L) || !(missing_s > 0.0L) ||
      !std::isfinite(dt) || !std::isfinite(missing_s)) return Q;
  // predict() injects dt^2 G Q G'.  Choose Q_extra so that the missing-motion
  // variance is density^2 * missing_duration. Q_extra therefore has the same
  // input-noise covariance units and is injected through the same G as Q.
  // Long-double arithmetic keeps the division stable for nanosecond clipping.
  const long double gyr_extra =
      static_cast<long double>(gap_gyr_density_sq) * missing_s / (dt * dt);
  const long double acc_extra =
      static_cast<long double>(gap_acc_density_sq) * missing_s / (dt * dt);
  if (!std::isfinite(gyr_extra) || !std::isfinite(acc_extra) ||
      gyr_extra < 0.0L || acc_extra < 0.0L ||
      gyr_extra > static_cast<long double>(std::numeric_limits<double>::max()) ||
      acc_extra > static_cast<long double>(std::numeric_limits<double>::max())) {
    Q.setConstant(std::numeric_limits<double>::quiet_NaN());
    return Q;
  }
  Q.block<3, 3>(0, 0).diagonal().array() += static_cast<double>(gyr_extra);
  Q.block<3, 3>(3, 3).diagonal().array() += static_cast<double>(acc_extra);
  return Q;
}

inline int64_t imu_stamp_ns(const ImuMessagePtr &imu)
{
  return imu ? rclcpp::Time(imu->header.stamp).nanoseconds() : 0;
}

inline int64_t measure_scan_begin_ns(const MeasureGroup &meas)
{
  return meas.lidar_beg_time_ns != 0 ? meas.lidar_beg_time_ns :
      static_cast<int64_t>(std::llround(meas.lidar_beg_time * 1e9));
}

inline int64_t measure_scan_end_ns(const MeasureGroup &meas)
{
  return meas.lidar_end_time_ns != 0 ? meas.lidar_end_time_ns :
      static_cast<int64_t>(std::llround(meas.lidar_end_time * 1e9));
}

inline bool finite_imu_measurement(const ImuMessagePtr &imu)
{
  if (!imu) return false;
  const auto &a = imu->linear_acceleration;
  const auto &g = imu->angular_velocity;
  return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z) &&
      std::isfinite(g.x) && std::isfinite(g.y) && std::isfinite(g.z);
}

inline size_t imu_samples_committed_through(
    const std::deque<ImuMessagePtr> &queue, int64_t committed_time_ns)
{
  size_t count = 0;
  while (count < queue.size() && imu_stamp_ns(queue[count]) <= committed_time_ns) ++count;
  return count;
}

inline ImuTimingCheckResult validate_mid360_imu_timing(
    const MeasureGroup &meas, const ImuPropagationContext &context,
    bool initialized, double max_sample_gap_s = MID360_IMU_MAX_SAMPLE_GAP_S,
    double normal_sample_gap_s = IMU_NORMAL_SAMPLE_GAP_S)
{
  ImuTimingCheckResult out;
  const int64_t scan_begin_ns = measure_scan_begin_ns(meas);
  const int64_t scan_end_ns = measure_scan_end_ns(meas);
  if (scan_end_ns <= scan_begin_ns) {
    out.status = ImuTimingStatus::kInvalidLidar;
    return out;
  }
  out.scan_timing_valid = true;
  out.integration_begin_ns = initialized ? context.integration_end_ns : scan_begin_ns;
  out.integration_end_ns = scan_end_ns;
  if (initialized && scan_end_ns <= context.integration_end_ns) {
    out.status = scan_end_ns < context.integration_end_ns ?
        ImuTimingStatus::kClockReset : ImuTimingStatus::kInvalidLidar;
    return out;
  }

  if (initialized && context.has_imu_reference && context.last_imu) {
    out.ordered_samples.push_back(context.last_imu);
  }
  for (const auto &imu : meas.imu) {
    if (!finite_imu_measurement(imu)) {
      out.status = ImuTimingStatus::kInvalidImuSequence;
      return out;
    }
    const int64_t stamp = imu_stamp_ns(imu);
    if (!out.ordered_samples.empty()) {
      const int64_t previous = imu_stamp_ns(out.ordered_samples.back());
      if (stamp < previous) {
        out.status = initialized && stamp < context.integration_end_ns -
            static_cast<int64_t>(MID360_IMU_MAX_SAMPLE_GAP_S * 1e9) ?
            ImuTimingStatus::kClockReset : ImuTimingStatus::kInvalidImuSequence;
        return out;
      }
      // The retained boundary sample can also be present at the head of a
      // candidate. Count it once; distinct equal-time samples are invalid.
      if (stamp == previous) {
        const auto &last = out.ordered_samples.back();
        const bool same_measurement =
            imu->linear_acceleration.x == last->linear_acceleration.x &&
            imu->linear_acceleration.y == last->linear_acceleration.y &&
            imu->linear_acceleration.z == last->linear_acceleration.z &&
            imu->angular_velocity.x == last->angular_velocity.x &&
            imu->angular_velocity.y == last->angular_velocity.y &&
            imu->angular_velocity.z == last->angular_velocity.z;
        const bool retained_boundary_duplicate = initialized && context.last_imu &&
            last == context.last_imu && out.ordered_samples.size() == 1;
        if (!same_measurement || !retained_boundary_duplicate) {
          out.status = ImuTimingStatus::kInvalidImuSequence;
          return out;
        }
        continue;
      }
    }
    out.ordered_samples.push_back(imu);
  }
  if (out.ordered_samples.empty()) {
    out.status = ImuTimingStatus::kWaitForImu;
    return out;
  }

  const int64_t first_ns = imu_stamp_ns(out.ordered_samples.front());
  if (initialized && first_ns > out.integration_begin_ns) {
    out.status = ImuTimingStatus::kMissingLeftCoverage;
    return out;
  }
  if (!initialized) out.integration_begin_ns = first_ns;
  if (first_ns > scan_end_ns) {
    out.status = ImuTimingStatus::kWaitForImu;
    return out;
  }

  int64_t max_gap_ns = 0;
  int64_t configured_gap_ns = 0;
  if (std::isfinite(max_sample_gap_s) && max_sample_gap_s > 0.0) {
    configured_gap_ns = static_cast<int64_t>(std::llround(max_sample_gap_s * 1e9));
  }
  bool end_covered = false;
  int64_t normal_gap_ns = std::isfinite(normal_sample_gap_s) && normal_sample_gap_s > 0.0 ?
      static_cast<int64_t>(std::llround(normal_sample_gap_s * 1e9)) : IMU_NORMAL_SAMPLE_GAP_NS;
  // A non-positive maximum is the legacy non-MID360 mode: timing gaps are not
  // reclassified here and propagation retains its original Q path.
  if (configured_gap_ns == 0) {
    configured_gap_ns = std::numeric_limits<int64_t>::max();
    normal_gap_ns = configured_gap_ns;
  }
  out.normal_gap_ns = normal_gap_ns;
  out.max_tolerable_gap_ns = configured_gap_ns;
  for (size_t i = 0; i < out.ordered_samples.size(); ++i) {
    const int64_t stamp = imu_stamp_ns(out.ordered_samples[i]);
    if (stamp == scan_end_ns) end_covered = true;
    if (stamp > scan_end_ns && i > 0) end_covered = true;
    if (i == 0) continue;
    const int64_t previous = imu_stamp_ns(out.ordered_samples[i - 1]);
    if (stamp <= previous) {
      out.status = ImuTimingStatus::kInvalidImuSequence;
      return out;
    }
    const int64_t begin = initialized ? out.integration_begin_ns : scan_begin_ns;
    const bool overlaps_integration = previous < scan_end_ns && stamp > begin;
    if (!overlaps_integration) continue;
    const int64_t gap_ns = stamp - previous;
    max_gap_ns = std::max(max_gap_ns, gap_ns);
    ImuGapInterval interval{previous, stamp, std::max(previous, begin),
        std::min(stamp, scan_end_ns), ImuGapLevel::kNormal};
    interval.level = classify_imu_gap(gap_ns, normal_gap_ns, configured_gap_ns);
    if (interval.level == ImuGapLevel::kTolerableGap) {
      out.has_tolerable_gap = true;
      out.gap_intervals.push_back(interval);
    } else if (interval.level == ImuGapLevel::kDiscontinuity) {
      out.has_discontinuity = true;
      out.discontinuity_intervals.push_back(interval);
    }
  }
  out.max_sample_gap_ns = max_gap_ns;
  if (out.has_discontinuity) {
    out.status = ImuTimingStatus::kTimeDiscontinuity;
    return out;
  }
  if (!end_covered) {
    out.status = ImuTimingStatus::kWaitForImu;
    return out;
  }

  out.propagation_valid = initialized ? scan_end_ns > out.integration_begin_ns : true;
  if (initialized && context.history.size() > 0 &&
      context.history.end_ns() == context.integration_end_ns &&
      scan_begin_ns < context.integration_end_ns) {
    ImuTrajectoryHistory::Node historical_pose;
    out.deskew_coverage_valid = context.history.query(scan_begin_ns, historical_pose);
  } else {
    out.deskew_coverage_valid = scan_begin_ns >= out.integration_begin_ns;
  }
  out.status = out.has_tolerable_gap ? ImuTimingStatus::kSmallGap : ImuTimingStatus::kNormal;
  return out;
}

const bool time_list(PointType &x, PointType &y) {return (x.curvature < y.curvature);};

/// *************IMU Process and undistortion
// Complete runtime state, excluding configuration extrinsics and the log stream.
struct ImuRuntimeSnapshot {
  ImuPropagationContext propagation;
  double first_lidar_time = 0., start_timestamp = -1.;
  double diagnostic_start = 0., diagnostic_end = 0.;
  size_t diagnostic_count = 0;
  int init_iterations = 1;
  bool first_frame = true, needs_initialization = true;
};

class ImuProcess
{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();
  
  void Reset();
  // void Reset(double start_timestamp, const sensor_msgs::ImuConstPtr &lastimu);
  void Reset(double start_timestamp, const sensor_msgs::msg::Imu::ConstSharedPtr &lastimu);
  void set_extrinsic(const V3D &transl, const M3D &rot);
  void set_extrinsic(const V3D &transl);
  void set_extrinsic(const MD(4,4) &T);
  void set_initial_base_mount(const V3D &translation, const M3D &rotation)
  {
    initial_base_imu_translation_ = translation;
    initial_base_imu_rotation_ = rotation;
  }
  void set_gyr_cov(const V3D &scaler);
  void set_acc_cov(const V3D &scaler);
  void set_gyr_bias_cov(const V3D &b_g);
  void set_acc_bias_cov(const V3D &b_a);
  ImuProcessOutput Process(const MeasureGroup &meas, FastLioFilter &kf_state,
                           PointCloudXYZI::Ptr pcl_un_, bool mid360_timing = false);
  ImuPropagationResult propagate_imu_to(FastLioFilter &kf_state,
      const ImuTimingCheckResult &timing, int64_t target_time_ns);
  LidarDeskewResult deskew_lidar_scan(const MeasureGroup &meas,
      const FastLioFilter &kf_state, PointCloudXYZI &pcl_out) const;
  ImuPropagationContext &propagation_context() { return propagation_context_; }
  const ImuPropagationContext &propagation_context() const { return propagation_context_; }
  ImuRuntimeSnapshot export_runtime() const {
    return {propagation_context_, first_lidar_time, start_timestamp_,
      diagnostic_imu_start_time, diagnostic_imu_end_time, diagnostic_imu_sample_count,
      init_iter_num, b_first_frame_, imu_need_init_};
  }
  // Stage all allocating copies before swapping into the live processor.
  bool load_runtime(const ImuRuntimeSnapshot &snapshot) {
    const auto &c = snapshot.propagation;
    if (!snapshot.needs_initialization &&
        (c.integration_end_ns <= 0 || c.boundary_time_ns != c.integration_end_ns ||
         !c.has_imu_reference || !finite_imu_measurement(c.last_imu) ||
         imu_stamp_ns(c.last_imu) > c.integration_end_ns ||
         c.history.end_ns() != c.integration_end_ns ||
         !c.mean_acc.allFinite() || c.mean_acc.norm() <= 0. ||
         !c.boundary_acc.allFinite() || !c.boundary_gyr.allFinite() ||
         !c.acc_s_last.allFinite() || !c.angvel_last.allFinite())) return false;
    auto staged = snapshot;
    using std::swap;
    swap(propagation_context_, staged.propagation);
    first_lidar_time = staged.first_lidar_time;
    start_timestamp_ = staged.start_timestamp;
    diagnostic_imu_start_time = staged.diagnostic_start;
    diagnostic_imu_end_time = staged.diagnostic_end;
    diagnostic_imu_sample_count = staged.diagnostic_count;
    init_iter_num = staged.init_iterations;
    b_first_frame_ = staged.first_frame;
    imu_need_init_ = staged.needs_initialization;
    return true;
  }
  int64_t integration_end_time_ns() const { return propagation_context_.integration_end_ns; }
  void set_history_limits(double seconds, size_t max_nodes)
  {
    propagation_context_.history.set_limits(seconds, max_nodes);
    propagation_context_.raw_imu_history_max_samples = std::max<size_t>(max_nodes, 2);
  }
  void set_gap_tolerance(double normal_gap_s, double max_gap_s,
                         double gyr_density_sq, double acc_density_sq)
  {
    propagation_context_.normal_gap_ns = static_cast<int64_t>(std::llround(normal_gap_s * 1e9));
    propagation_context_.max_tolerable_gap_ns = static_cast<int64_t>(std::llround(max_gap_s * 1e9));
    propagation_context_.gap_gyr_noise_density_sq = gyr_density_sq;
    propagation_context_.gap_acc_noise_density_sq = acc_density_sq;
  }
  bool align_history_to_posterior(const state_ikfom &posterior)
  {
    const bool aligned = propagation_context_.history.align_endpoint(
        posterior.rot, posterior.pos, posterior.vel);
    if (!aligned)
    {
      propagation_context_.history.clear();
      propagation_context_.raw_imu_history.clear();
    }
    return aligned;
  }
  void invalidate_history()
  {
    propagation_context_.history.clear();
    propagation_context_.raw_imu_history.clear();
  }

  ofstream fout_imu;
  double first_lidar_time = 0.;
  double diagnostic_imu_start_time = 0.0;
  double diagnostic_imu_end_time = 0.0;
  size_t diagnostic_imu_sample_count = 0;

 private:
  bool IMU_init(const MeasureGroup &meas, FastLioFilter &kf_state, int &N);
  ImuProcessOutput UndistortPcl(const MeasureGroup &meas, FastLioFilter &kf_state,
                                PointCloudXYZI &pcl_in_out, bool mid360_timing);
  ImuPropagationResult propagate_imu_interval(const ImuMessagePtr &left,
      const ImuMessagePtr &right, int64_t from_ns, int64_t to_ns,
      FastLioFilter &candidate_filter, ImuPropagationContext &candidate_context,
      ImuTrajectoryHistory::NodeDeque &new_nodes);

  ImuPropagationContext propagation_context_;
  M3D Lidar_R_wrt_IMU;
  V3D Lidar_T_wrt_IMU;
  M3D initial_base_imu_rotation_ = M3D::Identity();
  V3D initial_base_imu_translation_ = V3D::Zero();
  double start_timestamp_;
  int    init_iter_num = 1;
  bool   b_first_frame_ = true;
  bool   imu_need_init_ = true;
};

ImuProcess::ImuProcess()
    : b_first_frame_(true), imu_need_init_(true), start_timestamp_(-1)
{
  init_iter_num = 1;
  propagation_context_.Q = process_noise_cov();
  propagation_context_.mean_acc = V3D(0, 0, -1.0);
  propagation_context_.mean_gyr = V3D(0, 0, 0);
  propagation_context_.angvel_last = Zero3d;
  Lidar_T_wrt_IMU = Zero3d;
  Lidar_R_wrt_IMU = Eye3d;
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset() 
{
  // ROS_WARN("Reset ImuProcess");
  propagation_context_.mean_acc = V3D(0, 0, -1.0);
  propagation_context_.mean_gyr = V3D(0, 0, 0);
  propagation_context_.angvel_last = Zero3d;
  propagation_context_.acc_s_last.setZero();
  imu_need_init_    = true;
  start_timestamp_  = -1;
  propagation_context_.integration_end_ns = 0;
  propagation_context_.last_imu.reset();
  propagation_context_.has_imu_reference = false;
  init_iter_num     = 1;
  propagation_context_.history.clear();
  propagation_context_.raw_imu_history.clear();
}

void ImuProcess::set_extrinsic(const MD(4,4) &T)
{
  Lidar_T_wrt_IMU = T.block<3,1>(0,3);
  Lidar_R_wrt_IMU = T.block<3,3>(0,0);
}

void ImuProcess::set_extrinsic(const V3D &transl)
{
  Lidar_T_wrt_IMU = transl;
  Lidar_R_wrt_IMU.setIdentity();
}

void ImuProcess::set_extrinsic(const V3D &transl, const M3D &rot)
{
  Lidar_T_wrt_IMU = transl;
  Lidar_R_wrt_IMU = rot;
}

void ImuProcess::set_gyr_cov(const V3D &scaler)
{
  propagation_context_.cov_gyr_scale = scaler;
}

void ImuProcess::set_acc_cov(const V3D &scaler)
{
  propagation_context_.cov_acc_scale = scaler;
}

void ImuProcess::set_gyr_bias_cov(const V3D &b_g)
{
  propagation_context_.cov_bias_gyr = b_g;
}

void ImuProcess::set_acc_bias_cov(const V3D &b_a)
{
  propagation_context_.cov_bias_acc = b_a;
}

bool ImuProcess::IMU_init(const MeasureGroup &meas, FastLioFilter &kf_state, int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  
  V3D cur_acc, cur_gyr;
  
  if (b_first_frame_)
  {
    Reset();
    N = 1;
    b_first_frame_ = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    propagation_context_.mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    propagation_context_.mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    first_lidar_time = meas.lidar_beg_time;
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    propagation_context_.mean_acc += (cur_acc - propagation_context_.mean_acc) / N;
    propagation_context_.mean_gyr += (cur_gyr - propagation_context_.mean_gyr) / N;

    propagation_context_.cov_acc = propagation_context_.cov_acc * (N - 1.0) / N +
        (cur_acc - propagation_context_.mean_acc).cwiseProduct(cur_acc - propagation_context_.mean_acc) *
        (N - 1.0) / (N * N);
    propagation_context_.cov_gyr = propagation_context_.cov_gyr * (N - 1.0) / N +
        (cur_gyr - propagation_context_.mean_gyr).cwiseProduct(cur_gyr - propagation_context_.mean_gyr) *
        (N - 1.0) / (N * N);

    // cout<<"acc norm: "<<cur_acc.norm()<<" "<<mean_acc.norm()<<endl;

    N ++;
  }
  state_ikfom init_state = kf_state.get_x();

  // Cold initialization only, before the first map/pose output.
  M3D r_odom_imu;
  V3D p_odom_imu;
  if (!fast_lio_initialization::gravity_aligned_base_origin(
      propagation_context_.mean_acc, initial_base_imu_rotation_,
      initial_base_imu_translation_, r_odom_imu, p_odom_imu)) return false;
  init_state.rot = SO3(r_odom_imu);
  init_state.pos = p_odom_imu;
  init_state.grav = S2(V3D(0.0, 0.0, -G_m_s2));

  init_state.bg  = propagation_context_.mean_gyr;
  init_state.offset_T_L_I = Lidar_T_wrt_IMU;
  init_state.offset_R_L_I = Lidar_R_wrt_IMU;
  kf_state.change_x(init_state);

  esekfom::esekf<state_ikfom, 12, input_ikfom>::cov init_P = kf_state.get_P();
  init_P.setIdentity();
  init_P(6,6) = init_P(7,7) = init_P(8,8) = 0.00001;
  init_P(9,9) = init_P(10,10) = init_P(11,11) = 0.00001;
  init_P(15,15) = init_P(16,16) = init_P(17,17) = 0.0001;
  init_P(18,18) = init_P(19,19) = init_P(20,20) = 0.001;
  init_P(21,21) = init_P(22,22) = 0.00001; 
  kf_state.change_P(init_P);
  propagation_context_.last_imu = meas.imu.back();
  return true;

}

namespace {
ImuTrajectoryHistory::Node trajectory_node(int64_t time_ns, const state_ikfom &state,
    const V3D &acc, const V3D &gyr, ImuGapLevel gap = ImuGapLevel::kNormal)
{
  ImuTrajectoryHistory::Node node;
  node.time_ns = time_ns;
  node.rotation = Eigen::Quaterniond(state.rot.toRotationMatrix()).normalized();
  node.position = state.pos;
  node.velocity = state.vel;
  node.acceleration_world = acc;
  node.angular_velocity_body = gyr;
  node.interval_quality = gap == ImuGapLevel::kTolerableGap ?
      ImuTrajectoryHistory::IntervalQuality::kTolerableImuGap :
      ImuTrajectoryHistory::IntervalQuality::kNormal;
  return node;
}

template<typename Covariance>
bool symmetrize_and_check_gap_covariance(Covariance &covariance)
{
  covariance = 0.5 * (covariance + covariance.transpose()).eval();
  if (!fast_lio_covariance_finite(covariance)) return false;
  Eigen::SelfAdjointEigenSolver<Covariance> solver(covariance);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) return false;
  const double tolerance = 1e-10 * std::max(1.0, covariance.diagonal().cwiseAbs().maxCoeff());
  if (solver.eigenvalues().minCoeff() < -tolerance) return false;
  if (solver.eigenvalues().minCoeff() < 0.0) {
    covariance = solver.eigenvectors() * solver.eigenvalues().cwiseMax(0.0).asDiagonal() *
        solver.eigenvectors().transpose();
    covariance = 0.5 * (covariance + covariance.transpose()).eval();
  }
  return fast_lio_covariance_finite(covariance);
}
}  // namespace

ImuPropagationResult ImuProcess::propagate_imu_interval(
    const ImuMessagePtr &left, const ImuMessagePtr &right,
    int64_t from_ns, int64_t to_ns, FastLioFilter &candidate_filter,
    ImuPropagationContext &candidate_context,
    ImuTrajectoryHistory::NodeDeque &new_nodes)
{
  ImuPropagationResult result;
  result.committed_time_ns = candidate_context.integration_end_ns;
  const int64_t left_ns = imu_stamp_ns(left), right_ns = imu_stamp_ns(right);
  if (right_ns <= left_ns || from_ns < left_ns || to_ns > right_ns || to_ns <= from_ns)
    return result;
  const int64_t real_dt_ns = right_ns - left_ns;
  const ImuGapLevel level = classify_imu_gap(real_dt_ns,
      candidate_context.normal_gap_ns, candidate_context.max_tolerable_gap_ns);
  result.max_sample_gap_ns = real_dt_ns;
  if (level == ImuGapLevel::kDiscontinuity) {
    result.status = ImuTimingStatus::kTimeDiscontinuity;
    return result;
  }

  V3D acc_from, gyr_from, acc_to, gyr_to;
  if (!interpolate_imu_measurement(left, right, from_ns, acc_from, gyr_from,
          candidate_context.max_tolerable_gap_ns) ||
      !interpolate_imu_measurement(left, right, to_ns, acc_to, gyr_to,
          candidate_context.max_tolerable_gap_ns)) return result;
  double dt = static_cast<double>(to_ns - from_ns) * 1e-9;
  if (!std::isfinite(dt) || dt <= 0.0) return result;
  input_ikfom input{};
  input.acc = 0.5 * (acc_from + acc_to) * G_m_s2 /
      std::max(candidate_context.mean_acc.norm(), 1e-6);
  input.gyro = 0.5 * (gyr_from + gyr_to);
  auto step_Q = level == ImuGapLevel::kNormal ? candidate_context.Q :
      compute_gap_process_noise(candidate_context.Q, real_dt_ns, to_ns - from_ns,
          candidate_context.normal_gap_ns,
          candidate_context.gap_gyr_noise_density_sq,
          candidate_context.gap_acc_noise_density_sq);
  if (!step_Q.allFinite()) {
    result.numerical_failure = true;
    return result;
  }
  candidate_filter.predict(dt, step_Q, input);
  const state_ikfom state = candidate_filter.get_x();
  auto covariance = candidate_filter.get_P();
  if (level == ImuGapLevel::kTolerableGap) {
    if (!symmetrize_and_check_gap_covariance(covariance)) {
      result.numerical_failure = true;
      return result;
    }
    candidate_filter.change_P(covariance);
  }
  if (!fast_lio_state_finite(state) || !fast_lio_covariance_finite(covariance)) {
    result.numerical_failure = true;
    return result;
  }
  candidate_context.angvel_last = input.gyro - state.bg;
  candidate_context.acc_s_last = state.rot * (input.acc - state.ba);
  for (int axis = 0; axis < 3; ++axis)
    candidate_context.acc_s_last[axis] += state.grav[axis];
  new_nodes.push_back(trajectory_node(to_ns, state, candidate_context.acc_s_last,
      candidate_context.angvel_last, level));
  candidate_context.boundary_time_ns = to_ns;
  candidate_context.boundary_acc = acc_to;
  candidate_context.boundary_gyr = gyr_to;
  candidate_context.integration_end_ns = to_ns;
  result.success = true;
  result.status = level == ImuGapLevel::kTolerableGap ?
      ImuTimingStatus::kSmallGap : ImuTimingStatus::kNormal;
  result.quality = level == ImuGapLevel::kTolerableGap ?
      ImuPropagationQuality::kTolerableGap : ImuPropagationQuality::kNormal;
  result.committed_time_ns = to_ns;
  return result;
}

ImuPropagationResult ImuProcess::propagate_imu_to(
    FastLioFilter &kf_state, const ImuTimingCheckResult &timing, int64_t target_time_ns)
{
  ImuPropagationResult result;
  result.status = timing.status;
  result.committed_time_ns = propagation_context_.integration_end_ns;
  result.max_sample_gap_ns = timing.max_sample_gap_ns;
  if (!timing.propagation_valid || target_time_ns != timing.integration_end_ns ||
      target_time_ns <= propagation_context_.integration_end_ns ||
      timing.ordered_samples.size() < 2) return result;

  FastLioFilter staged_filter = kf_state;
  ImuPropagationContext staged = propagation_context_;
  staged.normal_gap_ns = timing.normal_gap_ns;
  staged.max_tolerable_gap_ns = timing.max_tolerable_gap_ns;
  staged.Q.block<3, 3>(0, 0).diagonal() = staged.cov_gyr;
  staged.Q.block<3, 3>(3, 3).diagonal() = staged.cov_acc;
  staged.Q.block<3, 3>(6, 6).diagonal() = staged.cov_bias_gyr;
  staged.Q.block<3, 3>(9, 9).diagonal() = staged.cov_bias_acc;

  ImuTrajectoryHistory::NodeDeque new_nodes;
  new_nodes.push_back(trajectory_node(staged.integration_end_ns, staged_filter.get_x(),
      staged.acc_s_last, staged.angvel_last));
  bool reached_target = false;
  ImuPropagationQuality quality = ImuPropagationQuality::kNormal;
  for (size_t i = 1; i < timing.ordered_samples.size(); ++i) {
    const auto &left = timing.ordered_samples[i - 1];
    const auto &right = timing.ordered_samples[i];
    int64_t from_ns = 0, to_ns = 0;
    if (!clip_mid360_imu_interval(imu_stamp_ns(left), imu_stamp_ns(right),
        staged.integration_end_ns, target_time_ns, from_ns, to_ns)) continue;
    const auto interval = propagate_imu_interval(left, right, from_ns, to_ns,
        staged_filter, staged, new_nodes);
    if (!interval.success) {
      result.numerical_failure = interval.numerical_failure;
      result.status = interval.status;
      return result;
    }
    if (interval.quality == ImuPropagationQuality::kTolerableGap)
      quality = ImuPropagationQuality::kTolerableGap;
    reached_target = to_ns == target_time_ns;
  }
  if (!reached_target || !staged.history.append_batch(new_nodes)) return result;

  for (const auto &imu : timing.ordered_samples) {
    const int64_t stamp_ns = imu_stamp_ns(imu);
    if (stamp_ns <= target_time_ns) staged.last_imu = imu;
    if (staged.raw_imu_history.empty() ||
        stamp_ns > imu_stamp_ns(staged.raw_imu_history.back()))
      staged.raw_imu_history.push_back(imu);
    if (stamp_ns > target_time_ns) break;
  }
  while (staged.raw_imu_history.size() > staged.raw_imu_history_max_samples)
    staged.raw_imu_history.pop_front();
  staged.has_imu_reference = static_cast<bool>(staged.last_imu);
  state_ikfom committed_state = staged_filter.get_x();
  auto committed_covariance = staged_filter.get_P();
  if (!fast_lio_state_finite(committed_state) ||
      !fast_lio_covariance_finite(committed_covariance)) {
    result.numerical_failure = true;
    return result;
  }
  kf_state.change_x(committed_state);
  kf_state.change_P(committed_covariance);
  propagation_context_ = std::move(staged);
  result.success = true;
  result.status = quality == ImuPropagationQuality::kTolerableGap ?
      ImuTimingStatus::kSmallGap : ImuTimingStatus::kNormal;
  result.quality = quality;
  result.committed_time_ns = target_time_ns;
  return result;
}

LidarDeskewResult ImuProcess::deskew_lidar_scan(
    const MeasureGroup &meas, const FastLioFilter &kf_state, PointCloudXYZI &pcl_out) const
{
  LidarDeskewResult result;
  pcl_out.clear();
  if (!meas.lidar) return result;
  const int64_t scan_begin_ns = measure_scan_begin_ns(meas);
  const int64_t scan_end_ns = measure_scan_end_ns(meas);
  ImuTrajectoryHistory::Node end_pose;
  if (!propagation_context_.history.query(scan_end_ns, end_pose)) return result;

  const state_ikfom state = kf_state.get_x();
  pcl_out.reserve(meas.lidar->size());
  for (auto point : meas.lidar->points) {
    const double offset_ms = static_cast<double>(point.curvature);
    if (!std::isfinite(offset_ms) || offset_ms < 0.0) continue;
    const int64_t point_ns = scan_begin_ns +
        static_cast<int64_t>(std::llround(offset_ms * 1e6));
    if (point_ns > scan_end_ns) continue;
    ImuTrajectoryHistory::Node point_pose;
    if (!propagation_context_.history.query(point_ns, point_pose)) continue;
    bool crosses_tolerable_gap = false;
    if (!propagation_context_.history.interval_is_reliable(
            point_ns, scan_end_ns, crosses_tolerable_gap)) continue;
    // The current point-to-plane update has no per-point covariance input.
    // Conservatively omit points whose compensation path crosses a gap rather
    // than pretending the interpolated motion has normal confidence.
    if (crosses_tolerable_gap) {
      result.rejected_for_gap_quality = true;
      continue;
    }
    const V3D lidar_point(point.x, point.y, point.z);
    const V3D point_world = point_pose.rotation *
        (state.offset_R_L_I * lidar_point + state.offset_T_L_I) + point_pose.position;
    const V3D point_end = state.offset_R_L_I.conjugate() *
        (end_pose.rotation.conjugate() * (point_world - end_pose.position) - state.offset_T_L_I);
    if (!point_end.allFinite()) continue;
    point.x = point_end.x(); point.y = point_end.y(); point.z = point_end.z();
    pcl_out.push_back(point);
  }
  result.success = true;
  result.valid_points = pcl_out.size();
  result.lidar_usable = pcl_out.size() >= NUM_MATCH_POINTS;
  return result;
}

ImuProcessOutput ImuProcess::UndistortPcl(const MeasureGroup &meas,
    FastLioFilter &kf_state, PointCloudXYZI &pcl_out, bool mid360_timing)
{
  ImuProcessOutput out;
  pcl_out.clear();
  const auto timing = validate_mid360_imu_timing(meas, propagation_context_, true,
      mid360_timing ? static_cast<double>(propagation_context_.max_tolerable_gap_ns) * 1e-9 : 0.0,
      static_cast<double>(propagation_context_.normal_gap_ns) * 1e-9);
  if (timing.status == ImuTimingStatus::kWaitForImu) return out;
  if (timing.status == ImuTimingStatus::kTimeDiscontinuity ||
      timing.status == ImuTimingStatus::kClockReset ||
      timing.status == ImuTimingStatus::kMissingLeftCoverage) {
    out.result = ImuProcessResult::kTimeDiscontinuity;
    return out;
  }
  if (!timing.propagation_valid) {
    out.result = ImuProcessResult::kDropLidar;
    return out;
  }
  const auto propagated = propagate_imu_to(kf_state, timing, timing.integration_end_ns);
  if (!propagated.success) {
    out.result = propagated.numerical_failure ? ImuProcessResult::kNumericalFailure :
        ImuProcessResult::kTimeDiscontinuity;
    return out;
  }
  out.committed_time_ns = propagated.committed_time_ns;
  out.state_advanced = true;
  out.propagation_quality = propagated.quality;
  const auto deskew = deskew_lidar_scan(meas, kf_state, pcl_out);
  out.lidar_usable = deskew.success && deskew.lidar_usable;
  out.result = out.lidar_usable ? ImuProcessResult::kLidarReady :
      ImuProcessResult::kPredictionOnly;
  return out;
}

ImuProcessOutput ImuProcess::Process(const MeasureGroup &meas,
    FastLioFilter &kf_state, PointCloudXYZI::Ptr pcl_out, bool mid360_timing)
{
  ImuProcessOutput out;
  pcl_out->clear();
  if (!meas.lidar) {
    out.result = ImuProcessResult::kDropLidar;
    return out;
  }
  if (meas.imu.empty()) return out;

  if (imu_need_init_) {
    MeasureGroup init_meas = meas;
    const int64_t scan_end_ns = measure_scan_end_ns(meas);
    while (!init_meas.imu.empty() && imu_stamp_ns(init_meas.imu.back()) > scan_end_ns)
      init_meas.imu.pop_back();
    if (init_meas.imu.empty()) {
      out.result = ImuProcessResult::kDropLidar;
      return out;
    }
    if (!IMU_init(init_meas, kf_state, init_iter_num)) {
      Reset();
      b_first_frame_ = true;
      out.result = ImuProcessResult::kDropLidar;
      RCLCPP_WARN(rclcpp::get_logger("fast_lio.initialization"),
          "Cannot initialize gravity-aligned base origin: invalid gravity or vertical forward axis");
      return out;
    }
    propagation_context_.last_imu = init_meas.imu.back();
    propagation_context_.has_imu_reference = true;
    propagation_context_.integration_end_ns = imu_stamp_ns(propagation_context_.last_imu);
    propagation_context_.boundary_time_ns = propagation_context_.integration_end_ns;
    const auto &a = propagation_context_.last_imu->linear_acceleration;
    const auto &g = propagation_context_.last_imu->angular_velocity;
    propagation_context_.boundary_acc = V3D(a.x, a.y, a.z);
    propagation_context_.boundary_gyr = V3D(g.x, g.y, g.z);
    out.result = ImuProcessResult::kInitializing;
    out.committed_time_ns = propagation_context_.integration_end_ns;
    out.state_advanced = true;
    out.propagation_quality = ImuPropagationQuality::kNormal;
    if (init_iter_num > MAX_INI_COUNT) {
      propagation_context_.cov_acc *= std::pow(
          G_m_s2 / std::max(propagation_context_.mean_acc.norm(), 1e-6), 2);
      imu_need_init_ = false;
      propagation_context_.cov_acc = propagation_context_.cov_acc_scale;
      propagation_context_.cov_gyr = propagation_context_.cov_gyr_scale;
      const auto initialized = kf_state.get_x();
      RCLCPP_INFO(rclcpp::get_logger("fast_lio.initialization"),
          "[ODOM_ORIGIN] datum=initial_base_link imu_position=(%.6f,%.6f,%.6f) z=gravity_up x=base_forward_horizontal",
          initialized.pos(0), initialized.pos(1), initialized.pos(2));
      std::cout << "IMU Initial Done" << std::endl;
      fout_imu.open(DEBUG_FILE_DIR("imu.txt"), ios::out);
    }
    return out;
  }
  return UndistortPcl(meas, kf_state, *pcl_out, mid360_timing);
}
