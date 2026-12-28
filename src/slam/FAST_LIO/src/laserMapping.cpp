// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <chrono>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <rclcpp/rclcpp.hpp>
#include "nav_stage_probe.hpp"
#include "latest_worker.hpp"
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include "geometry_observability.hpp"
#include "IMU_Processing.hpp"
#include "fast_lio_state_validation.hpp"
#include "recovery_data.hpp"
#include "recovery_estimator.hpp"
#include "recovery_commit.hpp"
#include "recovery_watchdog.hpp"
#include "lidar_backlog.hpp"
#include "scheduler_mailbox.hpp"
#include <variant>
#include <type_traits>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include "dynamic_map_clear.hpp"
#include "runtime_debug_stream.hpp"
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include "fast_lio/msg/imu_propagation_seed.hpp"
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

std::vector<float> res_last;
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;
double mid360_sync_wait_timeout_s = 0.5;

mutex mtx_buffer;
// Lock order: estimator callbacks, then sensor buffers. Both are owned by
// the default mutually-exclusive callback group. Ingress/preview mailboxes
// never acquire either mutex and never hold a lock while invoking callbacks.
std::mutex estimator_callback_mutex;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
int64_t last_timestamp_lidar_ns = 0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
std::vector<uint8_t> point_selected_surf;
std::vector<uint8_t> point_match_candidate;
std::vector<uint8_t> point_match_filter_reason;
size_t match_candidate_count = 0;
size_t match_rejected_neighbor_count = 0;
size_t match_rejected_distance_count = 0;
size_t match_rejected_plane_count = 0;
size_t match_rejected_residual_count = 0;
size_t valid_plane_count = 0;
bool   lidar_pushed, flg_first_scan = true, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;
bool    is_first_lidar = true;
std::atomic_bool lio_diagnostics_enabled{false};
enum class LioRunState
{
    kInitializing,
    kRunning,
    kDegraded,
    kWaitingForSync,
    kRecovering,
    // Terminal state of one fault: recovery cannot proceed with the collected
    // data or the available priors. Explicitly reported, never silently normal.
    kRecoveryBlocked
};

LioRunState lio_run_state{LioRunState::kInitializing};
bool localization_usable{false};
struct RawLidarTiming {
    uint64_t frame_id = 0;
    int64_t stamp_ns = 0;
    int64_t point_time_min_offset_ns = 0;
    int64_t point_time_max_offset_ns = 0;
    uint64_t point_count = 0;
};
struct LidarFrameDiagnostics {
    uint64_t frame_id = 0;
    int64_t lidar_timestamp_ns = 0;
    size_t raw_point_count = 0;
    size_t downsampled_point_count = 0;
    size_t map_size = 0;
    size_t match_candidate_count = 0;
    size_t valid_plane_count = 0;
    size_t effective_measurement_count = 0;
    size_t rejected_neighbor_count = 0;
    size_t rejected_distance_count = 0;
    size_t rejected_plane_count = 0;
    size_t rejected_residual_count = 0;
    size_t match_callback_count = 0;
    size_t points_entered_match_loop = 0;
    size_t points_skipped_before_search = 0;
    size_t cached_neighbors_reused = 0;
    size_t nearest_search_calls = 0;
    size_t nearest_search_empty = 0;
    size_t nearest_search_returned_points = 0;
    size_t nearest_search_insufficient_neighbors = 0;
    size_t nearest_search_distance_rejected = 0;
    size_t unmatched_points_unclassified = 0;
    size_t matching_not_converged_callbacks = 0;
    bool ekf_update_applied = false;
    bool state_finite_before = false;
    bool state_finite_after = false;
    bool covariance_finite_before = false;
    bool covariance_finite_after = false;
    std::string state_bad_before;
    std::string state_bad_after;
    std::string covariance_bad_before;
    std::string covariance_bad_after;
};
LidarFrameDiagnostics lidar_frame_diagnostics;
struct MatchSearchDiagnostics {
    size_t callback_count = 0;
    size_t points_entered_match_loop = 0;
    size_t points_skipped_before_search = 0;
    size_t cached_neighbors_reused = 0;
    size_t nearest_search_calls = 0;
    size_t nearest_search_empty = 0;
    size_t nearest_search_returned_points = 0;
    size_t nearest_search_insufficient_neighbors = 0;
    size_t nearest_search_distance_rejected = 0;
    size_t unmatched_points_unclassified = 0;
    size_t matching_not_converged_callbacks = 0;
};
MatchSearchDiagnostics match_search_diagnostics;
struct MatchIterationDiagnostic {
    size_t iteration = 0;
    bool converge = false;
    size_t nearest_search_calls = 0;
    size_t cached_neighbors_reused = 0;
    size_t skipped_without_cache = 0;
    size_t match_candidate_count = 0;
    size_t effective_measurement_count = 0;
    bool update_applied = false;
};
std::vector<MatchIterationDiagnostic> match_iteration_diagnostics;
size_t match_iteration_index = 0;
std::deque<RawLidarTiming> raw_lidar_timing_buffer;
RawLidarTiming current_raw_lidar_timing;
RecoveryDataContext<PointCloudXYZI> recovery_context;
LastValidEstimatorSnapshot last_valid_estimator_snapshot;
LastValidEstimatorSnapshot last_finite_propagation_snapshot;
RecoveryEstimatorContext recovery_candidate;
RecoveryPriorConfig recovery_prior_config;
RecoveryQualityConfig recovery_quality_config;
RecoveryObservationConfig recovery_observation_config;
RecoveryQualityWindow recovery_quality_window;
RecoveryCommitCursor recovery_commit_cursor;
double recovery_candidate_wait_timeout_s = 0.5;
double recovery_imu_history_duration_s = 0.5;
size_t recovery_imu_history_max_nodes = 256;
double recovery_imu_normal_gap_s = 0.015;
double recovery_imu_max_gap_s = 0.080;
double recovery_gap_gyr_noise_density_sq = 0.01;
double recovery_gap_acc_noise_density_sq = 0.25;
// Deprecated: recovery collection uses the same hard bound as propagation
// (imu_gap.max_tolerable_gap_s). Kept declared so an old parameter file fails
// loudly through the startup check instead of silently re-tightening the gate.
double recovery_max_imu_gap_s = 0.080;
double recovery_required_duration_s = 0.5;
int recovery_required_frames = 5;
RecoveryWatchdog recovery_watchdog;
size_t recovery_attempt_retries = 0;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;
string odom_frame_id = "odom";
string body_frame_id = "imu_link";

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

// ---------------------------------------------------------------------------
// [IMU_RECOVERY] diagnostics. Logging only: no estimator, cursor, threshold or
// state-machine decision is taken here. All timers use the monotonic clock;
// sensor values are always reported in their own message-time domain and every
// field name carries its unit.
// ---------------------------------------------------------------------------
namespace recovery_diag {

inline int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline double to_ms(int64_t ns) { return static_cast<double>(ns) * 1e-6; }

inline rclcpp::Logger logger() { return rclcpp::get_logger("fast_lio.recovery"); }

struct Counters
{
  uint64_t attempt_id = 0;
  uint64_t gap_generation = 0;
  uint64_t sequence_generation_seen = 0;
  int64_t attempt_start_wall_ns = 0;
  int64_t state_enter_wall_ns = 0;
  int64_t phase_enter_wall_ns = 0;
  const char *phase = "IDLE";
  int64_t last_summary_wall_ns = 0;
  int64_t last_warn_wall_ns = 0;
  const char *last_warn_key = "";
  int64_t last_debug_wall_ns = 0;
  size_t scans_collected = 0;
  size_t scans_propagated = 0;
  size_t match_ok = 0;
  size_t match_rejected = 0;
  size_t posterior_rejected = 0;
  size_t validation_rejections = 0;
  size_t validation_frames = 0;
  size_t skipped_scans = 0;
  size_t candidate_builds = 0;
  size_t candidate_discards = 0;
  size_t commits = 0;
  int64_t last_commit_wall_ns = 0;
  const char *observation_stage = "NONE";
  const char *validation_blocker = "NONE";
  double validation_value = 0.;
  double validation_threshold = 0.;
  bool speed_trusted = false;
  // Post-commit verification of the resumed normal chain.
  bool post_pending = false;
  bool post_propagation_done = false;
  bool post_lidar_update_done = false;
  bool post_map_update_done = false;
  bool post_odom_done = false;
  int64_t post_commit_wall_ns = 0;
  int64_t last_post_warn_wall_ns = 0;
};

inline Counters &counters()
{
  static Counters value;
  return value;
}

inline const char *run_state_name(LioRunState state)
{
  switch (state) {
    case LioRunState::kInitializing: return "NORMAL_INITIALIZING";
    case LioRunState::kRunning: return "NORMAL";
    case LioRunState::kDegraded: return "NORMAL_DEGRADED";
    case LioRunState::kWaitingForSync: return "WAITING_DATA";
    case LioRunState::kRecovering: return "RECOVERING";
    case LioRunState::kRecoveryBlocked: return "BLOCKED";
  }
  return "UNKNOWN";
}

inline const char *timing_status_name(ImuTimingStatus status)
{
  switch (status) {
    case ImuTimingStatus::kNormal: return "NORMAL";
    case ImuTimingStatus::kSmallGap: return "TOLERABLE_GAP";
    case ImuTimingStatus::kWaitForImu: return "WAIT_FOR_IMU";
    case ImuTimingStatus::kInvalidLidar: return "INVALID_LIDAR";
    case ImuTimingStatus::kMissingLeftCoverage: return "MISSING_LEFT_COVERAGE";
    case ImuTimingStatus::kInvalidImuSequence: return "INVALID_IMU_SEQUENCE";
    case ImuTimingStatus::kTimeDiscontinuity: return "TIME_DISCONTINUITY";
    case ImuTimingStatus::kClockReset: return "CLOCK_RESET";
  }
  return "UNKNOWN";
}

inline const char *observation_status_name(RecoveryObservationStatus status)
{
  switch (status) {
    case RecoveryObservationStatus::kSkipped: return "SKIPPED";
    case RecoveryObservationStatus::kMatchRejected: return "MATCH_REJECTED";
    case RecoveryObservationStatus::kPosteriorRejected: return "POSTERIOR_REJECTED";
    case RecoveryObservationStatus::kApplied: return "APPLIED";
  }
  return "UNKNOWN";
}

inline void set_phase(const char *phase)
{
  Counters &c = counters();
  c.phase = phase;
  c.phase_enter_wall_ns = now_ns();
}

// Worker-visible epoch invalidates pending authoritative observations at the
// actual recovery state transition, even if recovery logging subsequently stalls.
static std::atomic<uint64_t> body_observation_epoch{0};
inline void set_run_state(LioRunState next, const char *reason)
{
  Counters &c = counters();
  const LioRunState previous = lio_run_state;
  if (previous == next) return;
  const int64_t now = now_ns();
  const double since_fault_ms = c.attempt_start_wall_ns != 0 ? to_ms(now - c.attempt_start_wall_ns) : 0.;
  const double in_state_ms = c.state_enter_wall_ns != 0 ? to_ms(now - c.state_enter_wall_ns) : 0.;
  body_observation_epoch.fetch_add(1, std::memory_order_release);
  lio_run_state = next;
  c.state_enter_wall_ns = now;
  c.phase_enter_wall_ns = now;
  if (next == LioRunState::kRecoveryBlocked) {
    RCLCPP_ERROR(logger(),
        "[IMU_RECOVERY][STATE] attempt=%llu generation=%llu from=%s to=%s reason=%s fault_ms=%.0f — recovery abandoned for this fault; estimator and map are frozen, restart the node or clear the fault",
        static_cast<unsigned long long>(c.attempt_id), static_cast<unsigned long long>(c.gap_generation),
        run_state_name(previous), run_state_name(next), reason, since_fault_ms);
  } else if (next == LioRunState::kWaitingForSync || next == LioRunState::kRecovering) {
    RCLCPP_INFO(logger(),
        "[IMU_RECOVERY][STATE] attempt=%llu generation=%llu from=%s to=%s reason=%s since_fault_ms=%.1f prev_state_ms=%.1f",
        static_cast<unsigned long long>(c.attempt_id), static_cast<unsigned long long>(c.gap_generation),
        run_state_name(previous), run_state_name(next), reason, since_fault_ms, in_state_ms);
  } else {
    RCLCPP_INFO(logger(),
        "[IMU_RECOVERY][STATE] attempt=%llu generation=%llu from=%s to=%s reason=%s recovery_ms=%.1f commits=%zu",
        static_cast<unsigned long long>(c.attempt_id), static_cast<unsigned long long>(c.gap_generation),
        run_state_name(previous), run_state_name(next), reason, since_fault_ms, c.commits);
  }
}

// Rate-limited WARN: the first occurrence of a key is always printed, repeats
// are limited to one per interval. Never called from the IMU callback.
inline void warn_throttled(const char *key, int64_t interval_ns, const char *format, ...)
{
  Counters &c = counters();
  const int64_t now = now_ns();
  const bool same_key = std::strcmp(c.last_warn_key, key) == 0;
  if (same_key && now - c.last_warn_wall_ns < interval_ns) return;
  c.last_warn_key = key;
  c.last_warn_wall_ns = now;
  char buffer[1024];
  va_list args;
  va_start(args, format);
  std::vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  RCLCPP_WARN(logger(), "%s", buffer);
}

// Caller must hold mtx_buffer. Condenses the collector state into one blocker.
inline const char *waiting_blocker(std::chrono::steady_clock::time_point now)
{
  const auto &ctx = recovery_context;
  const int64_t now_ns_value = std::chrono::duration_cast<std::chrono::nanoseconds>(
      now.time_since_epoch()).count();
  const int64_t timeout_ns = static_cast<int64_t>(recovery_candidate_wait_timeout_s * 1e9);
  if (ctx.received_imu.empty()) return "IMU_STREAM_EMPTY";
  if (ctx.candidate_wait_started) return "IMU_END_COVERAGE_PENDING";
  if (!ctx.received_lidar.empty()) return "SCAN_AWAITING_IMU_COVERAGE";
  if (ctx.valid_frame_count < ctx.required_valid_frames) return "NEED_MORE_VALID_FRAMES";
  if (ctx.valid_end_ns - ctx.valid_begin_ns < ctx.required_duration_ns) return "NEED_MORE_VALID_SPAN";
  if (!ctx.validate()) return "CONTINUOUS_WINDOW_INVALID";
  const bool imu_fresh = ctx.last_imu_receive_wall_time != std::chrono::steady_clock::time_point{} &&
      now - ctx.last_imu_receive_wall_time <= ctx.wait_timeout;
  const bool lidar_fresh = ctx.last_lidar_receive_wall_time != std::chrono::steady_clock::time_point{} &&
      now - ctx.last_lidar_receive_wall_time <= ctx.wait_timeout;
  if (!imu_fresh) return "IMU_STREAM_STALE";
  if (!lidar_fresh) return "LIDAR_STREAM_STALE";
  if (ctx.valid_end_ns <= 0) return "NO_VALIDATED_SPAN";
  (void)now_ns_value; (void)timeout_ns;
  return "READY_FOR_CANDIDATE";
}

inline void log_progress(bool force)
{
  Counters &c = counters();
  if (lio_run_state == LioRunState::kRunning) {
    if (!c.post_pending) return;
    const int64_t now = now_ns();
    if (!force && now - c.last_summary_wall_ns < 1000000000LL) return;
    c.last_summary_wall_ns = now;
    std::lock_guard<std::mutex> lock(mtx_buffer);
    RCLCPP_INFO(logger(),
        "[IMU_RECOVERY][PROGRESS] attempt=%llu state=POST_RECOVERY post_ms=%.0f first_propagation=%d first_lidar_update=%d first_map_update=%d first_odom=%d lidar_queue=%zu imu_queue=%zu formal_integration_ns=%lld last_lidar_stamp_ns=%lld pending_scans=%lld",
        static_cast<unsigned long long>(c.attempt_id),
        to_ms(now - c.post_commit_wall_ns),
        c.post_propagation_done ? 1 : 0, c.post_lidar_update_done ? 1 : 0,
        c.post_map_update_done ? 1 : 0, c.post_odom_done ? 1 : 0,
        lidar_buffer.size(), imu_buffer.size(),
        static_cast<long long>(p_imu->integration_end_time_ns()),
        static_cast<long long>(last_timestamp_lidar_ns),
        static_cast<long long>(last_timestamp_lidar_ns -
            static_cast<int64_t>(p_imu->integration_end_time_ns())));
    if (now - c.post_commit_wall_ns > 1000000000LL && !c.post_propagation_done) {
      if (!force && now - c.last_post_warn_wall_ns < 1000000000LL) return;
      c.last_post_warn_wall_ns = now;
      const char *blocker = lidar_buffer.empty() ?
          (imu_buffer.empty() ? "NO_IMU_AFTER_COMMIT" : "NO_LIDAR_AFTER_COMMIT") :
          (imu_buffer.empty() ? "NO_IMU_AFTER_COMMIT" : "SCAN_NOT_PROCESSED");
      RCLCPP_WARN(logger(),
          "[IMU_RECOVERY][POST_RECOVERY] attempt=%llu blocker=%s post_ms=%.0f lidar_queue=%zu imu_queue=%zu formal_integration_ns=%lld lidar_stamp_ns=%lld",
          static_cast<unsigned long long>(c.attempt_id), blocker,
          to_ms(now - c.post_commit_wall_ns), lidar_buffer.size(), imu_buffer.size(),
          static_cast<long long>(p_imu->integration_end_time_ns()),
          static_cast<long long>(last_timestamp_lidar_ns));
    }
    return;
  }
  if (lio_run_state == LioRunState::kRecoveryBlocked) return;  // blocked handler logs on its own
  if (lio_run_state != LioRunState::kWaitingForSync && lio_run_state != LioRunState::kRecovering) return;
  const int64_t now = now_ns();
  if (!force && now - c.last_summary_wall_ns < 1000000000LL) return;
  c.last_summary_wall_ns = now;
  std::lock_guard<std::mutex> lock(mtx_buffer);
  const char *blocker = lio_run_state == LioRunState::kWaitingForSync ?
      waiting_blocker(std::chrono::steady_clock::now()) : "CANDIDATE_PROCESSING";
  const int64_t imu_first_ns = recovery_context.received_imu.empty() ? 0 :
      recovery_stamp_ns(recovery_context.received_imu.front()->header.stamp);
  const int64_t imu_last_ns = recovery_context.received_imu.empty() ? 0 :
      recovery_stamp_ns(recovery_context.received_imu.back()->header.stamp);
  const double valid_span_s = (recovery_context.valid_end_ns - recovery_context.valid_begin_ns) * 1e-9;
  RCLCPP_INFO(logger(),
      "[IMU_RECOVERY][PROGRESS] attempt=%llu generation=%llu state=%s phase=%s fault_ms=%.0f state_ms=%.0f phase_ms=%.0f retries=%zu/%zu no_progress_ms=%.0f imu_queue=%zu lidar_queue=%zu validated_frames=%zu/%zu validated_span_s=%.3f/%.3f imu_first_ns=%lld imu_last_ns=%lld formal_integration_ns=%lld candidate_integration_ns=%lld candidate_initialized=%d propagated_scans=%zu match_ok=%zu match_fail=%zu posterior_fail=%zu validation_frames=%zu/%d validation_blocker=%s observation_stage=%s speed_trusted=%d blocker=%s",
      static_cast<unsigned long long>(c.attempt_id), static_cast<unsigned long long>(c.gap_generation),
      run_state_name(lio_run_state), c.phase,
      c.attempt_start_wall_ns != 0 ? to_ms(now - c.attempt_start_wall_ns) : 0.,
      c.state_enter_wall_ns != 0 ? to_ms(now - c.state_enter_wall_ns) : 0.,
      c.phase_enter_wall_ns != 0 ? to_ms(now - c.phase_enter_wall_ns) : 0.,
      recovery_watchdog.retries(), recovery_watchdog.max_retries(),
      recovery_watchdog.last_progress_ns() != 0
          ? to_ms(now - recovery_watchdog.last_progress_ns()) : 0.,
      recovery_context.received_imu.size(), recovery_context.received_lidar.size(),
      recovery_context.valid_frame_count, recovery_context.required_valid_frames,
      valid_span_s, static_cast<double>(recovery_context.required_duration_ns) * 1e-9,
      static_cast<long long>(imu_first_ns), static_cast<long long>(imu_last_ns),
      static_cast<long long>(p_imu->integration_end_time_ns()),
      static_cast<long long>(recovery_candidate.consumed_imu_time_ns),
      recovery_candidate.initialized ? 1 : 0, c.scans_propagated,
      c.match_ok, c.match_rejected, c.posterior_rejected,
      recovery_quality_window.frames, recovery_quality_config.minimum_frames,
      c.validation_blocker, c.observation_stage, c.speed_trusted ? 1 : 0, blocker);
}

// Post-commit chain verification. Each stage logs exactly once.
inline void note_post(const char *stage)
{
  Counters &c = counters();
  if (!c.post_pending) return;
  bool *flag = nullptr;
  if (std::strcmp(stage, "PROPAGATION") == 0) flag = &c.post_propagation_done;
  else if (std::strcmp(stage, "LIDAR_UPDATE") == 0) flag = &c.post_lidar_update_done;
  else if (std::strcmp(stage, "MAP_UPDATE") == 0) flag = &c.post_map_update_done;
  else if (std::strcmp(stage, "ODOM") == 0) flag = &c.post_odom_done;
  if (!flag || *flag) return;
  *flag = true;
  const int64_t now = now_ns();
  RCLCPP_INFO(logger(),
      "[IMU_RECOVERY][POST_RECOVERY] attempt=%llu stage=%s after_commit_ms=%.1f lidar_stamp_ns=%lld formal_integration_ns=%lld",
      static_cast<unsigned long long>(c.attempt_id), stage, to_ms(now - c.post_commit_wall_ns),
      static_cast<long long>(last_timestamp_lidar_ns),
      static_cast<long long>(p_imu->integration_end_time_ns()));
  if (c.post_propagation_done && c.post_lidar_update_done && c.post_map_update_done &&
      c.post_odom_done) {
    c.post_pending = false;
    RCLCPP_INFO(logger(), "[IMU_RECOVERY][POST_RECOVERY] attempt=%llu chain_resumed=true total_after_commit_ms=%.1f",
        static_cast<unsigned long long>(c.attempt_id), to_ms(now - c.post_commit_wall_ns));
  }
}

}  // namespace recovery_diag

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::UniquePtr msg) 
{
    std::lock_guard<std::mutex> callback_lock(estimator_callback_mutex);
    std::unique_lock<std::mutex> buffer_lock(mtx_buffer);
    const bool recovering = lio_run_state == LioRunState::kWaitingForSync ||
        lio_run_state == LioRunState::kRecovering;
    if (lio_run_state == LioRunState::kRecoveryBlocked) {
        // Recovery was reported as impossible for this fault. Keep memory bounded
        // and the estimator frozen; a restart is required to resume.
        buffer_lock.unlock();
        return;
    }
    scan_count ++;
    const int64_t cur_stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    double cur_time = static_cast<double>(cur_stamp_ns) * 1e-9;
    double preprocess_start_time = omp_get_wtime();
    if (!recovering && !is_first_lidar && cur_stamp_ns < last_timestamp_lidar_ns)
    {
        buffer_lock.unlock();
        RCLCPP_WARN(rclcpp::get_logger("fast_lio.sync"),
            "Drop out-of-order LiDAR frame %.9f earlier than previous %.9f; estimator state is unchanged",
            cur_time, last_timestamp_lidar);
        return;
    }
    if (!recovering && is_first_lidar)
    {
        is_first_lidar = false;
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    if (recovering)
    {
        int64_t scan_duration_ns = 0;
        if (p_pre->lidar_type == MID360) {
            if (std::isfinite(p_pre->mid360_scan_duration_ms) && p_pre->mid360_scan_duration_ms >= 0.0)
                scan_duration_ns = static_cast<int64_t>(std::llround(p_pre->mid360_scan_duration_ms * 1e6));
        } else {
            double max_offset_ms = 0.0;
            for (const auto &point : ptr->points)
                if (std::isfinite(point.curvature)) max_offset_ms = std::max(max_offset_ms, static_cast<double>(point.curvature));
            scan_duration_ns = static_cast<int64_t>(std::llround(max_offset_ms * 1e6));
        }
        RecoveryScan<PointCloudXYZI> scan;
        scan.frame_id = static_cast<uint64_t>(scan_count);
        scan.begin_ns = cur_stamp_ns;
        scan.end_ns = cur_stamp_ns + scan_duration_ns;
        scan.cloud = ptr;
        if (cur_stamp_ns > 0 && scan_duration_ns > 0) {
            const auto pushed = recovery_context.push_scan(std::move(scan));
            if (pushed != RecoveryScanPushResult::kAccepted) {
                static rclcpp::Clock push_clock(RCL_STEADY_TIME);
                RCLCPP_DEBUG_THROTTLE(rclcpp::get_logger("fast_lio.sync"), push_clock, 1000,
                    "[IMU_RECOVERY][SCAN_INPUT] rejected frame_id=%llu begin_ns=%lld reason=%s",
                    static_cast<unsigned long long>(scan_count), static_cast<long long>(cur_stamp_ns),
                    pushed == RecoveryScanPushResult::kRejectedDuplicate ? "DUPLICATE_IDENTITY" :
                    pushed == RecoveryScanPushResult::kRejectedOutOfOrder ? "OUT_OF_ORDER" : "INVALID");
            }
        }
        buffer_lock.unlock();
        sig_buffer.notify_all();
        return;
    }
    if (p_pre->lidar_type == MID360)
    {
        if (p_pre->mid360_scan_duration_ms < 0.0)
        {
            buffer_lock.unlock();
            return;
        }
        RawLidarTiming timing;
        timing.frame_id = static_cast<uint64_t>(scan_count);
        timing.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
        timing.point_count = static_cast<uint64_t>(msg->width) * msg->height;
        timing.point_time_max_offset_ns = static_cast<int64_t>(
            std::llround(p_pre->mid360_scan_duration_ms * 1e6));
        raw_lidar_timing_buffer.push_back(timing);
    }
    else {
        RawLidarTiming timing;
        timing.frame_id = static_cast<uint64_t>(scan_count);
        timing.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
        timing.point_count = static_cast<uint64_t>(msg->width) * msg->height;
        raw_lidar_timing_buffer.push_back(timing);
    }
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(cur_time);
    last_timestamp_lidar = cur_time;
    last_timestamp_lidar_ns = cur_stamp_ns;
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    buffer_lock.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::UniquePtr msg) 
{
    std::lock_guard<std::mutex> callback_lock(estimator_callback_mutex);
    std::unique_lock<std::mutex> buffer_lock(mtx_buffer);
    const bool recovering = lio_run_state == LioRunState::kWaitingForSync ||
        lio_run_state == LioRunState::kRecovering;
    if (lio_run_state == LioRunState::kRecoveryBlocked) {
        buffer_lock.unlock();
        return;
    }
    const int64_t cur_stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    double cur_time = static_cast<double>(cur_stamp_ns) * 1e-9;
    double preprocess_start_time = omp_get_wtime();
    scan_count ++;
    if (!recovering && !is_first_lidar && cur_stamp_ns < last_timestamp_lidar_ns)
    {
        buffer_lock.unlock();
        RCLCPP_WARN(rclcpp::get_logger("fast_lio.sync"),
            "Drop out-of-order LiDAR frame %.9f earlier than previous %.9f; estimator state is unchanged",
            cur_time, last_timestamp_lidar);
        return;
    }
    if(!recovering && is_first_lidar)
    {
        is_first_lidar = false;
    }
    if (recovering)
    {
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre->process(msg, ptr);
        uint64_t max_offset_ns = 0;
        for (const auto &point : msg->points) max_offset_ns = std::max(max_offset_ns, static_cast<uint64_t>(point.offset_time));
        RecoveryScan<PointCloudXYZI> scan;
        scan.frame_id = static_cast<uint64_t>(scan_count);
        scan.begin_ns = cur_stamp_ns;
        scan.end_ns = cur_stamp_ns + static_cast<int64_t>(max_offset_ns);
        scan.cloud = ptr;
        if (cur_stamp_ns > 0 && max_offset_ns > 0) {
            const auto pushed = recovery_context.push_scan(std::move(scan));
            if (pushed != RecoveryScanPushResult::kAccepted) {
                static rclcpp::Clock push_clock(RCL_STEADY_TIME);
                RCLCPP_DEBUG_THROTTLE(rclcpp::get_logger("fast_lio.sync"), push_clock, 1000,
                    "[IMU_RECOVERY][SCAN_INPUT] rejected frame_id=%llu begin_ns=%lld reason=%s",
                    static_cast<unsigned long long>(scan_count), static_cast<long long>(cur_stamp_ns),
                    pushed == RecoveryScanPushResult::kRejectedDuplicate ? "DUPLICATE_IDENTITY" :
                    pushed == RecoveryScanPushResult::kRejectedOutOfOrder ? "OUT_OF_ORDER" : "INVALID");
            }
        }
        s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
        buffer_lock.unlock();
        sig_buffer.notify_all();
        return;
    }
    last_timestamp_lidar = cur_time;
    last_timestamp_lidar_ns = cur_stamp_ns;

    if (lio_diagnostics_enabled.load(std::memory_order_relaxed) && !msg->points.empty()) {
        RawLidarTiming timing;
        timing.frame_id = static_cast<uint64_t>(scan_count);
        timing.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
        timing.point_count = msg->points.size();
        timing.point_time_min_offset_ns = std::numeric_limits<int64_t>::max();
        timing.point_time_max_offset_ns = std::numeric_limits<int64_t>::min();
        for (const auto &point : msg->points) {
            const int64_t offset_ns = static_cast<int64_t>(point.offset_time);
            timing.point_time_min_offset_ns = std::min(timing.point_time_min_offset_ns, offset_ns);
            timing.point_time_max_offset_ns = std::max(timing.point_time_max_offset_ns, offset_ns);
        }
        raw_lidar_timing_buffer.push_back(timing);
    }
    else {
        RawLidarTiming timing;
        timing.frame_id = static_cast<uint64_t>(scan_count);
        timing.stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
        timing.point_count = msg->points.size();
        raw_lidar_timing_buffer.push_back(timing);
    }
    
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);
    
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    buffer_lock.unlock();
    sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::msg::Imu::UniquePtr msg_in)
{
    std::lock_guard<std::mutex> callback_lock(estimator_callback_mutex);
    publish_count ++;
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
    

    msg->header.stamp = get_ros_time(get_time_sec(msg_in->header.stamp) - time_diff_lidar_to_imu);
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        rclcpp::Time(timediff_lidar_wrt_imu + get_time_sec(msg_in->header.stamp));
    }

    double timestamp = get_time_sec(msg->header.stamp);

    const auto &a = msg->linear_acceleration;
    const auto &g = msg->angular_velocity;
    if (!std::isfinite(timestamp) || !std::isfinite(a.x) || !std::isfinite(a.y) ||
        !std::isfinite(a.z) || !std::isfinite(g.x) || !std::isfinite(g.y) || !std::isfinite(g.z))
    {
        RCLCPP_WARN(rclcpp::get_logger("fast_lio.imu"), "Drop IMU sample with non-finite timestamp or measurement");
        return;
    }

    std::unique_lock<std::mutex> buffer_lock(mtx_buffer);
    const int64_t timestamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    if (lio_run_state == LioRunState::kRecoveryBlocked) {
        buffer_lock.unlock();
        return;
    }
    if (lio_run_state == LioRunState::kWaitingForSync || lio_run_state == LioRunState::kRecovering) {
        recovery_context.push_imu(msg);
        buffer_lock.unlock();
        sig_buffer.notify_all();
        return;
    }
    const int64_t buffered_tail_ns = imu_buffer.empty() ? std::numeric_limits<int64_t>::min() :
        rclcpp::Time(imu_buffer.back()->header.stamp).nanoseconds();
    if (!imu_buffer.empty() && timestamp_ns == buffered_tail_ns)
    {
        buffer_lock.unlock();
        return;  // A duplicate sample must never be integrated twice.
    }
    if (!imu_buffer.empty() && timestamp_ns < buffered_tail_ns)
    {
        buffer_lock.unlock();
        RCLCPP_WARN(rclcpp::get_logger("fast_lio.imu"),
            "Drop out-of-order IMU sample %.9f earlier than buffered tail %.9f",
            timestamp, static_cast<double>(buffered_tail_ns) * 1e-9);
        return;
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    buffer_lock.unlock();
    sig_buffer.notify_all();
}

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
void drop_front_lidar_frame();
std::chrono::steady_clock::time_point lidar_imu_wait_started;
bool lidar_imu_wait_active = false;
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        current_raw_lidar_timing = raw_lidar_timing_buffer.empty()
            ? RawLidarTiming{} : raw_lidar_timing_buffer.front();
        meas.lidar_beg_time_ns = current_raw_lidar_timing.stamp_ns != 0
            ? current_raw_lidar_timing.stamp_ns
            : static_cast<int64_t>(std::llround(time_buffer.front() * 1e9));
        meas.lidar_beg_time = static_cast<double>(meas.lidar_beg_time_ns) * 1e-9;
        if (p_pre->lidar_type == MID360)
        {
            // Raw maximum is independent of input order and geometric filtering.
            meas.lidar_end_time_ns = meas.lidar_beg_time_ns +
                current_raw_lidar_timing.point_time_max_offset_ns;
            lidar_end_time = static_cast<double>(meas.lidar_end_time_ns) * 1e-9;
        }
        else if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            std::cerr << "Too few input point cloud!\n";
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;
        if (p_pre->lidar_type != MID360)
            meas.lidar_end_time_ns = static_cast<int64_t>(std::llround(lidar_end_time * 1e9));

        lidar_pushed = true;
    }

    const int64_t latest_imu_ns = imu_buffer.empty() ? 0 :
        rclcpp::Time(imu_buffer.back()->header.stamp).nanoseconds();
    if (latest_imu_ns < meas.lidar_end_time_ns)
    {
        if (!lidar_imu_wait_active) {
            lidar_imu_wait_started = std::chrono::steady_clock::now();
            lidar_imu_wait_active = true;
        }
        const double wait_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - lidar_imu_wait_started).count();
        if (p_pre->lidar_type == MID360 && wait_s >= mid360_sync_wait_timeout_s) {
            static rclcpp::Clock warning_clock(RCL_STEADY_TIME);
            RCLCPP_WARN_THROTTLE(rclcpp::get_logger("fast_lio.sync"), warning_clock, 5000,
                "Drop stale MID360 frame after %.3f s without IMU end coverage (scan end %.9f, latest IMU %.9f); preserve IMU queue",
                wait_s, lidar_end_time, last_timestamp_imu);
            drop_front_lidar_frame();
            lidar_imu_wait_active = false;
        }
        return false;
    }
    lidar_imu_wait_active = false;

    // Build a candidate without consuming either queue. The caller commits it
    // only after IMU validation/propagation succeeds.
    meas.imu.clear();

    for (const auto &imu : imu_buffer)
    {
        const int64_t stamp_ns =
            rclcpp::Time(imu->header.stamp).nanoseconds();

        meas.imu.push_back(imu);

        // 已经精确覆盖扫描终点，或者已经取得右侧样本。
        // 两种情况下都不需要继续获取 IMU。
        if (stamp_ns >= meas.lidar_end_time_ns)
            break;
    }

    if (meas.imu.empty())
        return false;

    return true;
}

void consume_synced_packages(const MeasureGroup &meas, const ImuProcessOutput &output)
{
    if (lidar_buffer.empty() || time_buffer.empty()) return;
    if (output.result == ImuProcessResult::kWaitForImu ||
        output.result == ImuProcessResult::kTimeDiscontinuity ||
        output.result == ImuProcessResult::kNumericalFailure) return;
    if (output.result == ImuProcessResult::kDropLidar) {
        drop_front_lidar_frame();
        return;
    }
    const size_t committed_imu_count = imu_samples_committed_through(
        imu_buffer, output.committed_time_ns);
    for (size_t i = 0; i < committed_imu_count; ++i) imu_buffer.pop_front();
    lidar_buffer.pop_front();
    time_buffer.pop_front();
    if (!raw_lidar_timing_buffer.empty()) raw_lidar_timing_buffer.pop_front();
    lidar_pushed = false;
}

void drop_front_lidar_frame()
{
    if (lidar_buffer.empty() || time_buffer.empty()) return;
    lidar_buffer.pop_front();
    time_buffer.pop_front();
    if (!raw_lidar_timing_buffer.empty()) raw_lidar_timing_buffer.pop_front();
    lidar_pushed = false;
}

void reset_recovery_context()
{
    recovery_context.reset();
}

void recovery_noop_measurement(state_ikfom &, esekfom::dyn_share_datastruct<double> &data)
{
    data.valid = false;
    data.converge = true;
}

// Gap report for the measurement that triggered recovery. Read-only: uses the
// formal propagation context and the queued scan's IMU samples.
struct ImuGapReport
{
    int64_t max_gap_ns = 0;
    int64_t from_ns = 0;
    int64_t to_ns = 0;
    int64_t first_ns = 0;
    int64_t last_ns = 0;
    size_t samples = 0;
};

ImuGapReport measure_imu_gap(const MeasureGroup &meas, const ImuPropagationContext &context)
{
    ImuGapReport report;
    int64_t previous_ns = context.last_imu ? imu_stamp_ns(context.last_imu) : 0;
    for (const auto &imu : meas.imu) {
        const int64_t stamp_ns = imu_stamp_ns(imu);
        if (stamp_ns <= 0) continue;
        if (report.first_ns == 0) report.first_ns = stamp_ns;
        report.last_ns = stamp_ns;
        ++report.samples;
        if (previous_ns > 0 && stamp_ns > previous_ns && stamp_ns - previous_ns > report.max_gap_ns) {
            report.max_gap_ns = stamp_ns - previous_ns;
            report.from_ns = previous_ns;
            report.to_ns = stamp_ns;
        }
        previous_ns = stamp_ns;
    }
    return report;
}

void enter_waiting_for_sync(const char *reason)
{
    if (lio_run_state == LioRunState::kWaitingForSync) return;

    auto &diag = recovery_diag::counters();
    const ImuGapReport gap = measure_imu_gap(Measures, p_imu->propagation_context());
    const int64_t limit_ns = p_imu->propagation_context().max_tolerable_gap_ns;
    const int64_t scan_begin_ns = Measures.lidar
        ? (Measures.lidar_beg_time_ns != 0 ? Measures.lidar_beg_time_ns
            : static_cast<int64_t>(std::llround(Measures.lidar_beg_time * 1e9))) : 0;
    const int64_t scan_end_ns = Measures.lidar
        ? (Measures.lidar_end_time_ns != 0 ? Measures.lidar_end_time_ns
            : static_cast<int64_t>(std::llround(Measures.lidar_end_time * 1e9))) : 0;

    // A new recovery attempt starts here. Every later log line of this attempt
    // carries the same attempt id, and the collector generation distinguishes
    // a later IMU discontinuity that invalidates the current sequence.
    diag.attempt_id += 1;
    diag.gap_generation += 1;
    diag.attempt_start_wall_ns = recovery_diag::now_ns();
    diag.scans_collected = 0;
    diag.scans_propagated = 0;
    diag.match_ok = 0;
    diag.match_rejected = 0;
    diag.posterior_rejected = 0;
    diag.validation_rejections = 0;
    diag.validation_frames = 0;
    diag.skipped_scans = 0;
    diag.candidate_builds = 0;
    diag.candidate_discards = 0;
    diag.observation_stage = "NONE";
    diag.validation_blocker = "NONE";
    diag.speed_trusted = false;
    diag.post_pending = false;
    diag.post_propagation_done = diag.post_lidar_update_done = false;
    diag.post_map_update_done = diag.post_odom_done = false;
    recovery_attempt_retries = 0;
    recovery_watchdog.start_attempt(recovery_diag::now_ns());
    recovery_diag::set_phase("IMU_DISCONTINUITY");

    RCLCPP_WARN(recovery_diag::logger(),
        "[IMU_RECOVERY][GAP] attempt=%llu generation=%llu reason=%s gap_ms=%.3f limit_ms=%.3f gap_from_ns=%lld gap_to_ns=%lld integration_end_ns=%lld scan_frame=%llu scan_begin_ns=%lld scan_end_ns=%lld scan_imu_samples=%zu queued_lidar=%zu queued_imu=%zu",
        static_cast<unsigned long long>(diag.attempt_id),
        static_cast<unsigned long long>(diag.gap_generation), reason,
        recovery_diag::to_ms(gap.max_gap_ns), recovery_diag::to_ms(limit_ns),
        static_cast<long long>(gap.from_ns), static_cast<long long>(gap.to_ns),
        static_cast<long long>(p_imu->integration_end_time_ns()),
        static_cast<unsigned long long>(current_raw_lidar_timing.frame_id),
        static_cast<long long>(scan_begin_ns), static_cast<long long>(scan_end_ns),
        gap.samples, lidar_buffer.size(), imu_buffer.size());

    // Keep the current filter and ikd-tree as a frozen recovery prior. None of
    // the queued measurements belong to a safe continuation of its time axis.
    localization_usable = false;
    {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        imu_buffer.clear();
        lidar_buffer.clear();
        time_buffer.clear();
        raw_lidar_timing_buffer.clear();
        lidar_pushed = false;
        lidar_imu_wait_active = false;
        Measures = MeasureGroup{};
        if (feats_undistort) feats_undistort->clear();
        recovery_quality_window.reset();
        destroy_recovery_estimator(recovery_candidate);
        reset_recovery_context();
    }
    recovery_diag::set_run_state(LioRunState::kWaitingForSync, reason);
    recovery_diag::set_phase("WAITING_DATA");
}

RecoveryCollectResult collect_recovery_data()
{
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (lio_run_state != LioRunState::kWaitingForSync &&
        lio_run_state != LioRunState::kRecovering) return RecoveryCollectResult::kNoData;
    return recovery_context.collect_one();
}

bool validate_recovery_data()
{
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (lio_run_state != LioRunState::kWaitingForSync &&
        lio_run_state != LioRunState::kRecovering) return false;
    return recovery_context.ready();
}

bool prepare_recovery_estimator()
{
    std::lock_guard<std::mutex> lock(mtx_buffer);
    if (lio_run_state != LioRunState::kWaitingForSync || !recovery_context.ready()) return false;
    auto &diag = recovery_diag::counters();
    recovery_diag::set_phase("CANDIDATE_INIT");
    const auto reject_candidate = [&diag](const char *reason) {
        RCLCPP_WARN(recovery_diag::logger(),
            "[IMU_RECOVERY][CANDIDATE_INIT] attempt=%llu result=REJECTED reason=%s validated_frames=%zu/%zu validated_span_s=%.3f/%.3f builds=%zu discards=%zu",
            static_cast<unsigned long long>(diag.attempt_id), reason,
            recovery_context.valid_frame_count, recovery_context.required_valid_frames,
            (recovery_context.valid_end_ns - recovery_context.valid_begin_ns) * 1e-9,
            static_cast<double>(recovery_context.required_duration_ns) * 1e-9,
            diag.candidate_builds, diag.candidate_discards);
        ++diag.candidate_discards;
        destroy_recovery_estimator(recovery_candidate);
        recovery_context.reset();
        recovery_diag::set_phase("WAITING_DATA");
        return false;
    };
    if (!last_valid_estimator_snapshot.valid || !last_valid_estimator_snapshot.lidar_constrained)
        return reject_candidate("NO_LIDAR_CONSTRAINED_PRIOR");
    if (!recovery_context.validate()) return reject_candidate("RECOVERY_DATA_INVALID");
    destroy_recovery_estimator(recovery_candidate);
    ++diag.candidate_builds;
    if (!create_recovery_estimator(recovery_candidate, last_valid_estimator_snapshot))
        return reject_candidate("CREATE_FAILED");
    double candidate_eps[23];
    std::fill(std::begin(candidate_eps), std::end(candidate_eps), 0.001);
    recovery_candidate.filter->init_dyn_share(get_f, df_dx, df_dw,
        recovery_noop_measurement, 4, candidate_eps);
    recovery_candidate.imu_process->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
    recovery_candidate.imu_process->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
    recovery_candidate.imu_process->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
    recovery_candidate.imu_process->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    recovery_candidate.imu_process->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));
    recovery_candidate.imu_process->set_history_limits(
        recovery_imu_history_duration_s, recovery_imu_history_max_nodes);
    recovery_candidate.imu_process->set_gap_tolerance(recovery_imu_normal_gap_s,
        recovery_imu_max_gap_s, recovery_gap_gyr_noise_density_sq,
        recovery_gap_acc_noise_density_sq);
    if (!initialize_recovery_prior(recovery_candidate, last_valid_estimator_snapshot,
            recovery_prior_config)) return reject_candidate("PRIOR_INIT_FAILED");
    if (!initialize_recovery_timebase(recovery_candidate, recovery_context.validated_scans,
            recovery_context.validated_imu)) return reject_candidate("TIMEBASE_INIT_FAILED");
    // Reuse actual initialized acceleration scale and process noise, never the
    // constructor's unit-g default. Keep only the new candidate time axis.
    auto &candidate_context = recovery_candidate.imu_process->propagation_context();
    const auto &formal_context = p_imu->propagation_context();
    candidate_context.mean_acc = formal_context.mean_acc;
    candidate_context.mean_gyr = formal_context.mean_gyr;
    candidate_context.Q = formal_context.Q;
    candidate_context.cov_acc = formal_context.cov_acc;
    candidate_context.cov_gyr = formal_context.cov_gyr;
    // Recreate boundary acceleration/history with the calibrated scale.
    if (!initialize_recovery_timebase(recovery_candidate, recovery_context.validated_scans,
            recovery_context.validated_imu)) return reject_candidate("TIMEBASE_REINIT_FAILED");
    recovery_quality_window.reset();
    recovery_candidate.source_generation = recovery_context.sequence_generation;
    if (!validate_recovery_estimator(recovery_candidate))
        return reject_candidate("CANDIDATE_VALIDATION_FAILED");
    localization_usable = false;
    diag.speed_trusted = false;
    diag.observation_stage = "NONE";
    RCLCPP_INFO(recovery_diag::logger(),
        "[IMU_RECOVERY][CANDIDATE_INIT] attempt=%llu result=CREATED generation=%llu timebase_ns=%lld scans=%zu validated_span_s=%.3f acc_scale_g=%.3f prior_pos_var=%.2f prior_rot_var=%.2f prior_vel_var=%.2f max_candidate_scans=%zu max_candidate_duration_s=%.3f",
        static_cast<unsigned long long>(diag.attempt_id),
        static_cast<unsigned long long>(recovery_candidate.source_generation),
        static_cast<long long>(recovery_candidate.timebase_start_ns),
        recovery_context.validated_scans.size(),
        (recovery_context.valid_end_ns - recovery_context.valid_begin_ns) * 1e-9,
        recovery_candidate.imu_process->propagation_context().mean_acc.norm() / G_m_s2,
        recovery_prior_config.position_variance, recovery_prior_config.orientation_variance,
        recovery_prior_config.velocity_variance, recovery_prior_config.maximum_scans,
        static_cast<double>(recovery_prior_config.maximum_duration_ns) * 1e-9);
    recovery_watchdog.begin_candidate(recovery_diag::now_ns());
    recovery_watchdog.note_progress(recovery_diag::now_ns());
    recovery_diag::set_run_state(LioRunState::kRecovering, "CANDIDATE_READY");
    recovery_diag::set_phase("CANDIDATE_PROPAGATION");
    return true;
}

void process_waiting_state()
{
    if (lio_run_state != LioRunState::kWaitingForSync) return;
    const auto collected = collect_recovery_data();
    if (collected == RecoveryCollectResult::kAccepted)
        recovery_watchdog.note_progress(recovery_diag::now_ns());
    if (collected == RecoveryCollectResult::kDroppedMissingCoverage ||
        collected == RecoveryCollectResult::kDroppedInvalidScan ||
        collected == RecoveryCollectResult::kDroppedStaleScan ||
        collected == RecoveryCollectResult::kSequenceReset) {
        static rclcpp::Clock collect_clock(RCL_STEADY_TIME);
        RCLCPP_DEBUG_THROTTLE(recovery_diag::logger(), collect_clock, 1000,
            "[IMU_RECOVERY][WAITING_DATA] dropped_scan=%d attempt=%llu validated_frames=%zu/%zu received_lidar=%zu received_imu=%zu",
            static_cast<int>(collected),
            static_cast<unsigned long long>(recovery_diag::counters().attempt_id),
            recovery_context.valid_frame_count, recovery_context.required_valid_frames,
            recovery_context.received_lidar.size(), recovery_context.received_imu.size());
    }
    if (validate_recovery_data()) prepare_recovery_estimator();
}

void reset_failed_recovery_sequence(const char *reason)
{
    auto &diag = recovery_diag::counters();
    ++diag.candidate_discards;
    RCLCPP_WARN(recovery_diag::logger(),
        "[IMU_RECOVERY][DISCARD] attempt=%llu generation=%llu reason=%s phase=%s candidate_ms=%.0f propagated_scans=%zu consumed_imu_ns=%lld last_lidar_update_ns=%lld valid_lidar_updates=%zu match_ok=%zu match_fail=%zu posterior_fail=%zu validation_frames=%zu validation_blocker=%s",
        static_cast<unsigned long long>(diag.attempt_id),
        static_cast<unsigned long long>(diag.gap_generation), reason, diag.phase,
        recovery_candidate.timebase_start_ns > 0 && recovery_candidate.consumed_imu_time_ns > 0
            ? static_cast<double>(recovery_candidate.consumed_imu_time_ns -
                recovery_candidate.timebase_start_ns) * 1e-6 : 0.,
        diag.scans_propagated,
        static_cast<long long>(recovery_candidate.consumed_imu_time_ns),
        static_cast<long long>(recovery_candidate.last_lidar_update_ns),
        recovery_candidate.valid_lidar_updates, diag.match_ok, diag.match_rejected,
        diag.posterior_rejected, recovery_quality_window.frames, diag.validation_blocker);
    destroy_recovery_estimator(recovery_candidate);
    recovery_quality_window.reset();
    {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        recovery_context.reset();
    }
    localization_usable = false;
    // A new collection window starts here: give it a fresh waiting budget so a
    // discard loop is bounded by the waiting timeout as well as no-progress.
    recovery_watchdog.begin_waiting(recovery_diag::now_ns());
    recovery_diag::set_run_state(LioRunState::kWaitingForSync, "CANDIDATE_DISCARDED");
    recovery_diag::set_phase("WAITING_DATA");
}

// Terminal state of one fault. Nothing is reset that could still be reused:
// the formal estimator, ikd-tree and prior snapshots stay frozen; only the
// unusable candidate and the collected recovery data are dropped.
void enter_recovery_blocked(const char *reason)
{
    if (lio_run_state == LioRunState::kRecoveryBlocked) return;
    auto &diag = recovery_diag::counters();
    destroy_recovery_estimator(recovery_candidate);
    recovery_quality_window.reset();
    {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        imu_buffer.clear();
        lidar_buffer.clear();
        time_buffer.clear();
        raw_lidar_timing_buffer.clear();
        lidar_pushed = false;
        lidar_imu_wait_active = false;
        Measures = MeasureGroup{};
        recovery_context.reset();
    }
    localization_usable = false;
    diag.validation_blocker = reason;
    recovery_diag::set_run_state(LioRunState::kRecoveryBlocked, reason);
    recovery_diag::set_phase("BLOCKED");
    RCLCPP_ERROR(recovery_diag::logger(),
        "[IMU_RECOVERY][BLOCKED] attempt=%llu reason=%s retries=%zu/%zu — recovery cannot proceed with the available data or priors; estimator and map are frozen and sensor input is discarded until the node is restarted",
        static_cast<unsigned long long>(diag.attempt_id), reason,
        recovery_watchdog.retries(), recovery_watchdog.max_retries());
}

void process_blocked_state()
{
    static rclcpp::Clock blocked_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(recovery_diag::logger(), blocked_clock, 5000,
        "[IMU_RECOVERY][BLOCKED] attempt=%llu recovery is blocked; odometry and map updates stay stopped. Clear the IMU/storage fault and restart the node.",
        static_cast<unsigned long long>(recovery_diag::counters().attempt_id));
}

// Evaluated on every timer tick for both recovery states, so a stall is never
// hidden by the absence of new measurements.
bool evaluate_recovery_watchdog()
{
    if (lio_run_state != LioRunState::kWaitingForSync &&
        lio_run_state != LioRunState::kRecovering) return true;
    const int64_t now = recovery_diag::now_ns();
    RecoveryTimeoutKind kind = RecoveryTimeoutKind::kNone;
    const bool waiting = lio_run_state == LioRunState::kWaitingForSync;
    const auto decision = recovery_watchdog.evaluate(now, waiting, kind);
    if (decision == RecoveryWatchdogDecision::kContinue) return true;
    auto &diag = recovery_diag::counters();
    const double fault_ms = diag.attempt_start_wall_ns != 0
        ? recovery_diag::to_ms(now - diag.attempt_start_wall_ns) : 0.;
    const double no_progress_ms = recovery_watchdog.last_progress_ns() != 0
        ? recovery_diag::to_ms(now - recovery_watchdog.last_progress_ns()) : 0.;
    if (decision == RecoveryWatchdogDecision::kRetry) {
        RCLCPP_WARN(recovery_diag::logger(),
            "[IMU_RECOVERY][TIMEOUT] attempt=%llu kind=%s action=RETRY retry=%zu/%zu fault_ms=%.0f no_progress_ms=%.0f state=%s phase=%s validation_blocker=%s",
            static_cast<unsigned long long>(diag.attempt_id), recovery_timeout_name(kind),
            recovery_watchdog.retries(), recovery_watchdog.max_retries(), fault_ms, no_progress_ms,
            recovery_diag::run_state_name(lio_run_state), diag.phase, diag.validation_blocker);
        ++recovery_attempt_retries;
        destroy_recovery_estimator(recovery_candidate);
        recovery_quality_window.reset();
        {
            std::lock_guard<std::mutex> lock(mtx_buffer);
            recovery_context.reset();
        }
        localization_usable = false;
        recovery_watchdog.begin_waiting(now);
        recovery_watchdog.note_progress(now);
        diag.validation_blocker = recovery_timeout_name(kind);
        recovery_diag::set_run_state(LioRunState::kWaitingForSync, "RECOVERY_RETRY");
        recovery_diag::set_phase("WAITING_DATA");
        return false;
    }
    RCLCPP_ERROR(recovery_diag::logger(),
        "[IMU_RECOVERY][TIMEOUT] attempt=%llu kind=%s action=BLOCK retries=%zu/%zu fault_ms=%.0f no_progress_ms=%.0f state=%s phase=%s validation_blocker=%s",
        static_cast<unsigned long long>(diag.attempt_id), recovery_timeout_name(kind),
        recovery_watchdog.retries(), recovery_watchdog.max_retries(), fault_ms, no_progress_ms,
        recovery_diag::run_state_name(lio_run_state), diag.phase, diag.validation_blocker);
    enter_recovery_blocked(recovery_timeout_name(kind));
    return false;
}

void process_recovery_state()
{
    if (lio_run_state != LioRunState::kRecovering || !recovery_candidate.initialized) return;
    auto &diag = recovery_diag::counters();
    const auto collected = collect_recovery_data();
    if (collected == RecoveryCollectResult::kAccepted) ++diag.scans_collected;
    std::deque<RecoveryDataContext<PointCloudXYZI>::ValidatedScan> scans;
    std::map<int64_t, RecoveryDataContext<PointCloudXYZI>::ImuPtr> imu_samples;
    uint64_t generation = 0;
    {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        scans = recovery_context.validated_scans;
        imu_samples = recovery_context.validated_imu;
        generation = recovery_context.sequence_generation;
    }
    if (collected == RecoveryCollectResult::kSequenceReset) {
        reset_failed_recovery_sequence("SEQUENCE_RESET");
        return;
    }
    if (generation != recovery_candidate.source_generation) {
        reset_failed_recovery_sequence("GENERATION_CHANGED");
        return;
    }
    // Candidate lifetime is bounded independently of acceptance: skipped
    // (invalid/consumed) scans count toward the same budget as propagated ones.
    if (recovery_candidate.processed_scans >= recovery_prior_config.maximum_scans) {
        reset_failed_recovery_sequence("CANDIDATE_SCAN_LIMIT");
        return;
    }
    if (recovery_candidate.consumed_imu_time_ns - recovery_candidate.timebase_start_ns >=
            recovery_prior_config.maximum_duration_ns) {
        reset_failed_recovery_sequence("CANDIDATE_DURATION_LIMIT");
        return;
    }
    recovery_diag::set_phase("CANDIDATE_PROPAGATION");
    MeasureGroup measurement;
    uint64_t frame_id = 0;
    if (!get_next_recovery_measurement(recovery_candidate, scans, imu_samples,
            measurement, frame_id)) {
        // No new measurement is a *wait*: the global watchdog (checked every
        // timer tick) owns the deadline. Keep the candidate untouched.
        static rclcpp::Clock idle_clock(RCL_STEADY_TIME);
        RCLCPP_DEBUG_THROTTLE(recovery_diag::logger(), idle_clock, 1000,
            "[IMU_RECOVERY][CANDIDATE_PROPAGATION] idle attempt=%llu reason=NO_NEW_MEASUREMENT candidate_integration_ns=%lld processed_scans=%zu propagated_scans=%zu",
            static_cast<unsigned long long>(diag.attempt_id),
            static_cast<long long>(recovery_candidate.consumed_imu_time_ns),
            recovery_candidate.processed_scans, recovery_candidate.propagated_scans);
        return;
    }
    const auto propagation = propagate_recovery_estimator(recovery_candidate, measurement);
    const auto failure = classify_recovery_propagation(propagation);
    if (failure != RecoveryPropagationFailure::kSuccess) {
        const char *action = failure == RecoveryPropagationFailure::kWaitForData ? "WAIT" :
            failure == RecoveryPropagationFailure::kConsumeScan ? "CONSUME" : "RESET";
        recovery_diag::warn_throttled(propagation.status == ImuTimingStatus::kNormal ?
                "PROPAGATION_INCOMPLETE" : "PROPAGATION_FAILURE", 2000000000LL,
            "[IMU_RECOVERY][PROPAGATION] attempt=%llu frame_id=%llu status=%s numerical_failure=%d action=%s integration_begin_ns=%lld scan_end_ns=%lld candidate_integration_ns=%lld processed_scans=%zu",
            static_cast<unsigned long long>(diag.attempt_id),
            static_cast<unsigned long long>(frame_id),
            recovery_diag::timing_status_name(propagation.status),
            propagation.numerical_failure ? 1 : 0, action,
            static_cast<long long>(recovery_candidate.consumed_imu_time_ns),
            static_cast<long long>(measurement.lidar_end_time_ns),
            static_cast<long long>(recovery_candidate.consumed_imu_time_ns),
            recovery_candidate.processed_scans);
        if (failure == RecoveryPropagationFailure::kResetCandidate) {
            // C: time discontinuity / clock reset / missing left coverage.
            // D: numerical failure. Never commit, never keep the candidate.
            reset_failed_recovery_sequence(propagation.numerical_failure
                ? "RECOVERY_NUMERICAL_FAILURE" : "RECOVERY_TIME_AXIS_INVALID");
            return;
        }
        if (failure == RecoveryPropagationFailure::kConsumeScan) {
            // B: this scan cannot be integrated. Retrying identical inputs cannot
            // help, so consume it once and keep the candidate state untouched.
            recovery_candidate.last_processed_frame_id = frame_id;
            ++recovery_candidate.processed_scans;
            ++recovery_candidate.skipped_scans;
            ++diag.skipped_scans;
        }
        // A (kWaitForData): keep the scan and the candidate; wait for coverage.
        return;
    }
    recovery_candidate.last_processed_frame_id = frame_id;
    ++recovery_candidate.processed_scans;
    ++recovery_candidate.propagated_scans;
    ++diag.scans_propagated;
    recovery_watchdog.note_progress(recovery_diag::now_ns());
    auto observation_status = RecoveryObservationStatus::kSkipped;
    recovery_diag::set_phase("DESKEW");
    const auto deskew = deskew_recovery_scan(recovery_candidate, measurement);
    if (deskew.success && deskew.lidar_usable) {
        recovery_diag::set_phase("MAP_MATCHING");
        pcl::VoxelGrid<PointType> candidate_voxel_filter;
        candidate_voxel_filter.setLeafSize(filter_size_surf_min,
            filter_size_surf_min, filter_size_surf_min);
        candidate_voxel_filter.setInputCloud(recovery_candidate.candidate_cloud);
        PointCloudXYZI::Ptr downsampled(new PointCloudXYZI());
        candidate_voxel_filter.filter(*downsampled);
        recovery_candidate.candidate_cloud = std::move(downsampled);
        fast_lio::local_map_matcher::FittedNeighborPlaneQuery query(
            fast_lio::local_map_matcher::make_ikdtree_neighbor_callback(ikdtree));
        RecoveryObservationDiagnostics observation_diagnostics;
        observation_status = update_recovery_observation(recovery_candidate, query,
            recovery_observation_config, &observation_diagnostics);
        diag.observation_stage = observation_diagnostics.stage;
        if (observation_status == RecoveryObservationStatus::kApplied) ++diag.match_ok;
        else if (observation_status == RecoveryObservationStatus::kMatchRejected) ++diag.match_rejected;
        else if (observation_status == RecoveryObservationStatus::kPosteriorRejected) ++diag.posterior_rejected;
        diag.speed_trusted = observation_diagnostics.speed_trusted;
        RCLCPP_DEBUG(recovery_diag::logger(),
            "[IMU_RECOVERY][OBSERVATION] attempt=%llu frame_id=%llu status=%s stage=%s points_in=%zu downsampled=%zu matched=%zu iterations=%d match_ratio=%.3f residual_mean_m=%.4f residual_limit_m=%.4f geometry_ratio=%.3e geometry_limit=%.3e position_correction_m=%.4f velocity_correction_mps=%.4f velocity_variance=%.4f velocity_trust_limit=%.4f velocity_consistency_mps=%.4f valid_lidar_updates=%zu velocity_span_s=%.2f speed_trusted=%d",
            static_cast<unsigned long long>(diag.attempt_id),
            static_cast<unsigned long long>(frame_id),
            recovery_diag::observation_status_name(observation_status),
            observation_diagnostics.stage,
            observation_diagnostics.input_points, recovery_candidate.candidate_cloud->size(),
            observation_diagnostics.matched_points, observation_diagnostics.iterations,
            observation_diagnostics.match_ratio, observation_diagnostics.residual_mean_m,
            observation_diagnostics.residual_threshold_m, observation_diagnostics.geometry_ratio,
            observation_diagnostics.geometry_threshold, observation_diagnostics.position_correction_m,
            observation_diagnostics.velocity_correction_mps, observation_diagnostics.velocity_variance_max,
            recovery_observation_config.maximum_velocity_variance,
            observation_diagnostics.velocity_consistency_mps,
            observation_diagnostics.valid_lidar_updates, observation_diagnostics.velocity_span_s,
            observation_diagnostics.speed_trusted ? 1 : 0);
        if (observation_status != RecoveryObservationStatus::kApplied) {
            RCLCPP_DEBUG(recovery_diag::logger(),
                "[IMU_RECOVERY][OBSERVATION_REJECT] attempt=%llu frame_id=%llu status=%s stage=%s residual_m=%.4f matched=%zu iterations=%d",
                static_cast<unsigned long long>(diag.attempt_id),
                static_cast<unsigned long long>(frame_id),
                recovery_diag::observation_status_name(observation_status),
                observation_diagnostics.stage, observation_diagnostics.residual_mean_m,
                observation_diagnostics.matched_points, observation_diagnostics.iterations);
        }
    } else {
        diag.observation_stage = deskew.success ? "DESKEW_NO_USABLE_POINTS" : "DESKEW_FAILED";
        diag.speed_trusted = false;
        recovery_diag::warn_throttled("DESKEW_REJECT", 2000000000LL,
            "[IMU_RECOVERY][DESKEW] rejected attempt=%llu frame_id=%llu success=%d usable=%d valid_points=%zu gap_quality_rejected=%d scan_begin_ns=%lld scan_end_ns=%lld history_begin_ns=%lld history_end_ns=%lld",
            static_cast<unsigned long long>(diag.attempt_id),
            static_cast<unsigned long long>(frame_id), deskew.success ? 1 : 0,
            deskew.lidar_usable ? 1 : 0, deskew.valid_points,
            deskew.rejected_for_gap_quality ? 1 : 0,
            static_cast<long long>(measurement.lidar_beg_time_ns),
            static_cast<long long>(measurement.lidar_end_time_ns),
            static_cast<long long>(recovery_candidate.imu_process->propagation_context().history.begin_ns()),
            static_cast<long long>(recovery_candidate.imu_process->propagation_context().history.end_ns()));
    }
    if (!validate_recovery_estimator(recovery_candidate)) {
        const auto &propagation_context = recovery_candidate.imu_process->propagation_context();
        recovery_diag::warn_throttled("CANDIDATE_INVALID", 2000000000LL,
            "[IMU_RECOVERY][CANDIDATE_INVALID] attempt=%llu frame_id=%llu state_finite=%d integration_end_ns=%lld consumed_imu_ns=%lld boundary_time_ns=%lld history_size=%zu history_end_ns=%lld propagated_scans=%zu",
            static_cast<unsigned long long>(diag.attempt_id),
            static_cast<unsigned long long>(frame_id),
            fast_lio_state_finite(recovery_candidate.filter->get_x()) ? 1 : 0,
            static_cast<long long>(propagation_context.integration_end_ns),
            static_cast<long long>(recovery_candidate.consumed_imu_time_ns),
            static_cast<long long>(propagation_context.boundary_time_ns),
            propagation_context.history.size(),
            static_cast<long long>(propagation_context.history.end_ns()),
            recovery_candidate.propagated_scans);
        reset_failed_recovery_sequence("CANDIDATE_VALIDATION_FAILED");
        return;
    }
    recovery_diag::set_phase("QUALITY_VALIDATION");
    bool approved = false;
    {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        const size_t frames_before = recovery_quality_window.frames;
        approved = recovery_quality_window.observe(recovery_candidate, observation_status,
            propagation.quality, recovery_context.sequence_generation, recovery_quality_config);
        diag.validation_frames = recovery_quality_window.frames;
        diag.validation_blocker = recovery_quality_window.last_blocker;
        diag.validation_value = recovery_quality_window.last_value;
        diag.validation_threshold = recovery_quality_window.last_threshold;
        if (!approved && std::strcmp(recovery_quality_window.last_blocker, "NONE") != 0) {
            const bool hard_rejection = frames_before > 0 && recovery_quality_window.frames == 0;
            if (hard_rejection) {
                ++diag.validation_rejections;
                recovery_diag::warn_throttled(recovery_quality_window.last_blocker, 1000000000LL,
                    "[IMU_RECOVERY][VALIDATION] attempt=%llu frame_id=%llu result=REJECTED blocker=%s value=%.6f threshold=%.6f valid_frames=%zu/%d reset_frames=%zu speed_trusted=%d phase_ms=%.0f",
                    static_cast<unsigned long long>(diag.attempt_id),
                    static_cast<unsigned long long>(frame_id),
                    recovery_quality_window.last_blocker, recovery_quality_window.last_value,
                    recovery_quality_window.last_threshold, recovery_quality_window.frames,
                    recovery_quality_config.minimum_frames, recovery_quality_window.last_reset_frames,
                    diag.speed_trusted ? 1 : 0,
                    recovery_diag::to_ms(recovery_diag::now_ns() - diag.phase_enter_wall_ns));
            } else {
                RCLCPP_DEBUG(recovery_diag::logger(),
                    "[IMU_RECOVERY][VALIDATION] attempt=%llu frame_id=%llu result=PENDING blocker=%s value=%.6f threshold=%.6f valid_frames=%zu/%d speed_trusted=%d",
                    static_cast<unsigned long long>(diag.attempt_id),
                    static_cast<unsigned long long>(frame_id),
                    recovery_quality_window.last_blocker, recovery_quality_window.last_value,
                    recovery_quality_window.last_threshold, recovery_quality_window.frames,
                    recovery_quality_config.minimum_frames, diag.speed_trusted ? 1 : 0);
            }
        }
    }
    if (!approved) return;
    if (observation_status == RecoveryObservationStatus::kApplied)
        recovery_watchdog.note_progress(recovery_diag::now_ns());
    RCLCPP_INFO(recovery_diag::logger(),
        "[IMU_RECOVERY][VALIDATION] attempt=%llu result=APPROVED valid_frames=%zu/%d span_s=%.3f/%.3f speed_trusted=%d residual_m=%.4f geometry_ratio=%.3e tolerable_gap_frames=%zu",
        static_cast<unsigned long long>(diag.attempt_id), recovery_quality_window.frames,
        recovery_quality_config.minimum_frames,
        (recovery_quality_window.last_ns - recovery_quality_window.begin_ns) * 1e-9,
        recovery_quality_config.minimum_span_s, diag.speed_trusted ? 1 : 0,
        recovery_candidate.residual_mean_m, recovery_candidate.geometry_ratio,
        recovery_context.tolerated_gaps_in_window());
    recovery_diag::set_phase("COMMITTING");
    bool committed = false;
    const char *commit_failure = nullptr;
    std::string staging_error;
    {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        try {
            auto snapshot = make_recovery_commit_snapshot(recovery_candidate, *p_imu);
            const int64_t cursor_before_ns = recovery_commit_cursor.lidar_ns;
            // Prepare the new IMU queue before the transaction. Preserve the real
            // left boundary and all newer received samples; never reintegrate it.
            std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> next_imu;
            next_imu.push_back(snapshot.imu.propagation.last_imu);
            const int64_t boundary = imu_stamp_ns(next_imu.back());
            for (const auto &sample : recovery_context.received_imu)
                if (imu_stamp_ns(sample) > boundary) next_imu.push_back(sample);
            RCLCPP_DEBUG(recovery_diag::logger(),
                "[IMU_RECOVERY][COMMIT] attempt=%llu stage=START candidate_integration_ns=%lld accepted_scan_end_ns=%lld generation=%llu consumed_frame=%llu formal_integration_ns=%lld formal_cursor_ns=%lld imu_need_init=%d queued_imu=%zu queued_lidar=%zu",
                static_cast<unsigned long long>(diag.attempt_id),
                static_cast<long long>(recovery_candidate.consumed_imu_time_ns),
                static_cast<long long>(recovery_candidate.last_accepted_scan_end_ns),
                static_cast<unsigned long long>(recovery_context.sequence_generation),
                static_cast<unsigned long long>(recovery_candidate.last_processed_frame_id),
                static_cast<long long>(p_imu->integration_end_time_ns()),
                static_cast<long long>(cursor_before_ns),
                p_imu->propagation_context().has_imu_reference ? 0 : 1,
                recovery_context.received_imu.size(), recovery_context.received_lidar.size());
            if (!commit_recovery_snapshot(snapshot, recovery_context.sequence_generation,
                    kf, p_imu, recovery_commit_cursor, RecoveryCommitFailure::kNone, &commit_failure,
                    static_cast<int64_t>(recovery_quality_config.maximum_lidar_age_s * 1e9))) {
                // A failed commit leaves the formal estimator untouched.
            } else {
                imu_buffer.swap(next_imu);
                last_timestamp_imu = imu_stamp_ns(imu_buffer.back()) * 1e-9;
                // Queued recovery scans are retired, including those never selected.
                // Resume from a new scan starting at/after the committed end time.
                lidar_buffer.clear(); time_buffer.clear(); raw_lidar_timing_buffer.clear();
                lidar_pushed = false; lidar_imu_wait_active = false;
                last_timestamp_lidar_ns = snapshot.consumed_lidar_ns;
                last_timestamp_lidar = snapshot.consumed_lidar_ns * 1e-9;
                lidar_end_time = last_timestamp_lidar;
                state_point = kf.get_x();
                recovery_context.reset();
                localization_usable = true;
                ++diag.commits;
                diag.last_commit_wall_ns = recovery_diag::now_ns();
                diag.post_pending = true;
                diag.post_propagation_done = diag.post_lidar_update_done = false;
                diag.post_map_update_done = diag.post_odom_done = false;
                diag.post_commit_wall_ns = diag.last_commit_wall_ns;
                diag.last_post_warn_wall_ns = 0;
                diag.speed_trusted = false;
                recovery_watchdog.reset();
                recovery_diag::set_run_state(LioRunState::kRunning, "COMMITTED");
                recovery_diag::set_phase("POST_RECOVERY");
                RCLCPP_INFO(recovery_diag::logger(),
                    "[IMU_RECOVERY][COMMIT] Recovery committed attempt=%llu frame=%llu integration_ns=%ld accepted_scan_end_ns=%ld generation=%llu recovery_ms=%.0f propagated_scans=%zu skipped_scans=%zu formal_cursor_before_ns=%ld formal_cursor_delta_ns=%lld imu_need_init=%d",
                    static_cast<unsigned long long>(diag.attempt_id),
                    static_cast<unsigned long long>(snapshot.consumed_frame),
                    static_cast<long>(snapshot.consumed_lidar_ns),
                    static_cast<long>(snapshot.last_valid_lidar_ns),
                    static_cast<unsigned long long>(diag.gap_generation),
                    diag.attempt_start_wall_ns != 0 ?
                        recovery_diag::to_ms(diag.last_commit_wall_ns - diag.attempt_start_wall_ns) : 0.,
                    diag.scans_propagated, recovery_candidate.skipped_scans,
                    static_cast<long>(cursor_before_ns - snapshot.consumed_lidar_ns),
                    static_cast<long long>(p_imu->integration_end_time_ns()),
                    p_imu->propagation_context().has_imu_reference ? 0 : 1);
                committed = true;
            }
        } catch (const std::exception &error) {
            staging_error = error.what();
        }
    }
    if (committed) return;
    // Failure handling runs outside the sensor-buffer lock: the reset helpers
    // take it themselves.
    recovery_quality_window.reset();
    ++recovery_candidate.commit_failures;
    diag.validation_blocker = staging_error.empty() ? "COMMIT_REJECTED" : "COMMIT_STAGING_EXCEPTION";
    if (staging_error.empty()) {
        RCLCPP_WARN(recovery_diag::logger(),
            "[IMU_RECOVERY][COMMIT_ROLLBACK] attempt=%llu stage=REJECTED reason=%s failures=%zu/%zu candidate_integration_ns=%lld accepted_scan_end_ns=%lld formal_integration_ns=%lld formal_cursor_ns=%lld formal_state_untouched=true",
            static_cast<unsigned long long>(diag.attempt_id), commit_failure ? commit_failure : "UNSPECIFIED",
            recovery_candidate.commit_failures, recovery_prior_config.maximum_commit_failures,
            static_cast<long long>(recovery_candidate.consumed_imu_time_ns),
            static_cast<long long>(recovery_candidate.last_accepted_scan_end_ns),
            static_cast<long long>(p_imu->integration_end_time_ns()),
            static_cast<long long>(recovery_commit_cursor.lidar_ns));
    } else {
        RCLCPP_ERROR(recovery_diag::logger(),
            "[IMU_RECOVERY][COMMIT_ROLLBACK] attempt=%llu stage=STAGING_EXCEPTION error=%s failures=%zu/%zu formal_state_untouched=true",
            static_cast<unsigned long long>(diag.attempt_id), staging_error.c_str(),
            recovery_candidate.commit_failures, recovery_prior_config.maximum_commit_failures);
    }
    if (recovery_candidate.commit_failures >= recovery_prior_config.maximum_commit_failures)
        reset_failed_recovery_sequence("COMMIT_RETRY_EXHAUSTED");
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI());
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
        laserCloudmsg.header.frame_id = odom_frame_id;
        pubLaserCloudFull->publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    /*
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
    */
}

void publish_frame_body(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = body_frame_id;
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = get_ros_time(lidar_end_time);
    laserCloudFullRes3.header.frame_id = odom_frame_id;
    pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void publish_map(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap)
{
    PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
    int size = laserCloudFullRes->points.size();
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                            &laserCloudWorld->points[i]);
    }
    *pcl_wait_pub += *laserCloudWorld;

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*pcl_wait_pub, laserCloudmsg);
    // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = odom_frame_id;
    pubLaserCloudMap->publish(laserCloudmsg);

    // sensor_msgs::msg::PointCloud2 laserCloudMap;
    // pcl::toROSMsg(*featsFromMap, laserCloudMap);
    // laserCloudMap.header.stamp = get_ros_time(lidar_end_time);
    // laserCloudMap.header.frame_id = odom_frame_id;
    // pubLaserCloudMap->publish(laserCloudMap);
}

void save_to_pcd()
{
    pcl::PCDWriter pcd_writer;
    pcd_writer.writeBinary(map_file_path, *pcl_wait_pub);
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped)
{
    odomAftMapped.header.frame_id = odom_frame_id;
    odomAftMapped.child_frame_id = body_frame_id;
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    const auto P = kf.get_P();
    const Eigen::Matrix3d R_odom_imu = state_point.rot.toRotationMatrix();
    // FAST-LIO uses a right SO(3) perturbation, R' = R Exp(dtheta_imu).
    // ROS pose angular errors are expressed in odom axes, so transform the
    // full 6x6 covariance, including position/angle cross blocks, with
    // J_pose = diag(I, R_odom_imu).
    Eigen::Matrix<double, 6, 6> pose_jacobian = Eigen::Matrix<double, 6, 6>::Identity();
    pose_jacobian.block<3, 3>(3, 3) = R_odom_imu;
    Eigen::Matrix<double, 6, 6> pose_covariance =
        pose_jacobian * P.block<6, 6>(0, 0) * pose_jacobian.transpose();
    pose_covariance = 0.5 * (pose_covariance + pose_covariance.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> pose_solver(pose_covariance);
    if (pose_solver.info() == Eigen::Success && pose_solver.eigenvalues().allFinite()) {
        pose_covariance = pose_solver.eigenvectors() *
            pose_solver.eigenvalues().cwiseMax(0.0).asDiagonal() * pose_solver.eigenvectors().transpose();
    } else {
        // Invalid output covariance is represented as large uncertainty,
        // never as a falsely certain all-zero matrix.
        pose_covariance.setIdentity();
        pose_covariance *= 1e6;
    }
    for (int row = 0; row < 6; ++row)
      for (int col = 0; col < 6; ++col)
        odomAftMapped.pose.covariance[row * 6 + col] = pose_covariance(row, col);

    const Eigen::Vector3d velocity_odom(state_point.vel(0), state_point.vel(1), state_point.vel(2));
    const Eigen::Vector3d velocity_imu = R_odom_imu.transpose() * velocity_odom;
    odomAftMapped.twist.twist.linear.x = velocity_imu.x();
    odomAftMapped.twist.twist.linear.y = velocity_imu.y();
    odomAftMapped.twist.twist.linear.z = velocity_imu.z();
    odomAftMapped.twist.twist.angular.x = 0.0;
    odomAftMapped.twist.twist.angular.y = 0.0;
    odomAftMapped.twist.twist.angular.z = 0.0;
    const bool have_gyro_measurement = !Measures.imu.empty();
    if (have_gyro_measurement) {
        const auto &imu = Measures.imu.back();
        odomAftMapped.twist.twist.angular.x = imu->angular_velocity.x - state_point.bg(0);
        odomAftMapped.twist.twist.angular.y = imu->angular_velocity.y - state_point.bg(1);
        odomAftMapped.twist.twist.angular.z = imu->angular_velocity.z - state_point.bg(2);
    }
    Eigen::Matrix<double, 6, 23> twist_jacobian = Eigen::Matrix<double, 6, 23>::Zero();
    // v_imu = R^T v_odom gives dv_imu/dtheta_imu = [v_imu]_x for the
    // right perturbation convention. Keep all state cross-covariances below.
    twist_jacobian.block<3, 3>(0, 3) <<
        0.0, -velocity_imu.z(), velocity_imu.y(),
        velocity_imu.z(), 0.0, -velocity_imu.x(),
        -velocity_imu.y(), velocity_imu.x(), 0.0;
    twist_jacobian.block<3, 3>(0, 12) = R_odom_imu.transpose();
    twist_jacobian.block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity();
    Eigen::Matrix<double, 6, 6> twist_covariance = twist_jacobian * P * twist_jacobian.transpose();
    // gyro measurement noise is independent of the filter state; when a scan
    // has no gyro sample, report large angular-rate uncertainty instead of
    // implying that the zero-filled angular velocity is exact.
    twist_covariance.block<3, 3>(3, 3) +=
        (have_gyro_measurement ? gyr_cov : 1e3) * Eigen::Matrix3d::Identity();
    twist_covariance = 0.5 * (twist_covariance + twist_covariance.transpose());
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> twist_solver(twist_covariance);
    if (twist_solver.info() == Eigen::Success && twist_solver.eigenvalues().allFinite()) {
        twist_covariance = twist_solver.eigenvectors() *
            twist_solver.eigenvalues().cwiseMax(0.0).asDiagonal() * twist_solver.eigenvectors().transpose();
    } else {
        twist_covariance.setIdentity();
        twist_covariance *= 1e6;
    }
    for (int row = 0; row < 6; ++row)
      for (int col = 0; col < 6; ++col)
        odomAftMapped.twist.covariance[row * 6 + col] = twist_covariance(row, col);
    pubOdomAftMapped->publish(odomAftMapped);
}

void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = get_ros_time(lidar_end_time); // ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = odom_frame_id;

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        path.header.stamp = msg_body_pose.header.stamp;
        pubPath->publish(path);
    }
}

// Estimator-thread-owned configuration and diagnostics.
static double geometry_rotation_scale_m = 5.0;
static double geometry_min_ratio = 0.01;
static bool geometry_downweight_enabled = true;
static fast_lio_geometry::Result geometry_observability;

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    laserCloudOri->reserve(feats_down_size);
    corr_normvect->reserve(feats_down_size);
    point_match_filter_reason.assign(static_cast<size_t>(feats_down_size), uint8_t{0});
    valid_plane_count = 0;
    match_candidate_count = 0;
    match_rejected_neighbor_count = 0;
    match_rejected_distance_count = 0;
    match_rejected_plane_count = 0;
    match_rejected_residual_count = 0;
    res_last.assign(static_cast<size_t>(feats_down_size), std::numeric_limits<float>::quiet_NaN());
    std::vector<uint8_t> point_search_called(static_cast<size_t>(feats_down_size), uint8_t{0});
    std::vector<uint8_t> point_cached_neighbors_reused(static_cast<size_t>(feats_down_size), uint8_t{0});
    std::vector<size_t> point_neighbor_count(static_cast<size_t>(feats_down_size), 0);
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            // A fresh search replaces the prior iteration's cache and flags for
            // this point. Non-converged iterations intentionally reuse them.
            point_selected_surf[static_cast<size_t>(i)] = 0;
            point_match_candidate[static_cast<size_t>(i)] = 0;
            points_near.clear();
            point_search_called[static_cast<size_t>(i)] = 1;
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_neighbor_count[static_cast<size_t>(i)] = points_near.size();
            if (points_near.size() < NUM_MATCH_POINTS) {
                point_match_filter_reason[i] = 1; // insufficient neighbors
            } else if (pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5) {
                point_match_filter_reason[i] = 2; // nearest-neighbor distance gate
            } else {
                point_match_candidate[i] = 1;
                point_selected_surf[i] = true;
            }
        } else if (point_selected_surf[static_cast<size_t>(i)] &&
                   points_near.size() >= static_cast<size_t>(NUM_MATCH_POINTS)) {
            point_cached_neighbors_reused[static_cast<size_t>(i)] = 1;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            const double denominator = std::sqrt(p_body.norm());
            const float s = denominator > 1e-6 && std::isfinite(pd2)
                ? static_cast<float>(1.0 - 0.9 * std::fabs(pd2) / denominator)
                : -std::numeric_limits<float>::infinity();

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = std::fabs(pd2);
            } else point_match_filter_reason[i] = 4; // point-to-plane residual gate
        } else point_match_filter_reason[i] = 3; // plane fit rejected
    }
    
    effct_feat_num = 0;
    MatchIterationDiagnostic iteration_diagnostic;
    iteration_diagnostic.iteration = match_iteration_index++;
    iteration_diagnostic.converge = ekfom_data.converge;

    for (int i = 0; i < feats_down_size; i++)
    {
        const size_t index = static_cast<size_t>(i);
        ++match_search_diagnostics.points_entered_match_loop;
        if (!point_search_called[index]) {
            if (point_cached_neighbors_reused[index]) {
                ++iteration_diagnostic.cached_neighbors_reused;
                ++match_search_diagnostics.cached_neighbors_reused;
            } else {
                ++match_search_diagnostics.points_skipped_before_search;
                ++iteration_diagnostic.skipped_without_cache;
            }
        } else {
            ++iteration_diagnostic.nearest_search_calls;
            ++match_search_diagnostics.nearest_search_calls;
            match_search_diagnostics.nearest_search_returned_points += point_neighbor_count[index];
            if (point_neighbor_count[index] == 0)
                ++match_search_diagnostics.nearest_search_empty;
            if (point_neighbor_count[index] < static_cast<size_t>(NUM_MATCH_POINTS))
                ++match_search_diagnostics.nearest_search_insufficient_neighbors;
            if (point_match_filter_reason[index] == 2)
                ++match_search_diagnostics.nearest_search_distance_rejected;
        }
        if (point_match_filter_reason[i] == 1) ++match_rejected_neighbor_count;
        else if (point_match_filter_reason[i] == 2) ++match_rejected_distance_count;
        else if (point_match_filter_reason[i] == 3) ++match_rejected_plane_count;
        else if (point_match_filter_reason[i] == 4) ++match_rejected_residual_count;
        if (point_match_candidate[i]) ++match_candidate_count;
        if (point_selected_surf[i])
        {
            laserCloudOri->push_back(feats_down_body->points[i]);
            corr_normvect->push_back(normvec->points[i]);
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }
    ++match_search_diagnostics.callback_count;
    if (!ekfom_data.converge)
        ++match_search_diagnostics.matching_not_converged_callbacks;
    valid_plane_count = static_cast<size_t>(effct_feat_num);

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        iteration_diagnostic.match_candidate_count = std::count(
            point_match_candidate.begin(), point_match_candidate.end(), uint8_t{1});
        iteration_diagnostic.effective_measurement_count = 0;
        iteration_diagnostic.update_applied = false;
        match_iteration_diagnostics.push_back(iteration_diagnostic);
        return;
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);
    iteration_diagnostic.match_candidate_count = std::count(
        point_match_candidate.begin(), point_match_candidate.end(), uint8_t{1});
    iteration_diagnostic.effective_measurement_count = static_cast<size_t>(effct_feat_num);
    iteration_diagnostic.update_applied = ekfom_data.valid;
    match_iteration_diagnostics.push_back(iteration_diagnostic);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    if (geometry_downweight_enabled && !extrinsic_est_en) {
        geometry_observability = fast_lio_geometry::downweight(
            ekfom_data.h_x, ekfom_data.h, geometry_rotation_scale_m, geometry_min_ratio);
        if (!geometry_observability.valid) ekfom_data.valid = false;
    }
    solve_time += omp_get_wtime() - solve_start_;
}

class LaserMappingNode : public rclcpp::Node
{
public:
    LaserMappingNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : Node("laser_mapping", options)
    {
        this->declare_parameter<bool>("publish.path_en", true);
        this->declare_parameter<bool>("publish.imu_propagation_seed", false);
        this->declare_parameter<bool>("publish.effect_map_en", false);
        this->declare_parameter<bool>("publish.map_en", false);
        this->declare_parameter<bool>("publish.scan_publish_en", true);
        this->declare_parameter<bool>("publish.dense_publish_en", true);
        this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);
        body_without_world_ = this->declare_parameter<bool>("publish.body_without_world", false);
        this->declare_parameter<int>("max_iteration", 4);
        this->declare_parameter<string>("map_file_path", "");
        this->declare_parameter<string>("common.lid_topic", "/livox/lidar");
        this->declare_parameter<string>("common.imu_topic", "/livox/imu");
        this->declare_parameter<string>("common.odom_frame", "odom");
        this->declare_parameter<string>("common.body_frame", "imu_link");
        this->declare_parameter<bool>("common.time_sync_en", false);
        this->declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
        this->declare_parameter<double>("filter_size_corner", 0.5);
        this->declare_parameter<double>("filter_size_surf", 0.5);
        this->declare_parameter<double>("filter_size_map", 0.5);
        this->declare_parameter<double>("cube_side_length", 200.);
        this->declare_parameter<float>("mapping.det_range", 300.);
        this->declare_parameter<double>("mapping.fov_degree", 180.);
        this->declare_parameter<double>("mapping.gyr_cov", 0.1);
        this->declare_parameter<double>("mapping.acc_cov", 0.1);
        this->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
        this->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
        this->declare_parameter<double>("preprocess.blind", 0.01);
        this->declare_parameter<int>("preprocess.lidar_type", AVIA);
        this->declare_parameter<int>("preprocess.scan_line", 16);
        this->declare_parameter<int>("preprocess.timestamp_unit", US);
        this->declare_parameter<int>("preprocess.scan_rate", 10);
        this->declare_parameter<int>("point_filter_num", 2);
        this->declare_parameter<bool>("feature_extract_enable", false);
        this->declare_parameter<bool>("runtime_pos_log_enable", false);
        this->declare_parameter<bool>("diagnostics_enabled", false);
        async_preview_publish_ = this->declare_parameter<bool>("scheduler.async_preview_publish", false);
        async_body_publish_ = this->declare_parameter<bool>("scheduler.async_body_publish", false);
        body_max_age_s_ = this->declare_parameter<double>("scheduler.body_max_age_s", 0.30);
        if (!std::isfinite(body_max_age_s_) || body_max_age_s_ <= 0. || body_max_age_s_ > 0.30)
            throw std::runtime_error("scheduler.body_max_age_s must be in (0, 0.30]");
        this->declare_parameter<double>("sync.mid360_imu_wait_timeout_s", 0.5);
        recovery_quality_config.minimum_frames = this->declare_parameter<int>("recovery.quality.minimum_frames", recovery_quality_config.minimum_frames);
        if (!std::isfinite(recovery_quality_config.minimum_frames) || recovery_quality_config.minimum_frames <= 0) throw std::runtime_error("invalid recovery.quality.minimum_frames");
        recovery_quality_config.minimum_span_s = this->declare_parameter<double>("recovery.quality.minimum_span_s", recovery_quality_config.minimum_span_s);
        if (!std::isfinite(recovery_quality_config.minimum_span_s) || recovery_quality_config.minimum_span_s <= 0) throw std::runtime_error("invalid recovery.quality.minimum_span_s");
        recovery_quality_config.maximum_residual_m = this->declare_parameter<double>("recovery.quality.maximum_residual_m", recovery_quality_config.maximum_residual_m);
        if (!std::isfinite(recovery_quality_config.maximum_residual_m) || recovery_quality_config.maximum_residual_m <= 0) throw std::runtime_error("invalid recovery.quality.maximum_residual_m");
        recovery_quality_config.minimum_planes = this->declare_parameter<int>("recovery.quality.minimum_planes", recovery_quality_config.minimum_planes);
        if (!std::isfinite(recovery_quality_config.minimum_planes) || recovery_quality_config.minimum_planes <= 0) throw std::runtime_error("invalid recovery.quality.minimum_planes");
        recovery_quality_config.minimum_geometry_ratio = this->declare_parameter<double>("recovery.quality.minimum_geometry_ratio", recovery_quality_config.minimum_geometry_ratio);
        if (!std::isfinite(recovery_quality_config.minimum_geometry_ratio) || recovery_quality_config.minimum_geometry_ratio <= 0) throw std::runtime_error("invalid recovery.quality.minimum_geometry_ratio");
        recovery_quality_config.maximum_speed_mps = this->declare_parameter<double>("recovery.quality.maximum_speed_mps", recovery_quality_config.maximum_speed_mps);
        if (!std::isfinite(recovery_quality_config.maximum_speed_mps) || recovery_quality_config.maximum_speed_mps <= 0) throw std::runtime_error("invalid recovery.quality.maximum_speed_mps");
        recovery_quality_config.maximum_acceleration_mps2 = this->declare_parameter<double>("recovery.quality.maximum_acceleration_mps2", recovery_quality_config.maximum_acceleration_mps2);
        if (!std::isfinite(recovery_quality_config.maximum_acceleration_mps2) || recovery_quality_config.maximum_acceleration_mps2 <= 0) throw std::runtime_error("invalid recovery.quality.maximum_acceleration_mps2");
        recovery_quality_config.maximum_position_error_m = this->declare_parameter<double>("recovery.quality.maximum_position_error_m", recovery_quality_config.maximum_position_error_m);
        if (!std::isfinite(recovery_quality_config.maximum_position_error_m) || recovery_quality_config.maximum_position_error_m <= 0) throw std::runtime_error("invalid recovery.quality.maximum_position_error_m");
        recovery_quality_config.maximum_angular_rate_radps = this->declare_parameter<double>("recovery.quality.maximum_angular_rate_radps", recovery_quality_config.maximum_angular_rate_radps);
        if (!std::isfinite(recovery_quality_config.maximum_angular_rate_radps) || recovery_quality_config.maximum_angular_rate_radps <= 0) throw std::runtime_error("invalid recovery.quality.maximum_angular_rate_radps");
        recovery_quality_config.maximum_gyro_bias_radps = this->declare_parameter<double>("recovery.quality.maximum_gyro_bias_radps", recovery_quality_config.maximum_gyro_bias_radps);
        if (!std::isfinite(recovery_quality_config.maximum_gyro_bias_radps) || recovery_quality_config.maximum_gyro_bias_radps <= 0) throw std::runtime_error("invalid recovery.quality.maximum_gyro_bias_radps");
        recovery_quality_config.maximum_accel_bias_mps2 = this->declare_parameter<double>("recovery.quality.maximum_accel_bias_mps2", recovery_quality_config.maximum_accel_bias_mps2);
        if (!std::isfinite(recovery_quality_config.maximum_accel_bias_mps2) || recovery_quality_config.maximum_accel_bias_mps2 <= 0) throw std::runtime_error("invalid recovery.quality.maximum_accel_bias_mps2");
        recovery_quality_config.maximum_gravity_tilt_rad = this->declare_parameter<double>("recovery.quality.maximum_gravity_tilt_rad", recovery_quality_config.maximum_gravity_tilt_rad);
        if (!std::isfinite(recovery_quality_config.maximum_gravity_tilt_rad) || recovery_quality_config.maximum_gravity_tilt_rad <= 0) throw std::runtime_error("invalid recovery.quality.maximum_gravity_tilt_rad");
        recovery_quality_config.covariance_symmetry_tolerance = this->declare_parameter<double>("recovery.quality.covariance_symmetry_tolerance", recovery_quality_config.covariance_symmetry_tolerance);
        if (!std::isfinite(recovery_quality_config.covariance_symmetry_tolerance) || recovery_quality_config.covariance_symmetry_tolerance <= 0) throw std::runtime_error("invalid recovery.quality.covariance_symmetry_tolerance");
        recovery_quality_config.covariance_psd_tolerance = this->declare_parameter<double>("recovery.quality.covariance_psd_tolerance", recovery_quality_config.covariance_psd_tolerance);
        if (!std::isfinite(recovery_quality_config.covariance_psd_tolerance) || recovery_quality_config.covariance_psd_tolerance <= 0) throw std::runtime_error("invalid recovery.quality.covariance_psd_tolerance");
        recovery_quality_config.accept_tolerable_gap_propagation = this->declare_parameter<bool>(
            "recovery.quality.accept_tolerable_gap_propagation",
            recovery_quality_config.accept_tolerable_gap_propagation);
        recovery_quality_config.maximum_lidar_age_s = this->declare_parameter<double>("recovery.quality.maximum_lidar_age_s", recovery_quality_config.maximum_lidar_age_s);
        if (!std::isfinite(recovery_quality_config.maximum_lidar_age_s) || recovery_quality_config.maximum_lidar_age_s <= 0) throw std::runtime_error("invalid recovery.quality.maximum_lidar_age_s");
        this->declare_parameter<double>("recovery.max_imu_gap_s", 0.080);
        this->declare_parameter<double>("recovery.overall_timeout_s", 8.0);
        this->declare_parameter<double>("recovery.waiting_timeout_s", 3.0);
        this->declare_parameter<double>("recovery.no_progress_timeout_s", 2.0);
        this->declare_parameter<int>("recovery.max_timeout_retries", 1);
        this->declare_parameter<int>("recovery.required_frames", 5);
        this->declare_parameter<double>("recovery.required_duration_s", 0.5);
        this->declare_parameter<int>("recovery.max_imu_samples", 4096);
        this->declare_parameter<int>("recovery.max_lidar_frames", 32);
        this->declare_parameter<double>("recovery.candidate_wait_timeout_s", 0.5);
        this->declare_parameter<int>("recovery.max_candidate_scans", 25);
        this->declare_parameter<double>("recovery.max_candidate_duration_s", 3.0);
        this->declare_parameter<double>("recovery.prior_position_variance", 4.0);
        this->declare_parameter<double>("recovery.prior_orientation_variance", 0.25);
        this->declare_parameter<double>("recovery.prior_velocity_variance", 4.0);
        this->declare_parameter<double>("imu_history.duration_s", 0.5);
        this->declare_parameter<int>("imu_history.max_nodes", 256);
        this->declare_parameter<double>("imu_gap.normal_gap_s", 0.015);
        this->declare_parameter<double>("imu_gap.max_tolerable_gap_s", 0.080);
        this->declare_parameter<double>("imu_gap.gyr_noise_density_sq", 0.01);
        this->declare_parameter<double>("imu_gap.acc_noise_density_sq", 0.25);
        this->declare_parameter<double>("imu_gap.max_degraded_duration_s", 1.0);
        this->declare_parameter<int>("imu_gap.max_degraded_frames", 10);
        this->declare_parameter<bool>("mapping.extrinsic_est_en", true);
        geometry_downweight_enabled = this->declare_parameter<bool>("mapping.geometry_downweight", true);
        geometry_min_ratio = this->declare_parameter<double>("mapping.geometry_min_ratio", 0.01);
        geometry_rotation_scale_m = this->declare_parameter<double>("mapping.geometry_rotation_scale_m", 5.0);
        if (!std::isfinite(geometry_min_ratio) || geometry_min_ratio <= 0 || geometry_min_ratio > 1 ||
            !std::isfinite(geometry_rotation_scale_m) || geometry_rotation_scale_m <= 0)
            throw std::invalid_argument("Invalid FAST-LIO geometry thresholds");
        this->declare_parameter<bool>("pcd_save.pcd_save_en", false);
        this->declare_parameter<int>("pcd_save.interval", -1);
        this->declare_parameter<vector<double>>("mapping.extrinsic_T", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_R", vector<double>());
        this->declare_parameter<vector<double>>("initialization.base_imu_T", vector<double>());
        this->declare_parameter<vector<double>>("initialization.base_imu_R", vector<double>());

        this->get_parameter_or<bool>("publish.path_en", path_en, true);
        this->get_parameter_or<bool>("publish.effect_map_en", effect_pub_en, false);
        this->get_parameter_or<double>("sync.mid360_imu_wait_timeout_s", mid360_sync_wait_timeout_s, 0.5);
        mid360_sync_wait_timeout_s = std::max(0.05, mid360_sync_wait_timeout_s);
        int recovery_max_imu_samples = 4096;
        int recovery_max_lidar_frames = 32;
        int recovery_max_candidate_scans = 25;
        double recovery_max_candidate_duration_s = 3.0;
        double recovery_overall_timeout_s = 8.0, recovery_waiting_timeout_s = 3.0;
        double recovery_no_progress_timeout_s = 2.0;
        int recovery_max_timeout_retries = 1;
        this->get_parameter_or<double>("recovery.max_imu_gap_s", recovery_max_imu_gap_s, 0.080);
        this->get_parameter_or<int>("recovery.required_frames", recovery_required_frames, 5);
        this->get_parameter_or<double>("recovery.required_duration_s", recovery_required_duration_s, 0.5);
        this->get_parameter_or<int>("recovery.max_imu_samples", recovery_max_imu_samples, 4096);
        this->get_parameter_or<int>("recovery.max_lidar_frames", recovery_max_lidar_frames, 32);
        this->get_parameter_or<double>("recovery.candidate_wait_timeout_s", recovery_candidate_wait_timeout_s, 0.5);
        this->get_parameter_or<int>("recovery.max_candidate_scans", recovery_max_candidate_scans, 25);
        this->get_parameter_or<double>("recovery.max_candidate_duration_s", recovery_max_candidate_duration_s, 3.0);
        this->get_parameter_or<double>("recovery.overall_timeout_s", recovery_overall_timeout_s, 8.0);
        this->get_parameter_or<double>("recovery.waiting_timeout_s", recovery_waiting_timeout_s, 3.0);
        this->get_parameter_or<double>("recovery.no_progress_timeout_s", recovery_no_progress_timeout_s, 2.0);
        this->get_parameter_or<int>("recovery.max_timeout_retries", recovery_max_timeout_retries, 1);
        this->get_parameter_or<double>("recovery.prior_position_variance", recovery_prior_config.position_variance, 4.0);
        this->get_parameter_or<double>("recovery.prior_orientation_variance", recovery_prior_config.orientation_variance, 0.25);
        this->get_parameter_or<double>("recovery.prior_velocity_variance", recovery_prior_config.velocity_variance, 4.0);
        if (!std::isfinite(recovery_max_imu_gap_s) || recovery_max_imu_gap_s <= 0.0 ||
            recovery_required_frames < 1 || !std::isfinite(recovery_required_duration_s) ||
            recovery_required_duration_s <= 0.0 || recovery_max_imu_samples < 2 ||
            recovery_max_lidar_frames < 1 || !std::isfinite(recovery_candidate_wait_timeout_s) ||
            recovery_candidate_wait_timeout_s <= 0.0 || recovery_max_candidate_scans < 1 ||
            !std::isfinite(recovery_max_candidate_duration_s) || recovery_max_candidate_duration_s <= 0.0 ||
            !std::isfinite(recovery_overall_timeout_s) || recovery_overall_timeout_s <= 0.0 ||
            !std::isfinite(recovery_waiting_timeout_s) || recovery_waiting_timeout_s <= 0.0 ||
            !std::isfinite(recovery_no_progress_timeout_s) || recovery_no_progress_timeout_s <= 0.0 ||
            recovery_max_timeout_retries < 0)
            throw std::runtime_error("recovery timing thresholds and buffer capacities must be positive");
        if (recovery_waiting_timeout_s >= recovery_overall_timeout_s ||
            recovery_no_progress_timeout_s >= recovery_overall_timeout_s)
            throw std::runtime_error("recovery.overall_timeout_s must exceed waiting and no-progress timeouts");
        recovery_prior_config.maximum_scans = static_cast<size_t>(recovery_max_candidate_scans);
        recovery_prior_config.maximum_duration_ns = static_cast<int64_t>(recovery_max_candidate_duration_s * 1e9);
        recovery_prior_config.candidate_timeout_ns = static_cast<int64_t>(recovery_candidate_wait_timeout_s * 1e9);
        RecoveryWatchdogConfig watchdog_config;
        watchdog_config.waiting_timeout_ns = static_cast<int64_t>(recovery_waiting_timeout_s * 1e9);
        watchdog_config.no_progress_timeout_ns = static_cast<int64_t>(recovery_no_progress_timeout_s * 1e9);
        watchdog_config.overall_timeout_ns = static_cast<int64_t>(recovery_overall_timeout_s * 1e9);
        watchdog_config.max_retries = static_cast<size_t>(recovery_max_timeout_retries);
        recovery_watchdog.configure(watchdog_config);
        this->get_parameter_or<double>("imu_history.duration_s", recovery_imu_history_duration_s, 0.5);
        int imu_history_max_nodes = 256;
        this->get_parameter_or<int>("imu_history.max_nodes", imu_history_max_nodes, 256);
        recovery_imu_history_max_nodes = static_cast<size_t>(std::max(2, imu_history_max_nodes));
        if (!std::isfinite(recovery_imu_history_duration_s) || recovery_imu_history_duration_s <= 0.0 || imu_history_max_nodes < 2)
            throw std::runtime_error("imu_history.duration_s must be positive and imu_history.max_nodes >= 2");
        p_imu->set_history_limits(recovery_imu_history_duration_s, recovery_imu_history_max_nodes);
        double imu_normal_gap_s = 0.015, imu_max_tolerable_gap_s = 0.080;
        double gap_gyr_noise_density_sq = 0.01, gap_acc_noise_density_sq = 0.25;
        this->get_parameter_or<double>("imu_gap.normal_gap_s", imu_normal_gap_s, 0.015);
        this->get_parameter_or<double>("imu_gap.max_tolerable_gap_s", imu_max_tolerable_gap_s, 0.080);
        this->get_parameter_or<double>("imu_gap.gyr_noise_density_sq", gap_gyr_noise_density_sq, 0.01);
        this->get_parameter_or<double>("imu_gap.acc_noise_density_sq", gap_acc_noise_density_sq, 0.25);
        this->get_parameter_or<double>("imu_gap.max_degraded_duration_s", max_degraded_duration_s_, 1.0);
        this->get_parameter_or<int>("imu_gap.max_degraded_frames", max_degraded_frames_, 10);
        if (!std::isfinite(imu_normal_gap_s) || !std::isfinite(imu_max_tolerable_gap_s) ||
            imu_normal_gap_s <= 0.0 || imu_max_tolerable_gap_s < imu_normal_gap_s ||
            imu_max_tolerable_gap_s > 0.080 ||
            !std::isfinite(gap_gyr_noise_density_sq) || gap_gyr_noise_density_sq < 0.0 ||
            !std::isfinite(gap_acc_noise_density_sq) || gap_acc_noise_density_sq < 0.0 ||
            !std::isfinite(max_degraded_duration_s_) || max_degraded_duration_s_ <= 0.0 ||
            max_degraded_frames_ < 1)
            throw std::runtime_error("invalid imu_gap timing, process-noise, or degradation limits");
        p_imu->set_gap_tolerance(imu_normal_gap_s, imu_max_tolerable_gap_s,
            gap_gyr_noise_density_sq, gap_acc_noise_density_sq);
        recovery_imu_normal_gap_s = imu_normal_gap_s;
        recovery_imu_max_gap_s = imu_max_tolerable_gap_s;
        if (std::abs(recovery_max_imu_gap_s - imu_max_tolerable_gap_s) > 1e-9)
            RCLCPP_WARN(this->get_logger(),
                "[IMU_RECOVERY][CONFIG] recovery.max_imu_gap_s=%.3f is deprecated and ignored; recovery collection shares imu_gap.max_tolerable_gap_s=%.3f",
                recovery_max_imu_gap_s, imu_max_tolerable_gap_s);
        // Recovery collection uses exactly the propagation boundaries: gaps up to
        // the hard bound stay usable and are integrated with gap process noise;
        // normal cadence is only a classification boundary, never a data gate.
        recovery_context.configure(imu_max_tolerable_gap_s,
            static_cast<size_t>(recovery_required_frames), recovery_required_duration_s,
            static_cast<size_t>(recovery_max_imu_samples), static_cast<size_t>(recovery_max_lidar_frames),
            recovery_candidate_wait_timeout_s, imu_normal_gap_s);
        recovery_gap_gyr_noise_density_sq = gap_gyr_noise_density_sq;
        recovery_gap_acc_noise_density_sq = gap_acc_noise_density_sq;
        degradation_guard_.configure(max_degraded_duration_s_,
            static_cast<size_t>(max_degraded_frames_));
        this->get_parameter_or<bool>("publish.map_en", map_pub_en, false);
        this->get_parameter_or<bool>("publish.scan_publish_en", scan_pub_en, true);
        this->get_parameter_or<bool>("publish.dense_publish_en", dense_pub_en, true);
        this->get_parameter_or<bool>("publish.scan_bodyframe_pub_en", scan_body_pub_en, true);
        this->get_parameter_or<int>("max_iteration", NUM_MAX_ITERATIONS, 4);
        this->get_parameter_or<string>("map_file_path", map_file_path, "");
        this->get_parameter_or<string>("common.lid_topic", lid_topic, "/livox/lidar");
        this->get_parameter_or<string>("common.imu_topic", imu_topic,"/livox/imu");
        this->get_parameter_or<string>("common.odom_frame", odom_frame_id, "odom");
        this->get_parameter_or<string>("common.body_frame", body_frame_id, "imu_link");
        this->get_parameter_or<bool>("common.time_sync_en", time_sync_en, false);
        this->get_parameter_or<double>("common.time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
        this->get_parameter_or<double>("filter_size_corner",filter_size_corner_min,0.5);
        this->get_parameter_or<double>("filter_size_surf",filter_size_surf_min,0.5);
        this->get_parameter_or<double>("filter_size_map",filter_size_map_min,0.5);
        this->get_parameter_or<double>("cube_side_length",cube_len,200.f);
        this->get_parameter_or<float>("mapping.det_range",DET_RANGE,300.f);
        this->get_parameter_or<double>("mapping.fov_degree",fov_deg,180.f);
        this->get_parameter_or<double>("mapping.gyr_cov",gyr_cov,0.1);
        this->get_parameter_or<double>("mapping.acc_cov",acc_cov,0.1);
        this->get_parameter_or<double>("mapping.b_gyr_cov",b_gyr_cov,0.0001);
        this->get_parameter_or<double>("mapping.b_acc_cov",b_acc_cov,0.0001);
        this->get_parameter_or<double>("preprocess.blind", p_pre->blind, 0.01);
        this->get_parameter_or<int>("preprocess.lidar_type", p_pre->lidar_type, AVIA);
        this->get_parameter_or<int>("preprocess.scan_line", p_pre->N_SCANS, 16);
        this->get_parameter_or<int>("preprocess.timestamp_unit", p_pre->time_unit, US);
        this->get_parameter_or<int>("preprocess.scan_rate", p_pre->SCAN_RATE, 10);
        this->get_parameter_or<int>("point_filter_num", p_pre->point_filter_num, 2);
        this->get_parameter_or<bool>("feature_extract_enable", p_pre->feature_enabled, false);
        this->get_parameter_or<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
        this->get_parameter_or<bool>("mapping.extrinsic_est_en", extrinsic_est_en, true);
        this->get_parameter_or<bool>("pcd_save.pcd_save_en", pcd_save_en, false);
        this->get_parameter_or<int>("pcd_save.interval", pcd_save_interval, -1);
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T", extrinT, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R", extrinR, vector<double>());

        if (extrinT.size() != 3 || extrinR.size() != 9 ||
            !std::all_of(extrinT.begin(), extrinT.end(), [](double v) {return std::isfinite(v);}) ||
            !std::all_of(extrinR.begin(), extrinR.end(), [](double v) {return std::isfinite(v);})) {
            throw std::runtime_error(
                "mapping.extrinsic_T/R must be supplied from the shared sensor-mount configuration");
        }

        RCLCPP_INFO(this->get_logger(), "p_pre->lidar_type %d", p_pre->lidar_type);

        path.header.stamp = this->get_clock()->now();
        path.header.frame_id = odom_frame_id;

        // /*** variables definition ***/
        // int effect_feat_num = 0, frame_num = 0;
        // double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
        // bool flg_EKF_converged, EKF_stop_flg = 0;

        FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
        HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

        _featsArray.reset(new PointCloudXYZI());

        downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
        downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);

        Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
        p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
        const auto base_imu_t = this->get_parameter("initialization.base_imu_T").as_double_array();
        const auto base_imu_r = this->get_parameter("initialization.base_imu_R").as_double_array();
        if (base_imu_t.size() != 3 || base_imu_r.size() != 9) {
            throw std::runtime_error("initialization.base_imu_T/R must come from shared sensor mounts");
        }
        V3D initial_base_imu_t;
        M3D initial_base_imu_r;
        for (int i = 0; i < 3; ++i) {
            initial_base_imu_t(i) = base_imu_t[i];
            for (int j = 0; j < 3; ++j) initial_base_imu_r(i,j) = base_imu_r[3*i+j];
        }
        if (!initial_base_imu_t.allFinite() ||
            !fast_lio_initialization::valid_rotation(initial_base_imu_r)) {
            throw std::runtime_error("initialization.base_imu_T/R must be a finite rigid transform");
        }
        p_imu->set_initial_base_mount(initial_base_imu_t, initial_base_imu_r);
        p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
        p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
        p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
        p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

        fill(epsi, epsi+23, 0.001);
        kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

        /*** debug record ***/
        // The hardware auxiliary disables runtime logging. Never truncate
        // the navigation instance's fixed legacy files just by starting it.
        if (runtime_pos_log) {
            string pos_log_dir = root_dir + "/Log/pos_log.txt";
            fp = fopen(pos_log_dir.c_str(), "w");
            fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"), ios::out);
            fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), ios::out);
            fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"), ios::out);
            if (!fp || !fout_pre || !fout_out || !fout_dbg) {
                if (fp) { fclose(fp); fp = nullptr; }
                fout_pre.close(); fout_out.close(); fout_dbg.close();
                runtime_pos_log = false;
                RCLCPP_WARN(this->get_logger(), "Cannot open runtime logs; disabling legacy file logging");
            }
        }

        debug_stream_ = std::make_unique<lio_logging::DebugStream>(*this);
        dynamic_clear_ = std::make_unique<fast_lio_dynamic_clear::Consumer>(*this, odom_frame_id, debug_stream_.get());

        /*** ROS subscribe initialization ***/
        // The reception group moves raw ROS messages only. The estimator's
        // default group remains the sole owner of preprocessing, IMU buffers,
        // recovery transactions, EKF, ikd-Tree and map services.
        ingress_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions ingress_options;
        ingress_options.callback_group = ingress_group_;
        if (p_pre->lidar_type == AVIA)
        {
            sub_pcl_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                lid_topic, 20, [this](livox_ros_driver2::msg::CustomMsg::UniquePtr msg) {
                    sensor_inbox_.push(fast_lio_scheduler::SensorKind::lidar, SensorMessage{std::move(msg)});
                }, ingress_options);
        }
        else
        {
            sub_pcl_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                lid_topic, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::PointCloud2::UniquePtr msg) {
                    sensor_inbox_.push(fast_lio_scheduler::SensorKind::lidar, SensorMessage{std::move(msg)});
                }, ingress_options);
        }
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic, 500, [this](sensor_msgs::msg::Imu::UniquePtr msg) {
                sensor_inbox_.push(fast_lio_scheduler::SensorKind::imu, SensorMessage{std::move(msg)});
            }, ingress_options);
        pubLaserCloudFull_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_registered", 20);
        pubLaserCloudFull_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "cloud_registered_body", async_body_publish_ ?
                rclcpp::QoS(1).best_effort().durability_volatile() : rclcpp::QoS(20));
        pubLaserCloudEffect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_effected", 20);
        pubLaserCloudMap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("Laser_map", 20);
        pubOdomAftMapped_ = this->create_publisher<nav_msgs::msg::Odometry>("Odometry", 20);
        if (this->declare_parameter<bool>("publish.mapping_quality", false))
            mapping_quality_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("lio_mapping_quality", 20);
        if (this->get_parameter("publish.imu_propagation_seed").as_bool()) {
            if (time_sync_en)
                throw std::runtime_error("External IMU propagation requires fixed sensor time offset");
            seed_pub_ = this->create_publisher<fast_lio::msg::ImuPropagationSeed>(
                "imu_propagation_seed", rclcpp::SensorDataQoS().keep_last(1));
        }
        pubPath_ = this->create_publisher<nav_msgs::msg::Path>("path", 20);
        frame_diagnostics_pub_ = this->create_publisher<std_msgs::msg::String>(
            "lio_frame_diagnostics", rclcpp::QoS(10));

        //------------------------------------------------------------------------------------------------------
        auto period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / 100.0));
        timer_ = rclcpp::create_timer(this, this->get_clock(), period_ms, std::bind(&LaserMappingNode::scheduled_timer_callback, this));
        if (async_preview_publish_) {
            preview_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
            preview_timer_ = this->create_wall_timer(std::chrono::milliseconds(20),
                std::bind(&LaserMappingNode::preview_timer_callback, this), preview_group_);
        }
        RCLCPP_INFO(this->get_logger(),
            "[LIO_SCHED] ingress and estimator separated; async_preview=%d ingress_lidar_limit=%zu ingress_imu_limit=%zu",
            async_preview_publish_, kLidarQueueLimit, kImuQueueLimit);

        auto map_period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0));
        map_pub_timer_ = rclcpp::create_timer(this, this->get_clock(), map_period_ms, std::bind(&LaserMappingNode::map_publish_callback, this));

        if (this->declare_parameter<bool>("pcd_save.enable_service", true))
        map_save_srv_ = this->create_service<std_srvs::srv::Trigger>("map_save", std::bind(&LaserMappingNode::map_save_callback, this, std::placeholders::_1, std::placeholders::_2));

        (void)nav_async::Diagnostics::instance();
        if (async_body_publish_) {
            body_worker_.start([this](BodyJob job) { publish_body_job(std::move(job)); });
        }
        RCLCPP_INFO(this->get_logger(), "Node init finished.");
    }

    // Read only after executor.spin() has joined all callback workers.
    bool scheduler_failed() const noexcept { return scheduler_fault_reported_; }

    ~LaserMappingNode()
    {
        body_generation_.fetch_add(1, std::memory_order_release);
        body_worker_.stop();
        fout_out.close();
        fout_pre.close();
        if (fp) fclose(fp);
    }

private:
    void publish_propagation_seed() {
        const auto &c = p_imu->propagation_context();
        const auto stamp = rclcpp::Time(odomAftMapped.header.stamp).nanoseconds();
        // The scan timestamp is converted via double seconds; tolerate only
        // sub-microsecond rounding, not a different physical boundary.
        if (std::abs(c.integration_end_ns - stamp) > 1000 ||
            c.boundary_time_ns != c.integration_end_ns ||
            !c.boundary_acc.allFinite() || !c.boundary_gyr.allFinite() ||
            !c.mean_acc.allFinite() || c.mean_acc.norm() <= 1e-6) return;
        fast_lio::msg::ImuPropagationSeed seed;
        seed.odometry = odomAftMapped;
        seed.odometry.header.stamp = rclcpp::Time(c.integration_end_ns);
        auto vector = [](auto &out, const auto &v) {
            out.x = v[0]; out.y = v[1]; out.z = v[2];
        };
        vector(seed.accelerometer_bias, state_point.ba);
        vector(seed.gyroscope_bias, state_point.bg);
        vector(seed.gravity, state_point.grav);
        vector(seed.boundary_acceleration, c.boundary_acc);
        vector(seed.boundary_angular_velocity, c.boundary_gyr);
        seed.acceleration_scale = G_m_s2 / c.mean_acc.norm();
        seed.imu_time_offset_s = time_diff_lidar_to_imu;
        const auto &P = kf.get_P();
        seed.attitude_variance = P.block<3,3>(3,3).trace();
        seed.gyroscope_bias_variance = P.block<3,3>(15,15).trace();
        seed.accelerometer_bias_variance = P.block<3,3>(18,18).trace();
        // S2 gravity perturbation is two-dimensional; scale its variance
        // conservatively by gravity magnitude squared for acceleration units.
        seed.gravity_variance = G_m_s2 * G_m_s2 * P.block<2,2>(21,21).trace();
        seed_pub_->publish(seed);
    }

    static void write_json_number(std::ostream &out, double value) {
        if (std::isfinite(value)) out << std::setprecision(12) << value;
        else out << "null";
    }

    static int64_t sensor_time_ns(double seconds) {
        return std::isfinite(seconds) ? static_cast<int64_t>(std::llround(seconds * 1e9)) : 0;
    }

    void publish_frame_diagnostics(const std::string &outcome, int64_t monotonic_start_ns,
                                   size_t residual_count = 0,
                                   double residual_min = std::numeric_limits<double>::quiet_NaN(),
                                   double residual_p50 = std::numeric_limits<double>::quiet_NaN(),
                                   double residual_p95 = std::numeric_limits<double>::quiet_NaN(),
                                   double residual_max = std::numeric_limits<double>::quiet_NaN()) {
        if (!frame_diagnostics_pub_) return;
        const int64_t mono_end_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const int64_t scan_start_ns = sensor_time_ns(Measures.lidar_beg_time);
        const int64_t scan_end_ns = sensor_time_ns(Measures.lidar_end_time);
        double point_offset_min_ms = std::numeric_limits<double>::infinity();
        double point_offset_max_ms = -std::numeric_limits<double>::infinity();
        if (Measures.lidar) {
            for (const auto &point : Measures.lidar->points) {
                if (!std::isfinite(point.curvature)) continue;
                point_offset_min_ms = std::min(point_offset_min_ms, static_cast<double>(point.curvature));
                point_offset_max_ms = std::max(point_offset_max_ms, static_cast<double>(point.curvature));
            }
        }
        const bool have_imu = !Measures.imu.empty();
        const int64_t imu_start_ns = have_imu ? sensor_time_ns(
            rclcpp::Time(Measures.imu.front()->header.stamp).seconds()) : 0;
        const int64_t imu_end_ns = have_imu ? sensor_time_ns(
            rclcpp::Time(Measures.imu.back()->header.stamp).seconds()) : 0;
        const int64_t imu_available_end_ns = sensor_time_ns(last_timestamp_imu);
        const int64_t imu_deskew_start_ns = sensor_time_ns(p_imu->diagnostic_imu_start_time);
        const int64_t imu_deskew_end_ns = sensor_time_ns(p_imu->diagnostic_imu_end_time);
        const bool imu_stream_covers_scan = have_imu && imu_start_ns <= scan_start_ns &&
            imu_available_end_ns >= scan_end_ns;
        const bool imu_samples_directly_cover_scan = p_imu->diagnostic_imu_sample_count > 0 &&
            imu_deskew_start_ns <= scan_start_ns && imu_deskew_end_ns >= scan_end_ns;
        const auto &position = state_point.pos;
        const auto &orientation = state_point.rot.coeffs();
        const auto &velocity = state_point.vel;
        double wx = std::numeric_limits<double>::quiet_NaN();
        double wy = std::numeric_limits<double>::quiet_NaN();
        double wz = std::numeric_limits<double>::quiet_NaN();
        if (have_imu) {
            wx = Measures.imu.back()->angular_velocity.x - state_point.bg(0);
            wy = Measures.imu.back()->angular_velocity.y - state_point.bg(1);
            wz = Measures.imu.back()->angular_velocity.z - state_point.bg(2);
        }
        const double duration_ms = std::max(0.0, omp_get_wtime() - scan_processing_start_s_) * 1000.0;
        const bool have_point_offsets = current_raw_lidar_timing.point_count > 0 ||
            (std::isfinite(point_offset_min_ms) && std::isfinite(point_offset_max_ms));
        const int64_t point_offset_min_ns = current_raw_lidar_timing.point_count > 0 ?
            current_raw_lidar_timing.point_time_min_offset_ns :
            (std::isfinite(point_offset_min_ms) ? static_cast<int64_t>(std::llround(point_offset_min_ms * 1e6)) : 0);
        const int64_t point_offset_max_ns = current_raw_lidar_timing.point_count > 0 ?
            current_raw_lidar_timing.point_time_max_offset_ns :
            (std::isfinite(point_offset_max_ms) ? static_cast<int64_t>(std::llround(point_offset_max_ms * 1e6)) : 0);
        std::ostringstream json;
        json << "{\"event\":\"fast_lio_frame\",\"outcome\":\"" << outcome << "\""
             << ",\"frame_id\":" << lidar_frame_diagnostics.frame_id
             << ",\"frame_seq\":" << ++diagnostics_frame_seq_
             << ",\"ros_time_ns\":" << get_clock()->now().nanoseconds()
             << ",\"monotonic_start_ns\":" << monotonic_start_ns
             << ",\"monotonic_end_ns\":" << mono_end_ns
             << ",\"sensor_time_basis\":\"corrected_ros_sensor_stamp\""
             << ",\"scan_start_sensor_ns\":" << scan_start_ns
             << ",\"scan_end_sensor_ns\":" << scan_end_ns
             << ",\"lidar_message_stamp_sensor_ns\":" << scan_start_ns
             << ",\"lidar_timestamp_ns\":" << lidar_frame_diagnostics.lidar_timestamp_ns
             << ",\"raw_point_count\":" << lidar_frame_diagnostics.raw_point_count
             << ",\"downsampled_point_count\":" << lidar_frame_diagnostics.downsampled_point_count
             << ",\"map_size\":" << lidar_frame_diagnostics.map_size
             << ",\"match_candidate_count\":" << lidar_frame_diagnostics.match_candidate_count
             << ",\"valid_plane_count\":" << lidar_frame_diagnostics.valid_plane_count
             << ",\"geometry_available\":" << (geometry_observability.valid ? "true" : "false")
             << ",\"geometry_eigenvalue_ratio\":" << geometry_observability.ratio
             << ",\"geometry_weak_directions\":" << geometry_observability.weak_directions
             << ",\"effective_measurement_count\":" << lidar_frame_diagnostics.effective_measurement_count
             << ",\"ekf_update_applied\":" << (lidar_frame_diagnostics.ekf_update_applied ? "true" : "false")
             << ",\"state_finite_before\":" << (lidar_frame_diagnostics.state_finite_before ? "true" : "false")
             << ",\"state_finite_after\":" << (lidar_frame_diagnostics.state_finite_after ? "true" : "false")
             << ",\"covariance_finite_before\":" << (lidar_frame_diagnostics.covariance_finite_before ? "true" : "false")
             << ",\"covariance_finite_after\":" << (lidar_frame_diagnostics.covariance_finite_after ? "true" : "false")
             << ",\"match_rejected_insufficient_neighbors\":" << lidar_frame_diagnostics.rejected_neighbor_count
             << ",\"match_rejected_distance\":" << lidar_frame_diagnostics.rejected_distance_count
             << ",\"match_rejected_plane_fit\":" << lidar_frame_diagnostics.rejected_plane_count
             << ",\"match_rejected_residual_gate\":" << lidar_frame_diagnostics.rejected_residual_count
             << ",\"match_callback_count\":" << lidar_frame_diagnostics.match_callback_count
             << ",\"points_entered_match_loop\":" << lidar_frame_diagnostics.points_entered_match_loop
             << ",\"points_skipped_before_search\":" << lidar_frame_diagnostics.points_skipped_before_search
             << ",\"cached_neighbors_reused\":" << lidar_frame_diagnostics.cached_neighbors_reused
             << ",\"nearest_search_calls\":" << lidar_frame_diagnostics.nearest_search_calls
             << ",\"nearest_search_empty\":" << lidar_frame_diagnostics.nearest_search_empty
             << ",\"nearest_search_returned_points\":" << lidar_frame_diagnostics.nearest_search_returned_points
             << ",\"nearest_search_insufficient_neighbors\":" << lidar_frame_diagnostics.nearest_search_insufficient_neighbors
             << ",\"nearest_search_distance_rejected\":" << lidar_frame_diagnostics.nearest_search_distance_rejected
             << ",\"unmatched_points_unclassified\":" << lidar_frame_diagnostics.unmatched_points_unclassified
             << ",\"matching_not_converged_callbacks\":" << lidar_frame_diagnostics.matching_not_converged_callbacks
             << ",\"state_bad_before\":\"" << lidar_frame_diagnostics.state_bad_before
             << "\",\"state_bad_after\":\"" << lidar_frame_diagnostics.state_bad_after
             << "\",\"covariance_bad_before\":\"" << lidar_frame_diagnostics.covariance_bad_before
             << "\",\"covariance_bad_after\":\"" << lidar_frame_diagnostics.covariance_bad_after << "\""
             << ",\"point_time_min_offset_ns\":";
        if (have_point_offsets) json << point_offset_min_ns;
        else json << "null";
        json << ",\"point_time_max_offset_ns\":";
        if (have_point_offsets) json << point_offset_max_ns;
        else json << "null";
        json << ",\"point_time_span_ns\":";
        if (have_point_offsets) json << point_offset_max_ns - point_offset_min_ns;
        else json << "null";
        json << ",\"point_time_is_relative_to_lidar_header\":true"
             << ",\"raw_lidar_point_count\":" << current_raw_lidar_timing.point_count
             << ",\"imu_consumed_start_sensor_ns\":" << (have_imu ? std::to_string(imu_start_ns) : "null")
             << ",\"imu_consumed_end_sensor_ns\":" << (have_imu ? std::to_string(imu_end_ns) : "null")
             << ",\"imu_deskew_samples_start_sensor_ns\":"
             << (p_imu->diagnostic_imu_sample_count > 0 ? std::to_string(imu_deskew_start_ns) : "null")
             << ",\"imu_deskew_samples_end_sensor_ns\":"
             << (p_imu->diagnostic_imu_sample_count > 0 ? std::to_string(imu_deskew_end_ns) : "null")
             << ",\"imu_stream_available_end_sensor_ns\":" << imu_available_end_ns
             << ",\"imu_consumed_sample_count\":" << Measures.imu.size()
             << ",\"imu_deskew_sample_count_including_previous_tail\":" << p_imu->diagnostic_imu_sample_count
             << ",\"imu_stream_covers_scan\":" << (imu_stream_covers_scan ? "true" : "false")
             << ",\"imu_samples_directly_cover_scan\":"
             << (imu_samples_directly_cover_scan ? "true" : "false")
             << ",\"lidar_imu_configured_offset_s\":";
        write_json_number(json, time_diff_lidar_to_imu);
        json << ",\"lidar_imu_runtime_offset_s\":";
        write_json_number(json, timediff_lidar_wrt_imu);
        json << ",\"deskew_reference_sensor_ns\":" << scan_end_ns
             << ",\"points_before_deskew\":" << (Measures.lidar ? Measures.lidar->size() : 0)
             << ",\"points_after_deskew\":" << feats_undistort->size()
             << ",\"state_position_m\":[";
        write_json_number(json, position.x()); json << ',';
        write_json_number(json, position.y()); json << ',';
        write_json_number(json, position.z());
        json << "],\"state_orientation_xyzw\":[";
        write_json_number(json, orientation.x()); json << ',';
        write_json_number(json, orientation.y()); json << ',';
        write_json_number(json, orientation.z()); json << ',';
        write_json_number(json, orientation.w());
        json << "],\"state_velocity_mps\":[";
        write_json_number(json, velocity.x()); json << ',';
        write_json_number(json, velocity.y()); json << ',';
        write_json_number(json, velocity.z());
        json << "],\"angular_velocity_radps\":[";
        write_json_number(json, wx); json << ',';
        write_json_number(json, wy); json << ',';
        write_json_number(json, wz);
        json << "],\"point_to_plane_residual_count\":" << residual_count
             << ",\"point_to_plane_residual_abs_min_m\":";
        write_json_number(json, residual_min);
        json << ",\"point_to_plane_residual_abs_p50_m\":";
        write_json_number(json, residual_p50);
        json << ",\"point_to_plane_residual_abs_p95_m\":";
        write_json_number(json, residual_p95);
        json << ",\"point_to_plane_residual_abs_max_m\":";
        write_json_number(json, residual_max);
        json << ",\"effective_match_count\":" << effct_feat_num
             << ",\"processing_duration_ms\":";
        write_json_number(json, duration_ms);
        json << ",\"odom_output_stamp_ns\":"
             << sensor_time_ns(rclcpp::Time(odomAftMapped.header.stamp).seconds())
             << ",\"registered_cloud_output_stamp_ns\":" << scan_end_ns
             << ",\"registered_body_cloud_output_stamp_ns\":" << scan_end_ns
             << ",\"odom_frame\":\"" << odom_frame_id << "\""
             << ",\"body_frame\":\"" << body_frame_id << "\"}";
        std_msgs::msg::String message;
        message.data = json.str();
        frame_diagnostics_pub_->publish(message);
    }

    void record_lidar_update(const std::string &outcome, const std::string &detail = {})
    {
        const bool anomaly = outcome != "LIDAR_UPDATE_APPLIED";
        if (outcome == "LIDAR_UPDATE_APPLIED") ++lidar_update_success_count_;
        else if (outcome == "LIDAR_UPDATE_SKIPPED_NO_VALID_MATCH") ++no_valid_match_count_;
        else if (outcome.find("INVALID_STATE_AND_COVARIANCE") != std::string::npos) {
            ++invalid_state_count_;
            ++invalid_covariance_count_;
        } else if (outcome.find("INVALID_STATE") != std::string::npos) ++invalid_state_count_;
        else if (outcome.find("INVALID_COVARIANCE") != std::string::npos) ++invalid_covariance_count_;
        else ++unknown_failure_count_;

        const bool first_anomaly = anomaly && !last_lidar_update_anomaly_;
        const bool type_changed = outcome != last_lidar_update_outcome_;
        const bool recovered = !anomaly && last_lidar_update_anomaly_;
        if (first_anomaly || type_changed || recovered || (lidar_frame_diagnostics.frame_id % 100 == 0)) {
            const char *message = detail.empty() ? "-" : detail.c_str();
            if (anomaly) {
                RCLCPP_WARN(this->get_logger(),
                    "%s frame_id=%llu lidar_timestamp_ns=%lld raw_point_count=%zu downsampled_point_count=%zu map_size=%zu match_candidate_count=%zu valid_plane_count=%zu effective_measurement_count=%zu state_finite_before=%s state_finite_after=%s covariance_finite_before=%s covariance_finite_after=%s reason=%s",
                    outcome.c_str(), static_cast<unsigned long long>(lidar_frame_diagnostics.frame_id),
                    static_cast<long long>(lidar_frame_diagnostics.lidar_timestamp_ns),
                    lidar_frame_diagnostics.raw_point_count, lidar_frame_diagnostics.downsampled_point_count,
                    lidar_frame_diagnostics.map_size, lidar_frame_diagnostics.match_candidate_count,
                    lidar_frame_diagnostics.valid_plane_count, lidar_frame_diagnostics.effective_measurement_count,
                    lidar_frame_diagnostics.state_finite_before ? "true" : "false",
                    lidar_frame_diagnostics.state_finite_after ? "true" : "false",
                    lidar_frame_diagnostics.covariance_finite_before ? "true" : "false",
                    lidar_frame_diagnostics.covariance_finite_after ? "true" : "false", message);
            } else {
                RCLCPP_INFO(this->get_logger(),
                    "%s frame_id=%llu lidar_timestamp_ns=%lld effective_measurement_count=%zu%s",
                    recovered ? "LIDAR_UPDATE_RECOVERED" : outcome.c_str(),
                    static_cast<unsigned long long>(lidar_frame_diagnostics.frame_id),
                    static_cast<long long>(lidar_frame_diagnostics.lidar_timestamp_ns),
                    lidar_frame_diagnostics.effective_measurement_count,
                    detail.empty() ? "" : detail.c_str());
            }
        }
        last_lidar_update_outcome_ = outcome;
        last_lidar_update_anomaly_ = anomaly;

        if (lidar_frame_diagnostics.frame_id % 100 == 0) {
            RCLCPP_INFO(this->get_logger(),
                "FAST_LIO_DIAGNOSTICS: total_frames=%llu lidar_update_success=%llu no_valid_match=%llu invalid_state=%llu invalid_covariance=%llu unknown_failure=%llu invalid_update_restorations=%llu",
                static_cast<unsigned long long>(total_frames_),
                static_cast<unsigned long long>(lidar_update_success_count_),
                static_cast<unsigned long long>(no_valid_match_count_),
                static_cast<unsigned long long>(invalid_state_count_),
                static_cast<unsigned long long>(invalid_covariance_count_),
                static_cast<unsigned long long>(unknown_failure_count_),
                static_cast<unsigned long long>(invalid_update_restorations_));
        }
    }

    // All three methods below run in the estimator/default callback group,
    // except preview_timer_callback which consumes a privately owned snapshot.
    using SensorMessage = std::variant<sensor_msgs::msg::PointCloud2::UniquePtr,
        livox_ros_driver2::msg::CustomMsg::UniquePtr, sensor_msgs::msg::Imu::UniquePtr>;
    using SchedulerClock = std::chrono::steady_clock;
    static constexpr std::size_t kLidarQueueLimit = 20;
    static constexpr std::size_t kImuQueueLimit = 1000;

    struct PreviewFrame {
        state_ikfom pose;
        std_msgs::msg::Header header;
        PointCloudXYZI::ConstPtr world;
        PointCloudXYZI::ConstPtr effect;
        std::size_t effect_count = 0;
        uint64_t generation = 0;
    };

    static double elapsed_ms(SchedulerClock::time_point begin) {
        return std::chrono::duration<double, std::milli>(SchedulerClock::now()-begin).count();
    }

    struct BodyJob {
        sensor_msgs::msg::PointCloud2::UniquePtr message;
        SchedulerClock::time_point captured;
        uint64_t generation;
        uint64_t recovery_epoch;
    };

    bool body_fresh(const BodyJob &job) {
        if (sensor_inbox_.faulted() ||
            job.generation != body_generation_.load(std::memory_order_acquire) ||
            job.recovery_epoch != recovery_diag::body_observation_epoch.load(std::memory_order_acquire) ||
            !rclcpp::ok()) return false;
        const auto stamp = rclcpp::Time(job.message->header.stamp, this->get_clock()->get_clock_type());
        const double age = (this->now() - stamp).seconds();
        return stamp.nanoseconds() > 0 && std::isfinite(age) && age >= 0. &&
            age <= body_max_age_s_ &&
            std::chrono::duration<double>(SchedulerClock::now()-job.captured).count() <= body_max_age_s_;
    }

    void publish_body_job(BodyJob job) {
        static thread_local nav_stage_probe::Window probe_window;
        nav_stage_probe::Trace probe(probe_window, this->get_logger(), "FAST_LIO_BODY_WORKER", 100.);
        const auto stamp = rclcpp::Time(job.message->header.stamp, this->get_clock()->get_clock_type());
        probe.arm(stamp.nanoseconds());
        if (!body_fresh(job)) { ++body_stale_; return; }
        probe.mark("freshness_check");
        // Publish only this immutable message. Never read live estimator state
        // or refresh header.stamp. A DDS call already in flight cannot be revoked.
        pubLaserCloudFull_body_->publish(std::move(job.message));
        probe.mark("dds_publish");
        probe.complete();
    }

    void enqueue_body() {
        // Conversion uses exactly the posterior/extrinsics that generated the
        // paired odometry. Ownership transfers only after conversion is complete.
        const auto captured = SchedulerClock::now();
        PointCloudXYZI cloud(feats_undistort->points.size(), 1);
        for (std::size_t i=0; i<cloud.size(); ++i)
            RGBpointBodyLidarToIMU(&feats_undistort->points[i], &cloud.points[i]);
        auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
        pcl::toROSMsg(cloud, *msg);
        msg->header.stamp = odomAftMapped.header.stamp;
        msg->header.frame_id = odomAftMapped.child_frame_id;
        BodyJob job{std::move(msg), captured, body_generation_.load(std::memory_order_acquire),
            recovery_diag::body_observation_epoch.load(std::memory_order_acquire)};
        publish_count -= PUBFRAME_PERIOD;
        if (!body_fresh(job)) { ++body_stale_; return; }
        if (body_worker_.offer(std::move(job)) == nav_async::LatestWorker<BodyJob>::Offer::replaced)
            ++body_replaced_;
    }

    void invalidate_preview() {
        if (async_body_publish_) {
            body_generation_.fetch_add(1, std::memory_order_release);
            body_worker_.clear();
        }
        if (!async_preview_publish_) return;
        preview_generation_.fetch_add(1, std::memory_order_release);
        preview_mailbox_.take();  // destroy pending preview outside its mutex
    }

    void scheduler_fault(const char *reason) {
        sensor_inbox_.fail();
        sensor_inbox_.take();
        if (!scheduler_fault_reported_) {
            scheduler_fault_reported_ = true;
            invalidate_preview();
            RCLCPP_FATAL(this->get_logger(),
                "[LIO_SCHED_FAULT] %s; stop odometry and cloud output; restart required", reason);
            // The estimator owner is the only writer; shutdown wakes the
            // executor and lets main join its workers before returning failure.
            rclcpp::shutdown();
        }
    }

    void scheduled_timer_callback() {
        static thread_local nav_stage_probe::Window probe_window;
        nav_stage_probe::Trace probe(probe_window, this->get_logger(), "FAST_LIO_SCHED_TRACE", 100.);
        const auto cycle_begin = SchedulerClock::now();
        auto batch = sensor_inbox_.take();
        if (!batch.events.empty()) probe.arm();
        probe.mark("inbox_take");
        if (batch.fault) {
            scheduler_fault("raw sensor ingress queue overflow or previous fault");
            return;
        }
        sched_lidar_peak_ = std::max(sched_lidar_peak_, batch.lidar);
        sched_imu_peak_ = std::max(sched_imu_peak_, batch.imu);
        try {
            for (auto & event : batch.events) {
                if (sensor_inbox_.faulted()) {
                    scheduler_fault("raw ingress overflow during batch");
                    return;
                }
                sched_wait_max_ms_ = std::max(sched_wait_max_ms_, elapsed_ms(event.received));
                std::visit([](auto && msg) {
                    using Message = std::decay_t<decltype(msg)>;
                    if constexpr (std::is_same_v<Message, sensor_msgs::msg::PointCloud2::UniquePtr>)
                        standard_pcl_cbk(std::move(msg));
                    else if constexpr (std::is_same_v<Message, livox_ros_driver2::msg::CustomMsg::UniquePtr>)
                        livox_pcl_cbk(std::move(msg));
                    else
                        imu_cbk(std::move(msg));
                }, std::move(event.payload));
                // Normal estimator queues are distinct from the raw mailbox.
                // Never discard uncommitted IMU merely to satisfy a queue cap.
                if (lidar_buffer.size() > kLidarQueueLimit || imu_buffer.size() > kImuQueueLimit) {
                    scheduler_fault("estimator sensor buffer limit exceeded");
                    return;
                }
            }
            const double drain_ms = elapsed_ms(cycle_begin);
            probe.mark("ingress_drain");
            sched_drain_max_ms_ = std::max(sched_drain_max_ms_, drain_ms);
            if (sensor_inbox_.faulted()) {
                scheduler_fault("raw ingress overflow before estimation");
                return;
            }
            const auto estimate_begin = SchedulerClock::now();
            timer_callback();
            probe.mark("estimate_inclusive");
            sched_estimate_max_ms_ = std::max(sched_estimate_max_ms_, elapsed_ms(estimate_begin));
            if (sensor_inbox_.faulted()) {
                scheduler_fault("raw ingress overflow during estimation");
                return;
            }
            if (lio_run_state != LioRunState::kRunning) invalidate_preview();
        } catch (const std::exception &e) {
            RCLCPP_ERROR(this->get_logger(), "[LIO_SCHED_EXCEPTION] %s", e.what());
            scheduler_fault("exception in estimator-owned callback");
            return;
        } catch (...) {
            scheduler_fault("unknown exception in estimator-owned callback");
            return;
        }
        sched_cycle_max_ms_ = std::max(sched_cycle_max_ms_, elapsed_ms(cycle_begin));
        probe.mark("post_estimate");
        probe.complete();
        const auto now = SchedulerClock::now();
        if (sched_report_time_ == SchedulerClock::time_point{}) sched_report_time_ = now;
        if (now-sched_report_time_ >= std::chrono::seconds(5)) {
            NAV_ASYNC_INFO(this->get_logger(),
                "[FAST_LIO_SCHED] ingress_lidar_peak=%zu ingress_imu_peak=%zu "
                "ingress_wait_max_ms=%.2f drain_max_ms=%.2f estimate_max_ms=%.2f cycle_max_ms=%.2f "
                "odom_publish_age_max_ms=%.2f preview_replaced=%zu body_replaced_total=%zu body_stale_total=%zu body_errors_total=%zu",
                sched_lidar_peak_, sched_imu_peak_, sched_wait_max_ms_, sched_drain_max_ms_,
                sched_estimate_max_ms_, sched_cycle_max_ms_, sched_odom_age_max_ms_, sched_preview_replaced_,
                body_replaced_.load(), body_stale_.load(), body_worker_.errors());
            sched_lidar_peak_ = sched_imu_peak_ = sched_preview_replaced_ = 0;
            sched_wait_max_ms_ = sched_drain_max_ms_ = sched_estimate_max_ms_ =
                sched_cycle_max_ms_ = sched_odom_age_max_ms_ = 0.;
            sched_report_time_ = now;
        }
    }

    void capture_preview() {
        if (!scan_pub_en && !effect_pub_en) return;
        // No alias to estimator-owned PCL storage or mutable transform state
        // may escape this callback. Copy while the estimator owns the frame.
        auto frame = std::make_unique<PreviewFrame>();
        frame->pose = state_point;
        frame->header.stamp = get_ros_time(lidar_end_time);
        frame->header.frame_id = odom_frame_id;
        frame->generation = preview_generation_.load(std::memory_order_acquire);
        if (scan_pub_en) {
            const auto &source = dense_pub_en ? feats_undistort : feats_down_body;
            frame->world = PointCloudXYZI::ConstPtr(new PointCloudXYZI(*source));
            publish_count -= PUBFRAME_PERIOD;
        }
        if (effect_pub_en) {
            frame->effect = PointCloudXYZI::ConstPtr(new PointCloudXYZI(*laserCloudOri));
            frame->effect_count = static_cast<std::size_t>(effct_feat_num);
            if (frame->effect_count > frame->effect->size())
                throw std::runtime_error("invalid preview effective point count");
        }
        if (preview_mailbox_.put(std::move(frame))) ++sched_preview_replaced_;
    }

    void preview_timer_callback() {
        auto job = preview_mailbox_.take();
        if (!job || sensor_inbox_.faulted()) return;
        const auto &frame = **job;
        const auto valid = [&] {
            return !sensor_inbox_.faulted() &&
                frame.generation == preview_generation_.load(std::memory_order_acquire);
        };
        const auto publish = [&](const PointCloudXYZI &source, std::size_t size,
            const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &publisher) {
            if (!valid()) return;
            PointCloudXYZI cloud(size, 1);
            const auto &s = frame.pose;
            for (std::size_t i=0; i<size; ++i) {
                const auto &p = source.points[i];
                auto &q = cloud.points[i];
                const V3D local(p.x, p.y, p.z);
                const V3D global(s.rot * (s.offset_R_L_I*local + s.offset_T_L_I) + s.pos);
                q.x=global(0); q.y=global(1); q.z=global(2); q.intensity=p.intensity;
            }
            sensor_msgs::msg::PointCloud2 msg;
            pcl::toROSMsg(cloud, msg);
            msg.header = frame.header;
            // Preview is non-authoritative. The generation check discards
            // queued old snapshots; a publication already in flight can finish
            // with its ORIGINAL observation timestamp, never a freshened one.
            if (valid()) publisher->publish(msg);
        };
        try {
            if (frame.world) publish(*frame.world, frame.world->size(), pubLaserCloudFull_);
            if (frame.effect) publish(*frame.effect, frame.effect_count, pubLaserCloudEffect_);
        } catch (const std::exception &e) {
            RCLCPP_WARN(this->get_logger(), "[LIO_PREVIEW_EXCEPTION] %s", e.what());
        } catch (...) {
            RCLCPP_WARN(this->get_logger(), "[LIO_PREVIEW_EXCEPTION] unknown exception");
        }
    }

    void timer_callback()
    {
        static thread_local nav_stage_probe::Window probe_window;
        nav_stage_probe::Trace probe(probe_window, this->get_logger(), "FAST_LIO_STAGE_PERF", 100.);
    std::lock_guard<std::mutex> callback_lock(estimator_callback_mutex);
        probe.mark("estimator_lock");
        // Recovery progress summary runs from the always-alive timer so a stalled
        // phase keeps reporting even when no scan reaches the processing path.
        if (dynamic_clear_->enabled() && (lio_run_state == LioRunState::kWaitingForSync ||
            lio_run_state == LioRunState::kRecovering || lio_run_state == LioRunState::kRecoveryBlocked))
            dynamic_clear_->invalidate();
        recovery_diag::log_progress(false);
        if (!evaluate_recovery_watchdog()) return;
        if (lio_run_state == LioRunState::kRecoveryBlocked) {
            process_blocked_state();
            return;
        }
        if (lio_run_state == LioRunState::kWaitingForSync) {
            process_waiting_state();
            return;
        }
        if (lio_run_state == LioRunState::kRecovering) {
            process_recovery_state();
            return;
        }
        const bool diagnostics_enabled = get_parameter("diagnostics_enabled").as_bool();
        lio_diagnostics_enabled.store(diagnostics_enabled, std::memory_order_relaxed);
        // Only catch up after a valid LiDAR posterior, never during initialization,
        // recovery or a prediction-only streak. The estimator lock serializes
        // this with the sensor callbacks and the normal queue transaction.
        if (p_pre->lidar_type == MID360 && last_valid_estimator_snapshot.valid &&
            last_valid_estimator_snapshot.lidar_constrained &&
            last_valid_estimator_snapshot.integration_end_ns == p_imu->integration_end_time_ns() &&
            !imu_buffer.empty() && lidar_buffer.size() == time_buffer.size() &&
            lidar_buffer.size() == raw_lidar_timing_buffer.size()) {
            const auto skip = fast_lio_realtime::select_scan(raw_lidar_timing_buffer,
                p_imu->integration_end_time_ns(), imu_stamp_ns(imu_buffer.back()));
            if (skip > 0) {
                for (std::size_t i = 0; i < skip; ++i) drop_front_lidar_frame();
                lidar_imu_wait_active = false;
                // Skipped scans cannot contribute dynamic-clearing evidence.
                if (dynamic_clear_->enabled()) dynamic_clear_->invalidate();
                NAV_ASYNC_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                    "[LIO_BACKLOG] skipped_scans=%zu remaining=%zu; IMU queue preserved",
                    skip, lidar_buffer.size());
            }
        }
        if(sync_packages(Measures))
        {
            probe.arm(Measures.lidar_beg_time_ns);
            probe.mark("watchdog_backlog_sync");
            lidar_frame_diagnostics = LidarFrameDiagnostics{};
            geometry_observability = {};
            lidar_frame_diagnostics.frame_id = current_raw_lidar_timing.frame_id != 0 ?
                current_raw_lidar_timing.frame_id : last_counted_frame_id_ + 1;
            if (lidar_frame_diagnostics.frame_id != last_counted_frame_id_) {
                ++total_frames_;
                last_counted_frame_id_ = lidar_frame_diagnostics.frame_id;
            }
            lidar_frame_diagnostics.lidar_timestamp_ns = Measures.lidar_beg_time_ns;
            lidar_frame_diagnostics.raw_point_count = current_raw_lidar_timing.point_count;
            lidar_frame_diagnostics.map_size = ikdtree.size();
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                drop_front_lidar_frame();
                return;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();
            scan_processing_start_s_ = t0;
            const int64_t monotonic_start_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();

            // Do not feed a previously corrupted estimate into another IMU
            // propagation step. There is no valid prior snapshot to restore here.
            const state_ikfom state_before_prediction = kf.get_x();
            const auto covariance_before_prediction = kf.get_P();
            std::string invalid_state_component, invalid_covariance_position;
            const bool state_valid_before_prediction = fast_lio_state_finite(
                state_before_prediction, &invalid_state_component);
            const bool covariance_valid_before_prediction = fast_lio_covariance_finite(
                covariance_before_prediction, &invalid_covariance_position);
            if (!state_valid_before_prediction || !covariance_valid_before_prediction) {
                state_point = state_before_prediction;
                lidar_frame_diagnostics.state_finite_before = state_valid_before_prediction;
                lidar_frame_diagnostics.state_finite_after = state_valid_before_prediction;
                lidar_frame_diagnostics.state_bad_before = invalid_state_component;
                lidar_frame_diagnostics.state_bad_after = invalid_state_component;
                lidar_frame_diagnostics.covariance_finite_before = covariance_valid_before_prediction;
                lidar_frame_diagnostics.covariance_finite_after = covariance_valid_before_prediction;
                lidar_frame_diagnostics.covariance_bad_before = invalid_covariance_position;
                lidar_frame_diagnostics.covariance_bad_after = invalid_covariance_position;
                const std::string outcome = !state_valid_before_prediction && !covariance_valid_before_prediction ?
                    "LIDAR_UPDATE_REJECTED_INVALID_STATE_AND_COVARIANCE_BEFORE_PREDICTION" :
                    !state_valid_before_prediction ? "LIDAR_UPDATE_REJECTED_INVALID_STATE_BEFORE_PREDICTION" :
                    "LIDAR_UPDATE_REJECTED_INVALID_COVARIANCE_BEFORE_PREDICTION";
                const std::string detail = (!state_valid_before_prediction ?
                    "invalid_state_component=" + invalid_state_component : "") +
                    (!covariance_valid_before_prediction ?
                    " invalid_covariance_position=" + invalid_covariance_position : "");
                record_lidar_update(outcome, detail);
                RCLCPP_FATAL(this->get_logger(),
                    "FAST-LIO estimator was already numerically invalid before IMU prediction at lidar_timestamp_ns=%lld; stopping without further propagation or map updates",
                    static_cast<long long>(lidar_frame_diagnostics.lidar_timestamp_ns));
                if (diagnostics_enabled) publish_frame_diagnostics("invalid_estimator_before_imu_prediction", monotonic_start_ns);
                rclcpp::shutdown();
                return;
            }

            probe.mark("pre_prediction");
            const ImuProcessOutput imu_output = p_imu->Process(
                Measures, kf, feats_undistort, p_pre->lidar_type == MID360);
            probe.mark("imu_predict_undistort");
            const ImuProcessResult imu_result = imu_output.result;
            if (imu_result == ImuProcessResult::kWaitForImu)
            {
                static rclcpp::Clock wait_clock(RCL_STEADY_TIME);
                RCLCPP_WARN_THROTTLE(this->get_logger(), wait_clock, 5000,
                    "FAST-LIO candidate is not safely bracketed; retaining LiDAR and IMU queue data");
                return;
            }
            if (imu_result == ImuProcessResult::kDropLidar)
            {
                RCLCPP_WARN(this->get_logger(),
                    "Drop LiDAR frame with invalid/non-advancing timing; preserve buffered IMU samples and continue with the next scan");
                drop_front_lidar_frame();
                return;
            }
            if (imu_result == ImuProcessResult::kTimeDiscontinuity)
            {
                enter_waiting_for_sync("IMU_TIME_DISCONTINUITY");
                return;
            }
            if (imu_result == ImuProcessResult::kNumericalFailure)
            {
                enter_waiting_for_sync("IMU_NUMERICAL_FAILURE");
                return;
            }

            state_point = kf.get_x();
            const auto predicted_imu_covariance = kf.get_P();
            lidar_frame_diagnostics.state_finite_before = fast_lio_state_finite(
                state_point, &lidar_frame_diagnostics.state_bad_before);
            lidar_frame_diagnostics.state_finite_after = lidar_frame_diagnostics.state_finite_before;
            lidar_frame_diagnostics.covariance_finite_before = fast_lio_covariance_finite(
                predicted_imu_covariance, &lidar_frame_diagnostics.covariance_bad_before);
            lidar_frame_diagnostics.covariance_finite_after = lidar_frame_diagnostics.covariance_finite_before;
            if (!lidar_frame_diagnostics.state_finite_before ||
                !lidar_frame_diagnostics.covariance_finite_before) {
                const bool invalid_state = !lidar_frame_diagnostics.state_finite_before;
                const bool invalid_covariance = !lidar_frame_diagnostics.covariance_finite_before;
                const std::string outcome = invalid_state && invalid_covariance ?
                    "LIDAR_UPDATE_REJECTED_INVALID_STATE_AND_COVARIANCE_BEFORE_UPDATE" : invalid_state ?
                    "LIDAR_UPDATE_REJECTED_INVALID_STATE_BEFORE_UPDATE" :
                    "LIDAR_UPDATE_REJECTED_INVALID_COVARIANCE_BEFORE_UPDATE";
                std::string detail;
                if (invalid_state) detail = "invalid_state_component=" + lidar_frame_diagnostics.state_bad_before;
                if (invalid_covariance) detail += " invalid_covariance_position=" + lidar_frame_diagnostics.covariance_bad_before;
                record_lidar_update(outcome, detail);
                if (diagnostics_enabled) publish_frame_diagnostics("invalid_prediction_before_lidar_update", monotonic_start_ns);
                enter_waiting_for_sync("INVALID_PREDICTION_BEFORE_LIDAR_UPDATE");
                return;
            }
            if (imu_result == ImuProcessResult::kLidarReady ||
                imu_result == ImuProcessResult::kPredictionOnly)
                save_successful_propagation_snapshot(last_finite_propagation_snapshot, kf, *p_imu);

            // Process either propagated the IMU state through this scan end or
            // advanced IMU initialization. Only now may the corresponding
            // LiDAR/IMU queue entries be removed.
            consume_synced_packages(Measures, imu_output);
            recovery_diag::note_post("PROPAGATION");
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (imu_result == ImuProcessResult::kInitializing)
            {
                if (diagnostics_enabled) publish_frame_diagnostics("imu_initializing", monotonic_start_ns);
                return;
            }

            if (imu_result == ImuProcessResult::kPredictionOnly ||
                !imu_output.lidar_usable || !feats_undistort || feats_undistort->empty())
            {
                if (note_degraded_frame(imu_output.committed_time_ns))
                    enter_waiting_for_sync("DEGRADED_PREDICTION_ONLY");
                if (diagnostics_enabled) publish_frame_diagnostics("imu_prediction_only", monotonic_start_ns);
                return;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** downsample the feature points in a scan ***/
            probe.mark("prediction_validation");
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            probe.mark("downsample");
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            lidar_frame_diagnostics.downsampled_point_count = static_cast<size_t>(feats_down_size);
            lidar_frame_diagnostics.map_size = ikdtree.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                // First map build has no LiDAR update to gate against. Initialize
                // the local map bounds from this valid IMU-predicted scan only.
                lasermap_fov_segment();
                RCLCPP_INFO(this->get_logger(), "Initialize the map kdtree");
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                    RCLCPP_INFO(this->get_logger(),
                        "FAST_LIO_MAP_INITIALIZED frame_id=%llu input_points=%d tree_size=%d valid_points=%d",
                        static_cast<unsigned long long>(lidar_frame_diagnostics.frame_id),
                        feats_down_size, ikdtree.size(), ikdtree.validnum());
                }
                if (diagnostics_enabled) publish_frame_diagnostics("initialized_map_kdtree", monotonic_start_ns);
                clear_degraded_state();
                return;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                if (note_degraded_frame(imu_output.committed_time_ns))
                    enter_waiting_for_sync("DEGRADED_TOO_FEW_POINTS");
                if (diagnostics_enabled) publish_frame_diagnostics("too_few_downsampled_points", monotonic_start_ns);
                return;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            if (runtime_pos_log) fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.assign(static_cast<size_t>(feats_down_size), PointVector{});
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            state_ikfom predicted_state = kf.get_x();
            auto predicted_covariance = kf.get_P();
            lidar_frame_diagnostics.state_finite_before = fast_lio_state_finite(
                predicted_state, &lidar_frame_diagnostics.state_bad_before);
            lidar_frame_diagnostics.covariance_finite_before = fast_lio_covariance_finite(
                predicted_covariance, &lidar_frame_diagnostics.covariance_bad_before);
            if (!lidar_frame_diagnostics.state_finite_before ||
                !lidar_frame_diagnostics.covariance_finite_before) {
                const bool invalid_state = !lidar_frame_diagnostics.state_finite_before;
                const bool invalid_covariance = !lidar_frame_diagnostics.covariance_finite_before;
                record_lidar_update(invalid_state && invalid_covariance ?
                    "LIDAR_UPDATE_REJECTED_INVALID_STATE_AND_COVARIANCE_BEFORE_UPDATE" : invalid_state ?
                    "LIDAR_UPDATE_REJECTED_INVALID_STATE_BEFORE_UPDATE" :
                    "LIDAR_UPDATE_REJECTED_INVALID_COVARIANCE_BEFORE_UPDATE",
                    (invalid_state ? "invalid_state_component=" + lidar_frame_diagnostics.state_bad_before : "") +
                    (invalid_covariance ? " invalid_covariance_position=" + lidar_frame_diagnostics.covariance_bad_before : ""));
                RCLCPP_FATAL(this->get_logger(),
                    "FAST-LIO state/covariance became invalid before LiDAR update at lidar_timestamp_ns=%lld; stopping before map use",
                    static_cast<long long>(lidar_frame_diagnostics.lidar_timestamp_ns));
                if (diagnostics_enabled) publish_frame_diagnostics("invalid_prediction_before_lidar_update", monotonic_start_ns);
                rclcpp::shutdown();
                return;
            }
            match_search_diagnostics = MatchSearchDiagnostics{};
            point_selected_surf.assign(static_cast<size_t>(feats_down_size), uint8_t{0});
            point_match_candidate.assign(static_cast<size_t>(feats_down_size), uint8_t{0});
            match_iteration_index = 0;
            match_iteration_diagnostics.clear();
            probe.mark("match_prepare");
            const bool lidar_update_applied = kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            probe.mark("iterated_update");
            state_point = kf.get_x();
            const auto updated_covariance = kf.get_P();
            lidar_frame_diagnostics.ekf_update_applied = lidar_update_applied;
            lidar_frame_diagnostics.effective_measurement_count = static_cast<size_t>(std::max(0, effct_feat_num));
            lidar_frame_diagnostics.valid_plane_count = valid_plane_count;
            lidar_frame_diagnostics.match_candidate_count = match_candidate_count;
            lidar_frame_diagnostics.rejected_neighbor_count = match_rejected_neighbor_count;
            lidar_frame_diagnostics.rejected_distance_count = match_rejected_distance_count;
            lidar_frame_diagnostics.rejected_plane_count = match_rejected_plane_count;
            lidar_frame_diagnostics.rejected_residual_count = match_rejected_residual_count;
            lidar_frame_diagnostics.match_callback_count = match_search_diagnostics.callback_count;
            lidar_frame_diagnostics.points_entered_match_loop = match_search_diagnostics.points_entered_match_loop;
            lidar_frame_diagnostics.points_skipped_before_search = match_search_diagnostics.points_skipped_before_search;
            lidar_frame_diagnostics.cached_neighbors_reused = match_search_diagnostics.cached_neighbors_reused;
            lidar_frame_diagnostics.nearest_search_calls = match_search_diagnostics.nearest_search_calls;
            lidar_frame_diagnostics.nearest_search_empty = match_search_diagnostics.nearest_search_empty;
            lidar_frame_diagnostics.nearest_search_returned_points = match_search_diagnostics.nearest_search_returned_points;
            lidar_frame_diagnostics.nearest_search_insufficient_neighbors = match_search_diagnostics.nearest_search_insufficient_neighbors;
            lidar_frame_diagnostics.nearest_search_distance_rejected = match_search_diagnostics.nearest_search_distance_rejected;
            lidar_frame_diagnostics.unmatched_points_unclassified = match_search_diagnostics.unmatched_points_unclassified;
            lidar_frame_diagnostics.matching_not_converged_callbacks = match_search_diagnostics.matching_not_converged_callbacks;
            if (debug_stream_->enabled() ||
                rcutils_logging_logger_is_enabled_for(this->get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG)) {
                for (const auto &iteration : match_iteration_diagnostics) {
                    LIO_DETAIL(debug_stream_.get(), this->get_logger(),
                        "FAST_LIO_MATCH_ITERATION frame_id=%llu iteration=%zu converge=%s nearest_search_calls=%zu cached_neighbors_reused=%zu skipped_without_cache=%zu match_candidate_count=%zu effective_measurement_count=%zu update_applied=%s",
                        static_cast<unsigned long long>(lidar_frame_diagnostics.frame_id), iteration.iteration,
                        iteration.converge ? "true" : "false", iteration.nearest_search_calls,
                        iteration.cached_neighbors_reused, iteration.skipped_without_cache,
                        iteration.match_candidate_count, iteration.effective_measurement_count,
                        iteration.update_applied ? "true" : "false");
                }
            }
            lidar_frame_diagnostics.state_finite_after = fast_lio_state_finite(
                state_point, &lidar_frame_diagnostics.state_bad_after);
            lidar_frame_diagnostics.covariance_finite_after = fast_lio_covariance_finite(
                updated_covariance, &lidar_frame_diagnostics.covariance_bad_after);
            const bool invalid_state_after = !lidar_frame_diagnostics.state_finite_after;
            const bool invalid_covariance_after = !lidar_frame_diagnostics.covariance_finite_after;
            if (!lidar_update_applied || invalid_state_after || invalid_covariance_after)
            {
                restore_fast_lio_prediction(kf, predicted_state, predicted_covariance);
                if (invalid_state_after || invalid_covariance_after) ++invalid_update_restorations_;
                const std::string outcome = invalid_state_after && invalid_covariance_after ?
                    "LIDAR_UPDATE_REJECTED_INVALID_STATE_AND_COVARIANCE" : invalid_state_after ?
                    "LIDAR_UPDATE_REJECTED_INVALID_STATE" : invalid_covariance_after ?
                    "LIDAR_UPDATE_REJECTED_INVALID_COVARIANCE" : valid_plane_count == 0 ?
                    "LIDAR_UPDATE_SKIPPED_NO_VALID_MATCH" : "LIDAR_UPDATE_FAILED_UNKNOWN";
                std::string detail;
                if (invalid_state_after && invalid_covariance_after)
                    detail = "invalid_state_component=" + lidar_frame_diagnostics.state_bad_after +
                        " invalid_covariance_position=" + lidar_frame_diagnostics.covariance_bad_after;
                else if (invalid_state_after)
                    detail = "invalid_state_component=" + lidar_frame_diagnostics.state_bad_after;
                else if (invalid_covariance_after)
                    detail = "invalid_covariance_position=" + lidar_frame_diagnostics.covariance_bad_after;
                else if (outcome == "LIDAR_UPDATE_SKIPPED_NO_VALID_MATCH")
                    detail = "rejected_neighbors=" + std::to_string(match_rejected_neighbor_count) +
                        " rejected_distance=" + std::to_string(match_rejected_distance_count) +
                        " rejected_plane_fit=" + std::to_string(match_rejected_plane_count) +
                        " rejected_residual_gate=" + std::to_string(match_rejected_residual_count);
                else detail = "update_returned_false_with_effective_measurement_count=" +
                    std::to_string(lidar_frame_diagnostics.effective_measurement_count);
                record_lidar_update(outcome, detail);
                if (diagnostics_enabled) publish_frame_diagnostics(outcome, monotonic_start_ns);
                state_point = predicted_state;
                pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
                if (note_degraded_frame(imu_output.committed_time_ns))
                    enter_waiting_for_sync("DEGRADED_LIDAR_UPDATE_FAILED");
                return;
            }
            record_lidar_update("LIDAR_UPDATE_APPLIED");
            recovery_diag::note_post("LIDAR_UPDATE");
            if (!p_imu->align_history_to_posterior(state_point))
                RCLCPP_WARN(this->get_logger(),
                    "Could not align IMU history to LiDAR posterior; history invalidated and overlap points will be locally omitted until coverage recovers");
            clear_degraded_state();
            save_last_valid_estimator(last_valid_estimator_snapshot, kf, *p_imu, true);
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();
            probe.mark("posterior_history_diagnostics");

            size_t residual_count = 0;
            double residual_min = std::numeric_limits<double>::quiet_NaN();
            double residual_p50 = std::numeric_limits<double>::quiet_NaN();
            double residual_p95 = std::numeric_limits<double>::quiet_NaN();
            double residual_max = std::numeric_limits<double>::quiet_NaN();
            if (diagnostics_enabled) {
                std::vector<double> residuals;
                residuals.reserve(static_cast<size_t>(std::max(0, feats_down_size)));
                for (int i = 0; i < feats_down_size; ++i) {
                    if (point_selected_surf[i] && std::isfinite(res_last[i]) && res_last[i] >= 0.0f)
                        residuals.push_back(static_cast<double>(res_last[i]));
                }
                if (!residuals.empty()) {
                    std::sort(residuals.begin(), residuals.end());
                    residual_count = residuals.size();
                    residual_min = residuals.front();
                    residual_p50 = residuals[(residuals.size() - 1) * 50 / 100];
                    residual_p95 = residuals[(residuals.size() - 1) * 95 / 100];
                    residual_max = residuals.back();
                }
            }

            // Local-map deletion is destructive. Update the FOV only after a
            // valid LiDAR correction has established a trustworthy pose.
            probe.mark("residual_diagnostics");
            lasermap_fov_segment();
            probe.mark("local_map_fov");

            /******* Publish odometry *******/
            if (sensor_inbox_.faulted()) {
                scheduler_fault("raw ingress overflow before odometry publication");
                return;
            }
            if (mapping_quality_pub_) {
                geometry_msgs::msg::Vector3Stamped quality;
                quality.header.stamp = get_ros_time(lidar_end_time);
                quality.header.frame_id = odom_frame_id;
                quality.vector.x = geometry_observability.ratio;
                quality.vector.y = geometry_observability.weak_directions;
                quality.vector.z = geometry_observability.valid ? 1.0 : 0.0;
                mapping_quality_pub_->publish(quality);
            }
            publish_odometry(pubOdomAftMapped_);
            if (seed_pub_) publish_propagation_seed();
            probe.mark("odom_publish");
            sched_odom_age_max_ms_ = std::max(sched_odom_age_max_ms_,
                (this->now()-rclcpp::Time(odomAftMapped.header.stamp, this->get_clock()->get_clock_type())).seconds()*1000.);
            recovery_diag::note_post("ODOM");

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            probe.mark("odom_post");
            map_incremental();
            probe.mark("map_incremental");
            // Optional independent consumer. Existing insertion and neighbor caches
            // are finished before the consumer may touch the tree.
            if (dynamic_clear_->enabled()) {
                try {
                    dynamic_clear_->after_success(ikdtree, feats_undistort->points,
                        [](const PointType &p) {
                            PointType q{}; pointBodyToWorld(&p, &q);
                            return fast_lio_dynamic_clear::Vec{q.x,q.y,q.z};
                        }, fast_lio_dynamic_clear::Vec{pos_lid.x(),pos_lid.y(),pos_lid.z()},
                        Measures.lidar_end_time_ns, effct_feat_num);
                } catch (const std::exception &e) {
                    dynamic_clear_->invalidate();
                    RCLCPP_ERROR(this->get_logger(), "[DYNAMIC_CLEAR_EXCEPTION] %s", e.what());
                } catch (...) {
                    dynamic_clear_->invalidate();
                    RCLCPP_ERROR(this->get_logger(), "[DYNAMIC_CLEAR_EXCEPTION] unknown exception");
                }
            }
            recovery_diag::note_post("MAP_UPDATE");
            probe.mark("dynamic_clear");
            t5 = omp_get_wtime();
            // Lightweight successful-frame summary; no additional map queries.
            const auto perf_now = std::chrono::steady_clock::now();
            if (perf_start_ == std::chrono::steady_clock::time_point{}) perf_start_ = perf_now;
            ++perf_frames_;
            perf_match_ms_ += (t_update_end - t_update_start) * 1000.0;
            perf_map_ms_ += (t5 - t3) * 1000.0;
            const double perf_elapsed_s = std::chrono::duration<double>(perf_now - perf_start_).count();
            if (perf_elapsed_s >= 5.0) {
                NAV_ASYNC_INFO(this->get_logger(),
                    "[FAST_LIO_PERF] success_frames=%zu success_hz=%.2f update_mean_ms=%.3f map_mean_ms=%.3f valid_matches=%d",
                    perf_frames_, perf_frames_ / perf_elapsed_s, perf_match_ms_ / perf_frames_,
                    perf_map_ms_ / perf_frames_, effct_feat_num);
                perf_start_ = perf_now; perf_frames_ = 0; perf_match_ms_ = perf_map_ms_ = 0.0;
            }
            
            /******* Publish points *******/
            if (sensor_inbox_.faulted()) {
                scheduler_fault("raw ingress overflow before cloud publication");
                return;
            }
            probe.mark("perf_log");
            if (path_en)                         publish_path(pubPath_);
            probe.mark("path_publish");
            // Body registration remains an authoritative observation. In the
            // opt-in low-latency mode only complete, originally stamped samples
            // may be coalesced; downstream exact pairing/freshness gates remain.
            if (!async_preview_publish_ && scan_pub_en) publish_frame_world(pubLaserCloudFull_);
            probe.mark("world_publish");
            if ((scan_pub_en || body_without_world_) && scan_body_pub_en) {
                if (async_body_publish_) enqueue_body();
                else publish_frame_body(pubLaserCloudFull_body_);
            }
            probe.mark(async_body_publish_ ? "body_enqueue" : "body_publish");
            if (!async_preview_publish_ && effect_pub_en) publish_effect_world(pubLaserCloudEffect_);
            if (async_preview_publish_) capture_preview();
            probe.mark("effect_preview");
            // if (map_pub_en) publish_map(pubLaserCloudMap_);

            if (diagnostics_enabled) {
                publish_frame_diagnostics("processed", monotonic_start_ns, residual_count,
                    residual_min, residual_p50, residual_p95, residual_max);
            }

            probe.mark("frame_diagnostics");
            probe.complete();
            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                LIO_DETAIL(debug_stream_.get(), this->get_logger(), "[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
        }
    }

    void map_publish_callback()
    {
        std::lock_guard<std::mutex> callback_lock(estimator_callback_mutex);
        if (sensor_inbox_.faulted()) return;
        if (map_pub_en && lio_run_state != LioRunState::kWaitingForSync &&
            lio_run_state != LioRunState::kRecovering &&
            lio_run_state != LioRunState::kRecoveryBlocked)
            publish_map(pubLaserCloudMap_);
    }

    void map_save_callback(std_srvs::srv::Trigger::Request::ConstSharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res)
    {
        std::lock_guard<std::mutex> callback_lock(estimator_callback_mutex);
        if (sensor_inbox_.faulted()) {
            res->success = false;
            res->message = "Sensor scheduler fault; restart required.";
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Saving map to %s...", map_file_path.c_str());
        if (pcd_save_en)
        {
            save_to_pcd();
            res->success = true;
            res->message = "Map saved.";
        }
        else
        {
            res->success = false;
            res->message = "Map save disabled.";
        }
    }

private:
    bool note_degraded_frame(int64_t committed_time_ns)
    {
        if (dynamic_clear_->enabled()) dynamic_clear_->invalidate();
        return degradation_guard_.note(committed_time_ns);
    }

    void clear_degraded_state()
    {
        degradation_guard_.reset();
    }

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped_;
    rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr mapping_quality_pub_;
    rclcpp::Publisher<fast_lio::msg::ImuPropagationSeed>::SharedPtr seed_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr frame_diagnostics_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox_;

    // Owner-only diagnostics and preview configuration; mailboxes are the
    // only shared data between callback groups.
    fast_lio_scheduler::SensorInbox<SensorMessage> sensor_inbox_{kLidarQueueLimit, kImuQueueLimit};
    fast_lio_scheduler::LatestPreview<std::unique_ptr<PreviewFrame>> preview_mailbox_;
    std::atomic<uint64_t> preview_generation_{0};
    std::atomic<uint64_t> body_generation_{0};
    std::atomic<std::size_t> body_replaced_{0}, body_stale_{0};
    bool async_body_publish_ = false;
    bool body_without_world_ = false;
    double body_max_age_s_ = 0.30;
    nav_async::LatestWorker<BodyJob> body_worker_;
    bool async_preview_publish_ = false, scheduler_fault_reported_ = false;
    std::size_t sched_lidar_peak_ = 0, sched_imu_peak_ = 0, sched_preview_replaced_ = 0;
    double sched_wait_max_ms_ = 0., sched_drain_max_ms_ = 0., sched_estimate_max_ms_ = 0.,
        sched_cycle_max_ms_ = 0., sched_odom_age_max_ms_ = 0.;
    SchedulerClock::time_point sched_report_time_{};
    rclcpp::CallbackGroup::SharedPtr ingress_group_, preview_group_;
    rclcpp::TimerBase::SharedPtr preview_timer_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr map_pub_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;

    bool effect_pub_en = false, map_pub_en = false;
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    double epsi[23] = {0.001};
    double scan_processing_start_s_ = 0.0;
    uint64_t diagnostics_frame_seq_ = 0;
    uint64_t last_counted_frame_id_ = 0;
    uint64_t total_frames_ = 0;
    uint64_t lidar_update_success_count_ = 0;
    uint64_t no_valid_match_count_ = 0;
    uint64_t invalid_state_count_ = 0;
    uint64_t invalid_covariance_count_ = 0;
    uint64_t unknown_failure_count_ = 0;
    uint64_t invalid_update_restorations_ = 0;
    std::string last_lidar_update_outcome_;
    bool last_lidar_update_anomaly_ = false;
    std::chrono::steady_clock::time_point perf_start_{};
    size_t perf_frames_ = 0;
    double perf_match_ms_ = 0.0, perf_map_ms_ = 0.0;
    std::unique_ptr<lio_logging::DebugStream> debug_stream_;
    std::unique_ptr<fast_lio_dynamic_clear::Consumer> dynamic_clear_;
    ImuDegradationGuard degradation_guard_;
    double max_degraded_duration_s_ = 1.0;
    int max_degraded_frames_ = 10;

    FILE *fp = nullptr;
    ofstream fout_pre, fout_out, fout_dbg;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    int exit_code = EXIT_SUCCESS;
    // ROS's normal shutdown handler wakes and joins executor workers.
    // Do not call mutex/condition-variable operations from a signal handler.
    {
        auto node = std::make_shared<LaserMappingNode>();
        rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
        executor.add_node(node);
        executor.spin();
        if (node->scheduler_failed()) exit_code = EXIT_FAILURE;
        executor.remove_node(node);
    }

    if (rclcpp::ok())
        rclcpp::shutdown();
    // Do not save a map or mask the failure with optional log I/O after
    // an unknown sensor gap. Normal operator shutdown keeps the save path.
    if (exit_code != EXIT_SUCCESS) return exit_code;
    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        if (!fp2) return 0;
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
