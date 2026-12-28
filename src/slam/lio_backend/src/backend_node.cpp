#include "backend_statistics.hpp"
#include "nav_stage_probe.hpp"
#include "correction_timing.hpp"
#include "exact_crop_index.hpp"
#include "relocalization_quality.hpp"
#include "geometry_correction.hpp"
#include "voxel_ray_evidence.hpp"
#include "static_voxel_policy.hpp"
#include "incremental_mapper.hpp"
#include "tentative_uncertainty.hpp"
#include "online_dynamic_detector.hpp"
#include "runtime_debug_stream.hpp"
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <ceres/version.h>
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
#include <ceres/manifold.h>
#endif
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Eigenvalues>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>
#include <pcl/pcl_config.h>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav2_msgs/msg/localization_correction.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/time.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <thread>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <stdexcept>
#include <cstdint>
#include <iterator>
#include <utility>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace fs = std::filesystem;
using Cloud = pcl::PointCloud<pcl::PointXYZI>;
using Pose = Eigen::Isometry3d;

static Pose pose_from_msg(const geometry_msgs::msg::Pose &p) {
  Pose out = Pose::Identity();
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (!std::isfinite(q.norm()) || q.norm() < 0.5) throw std::runtime_error("invalid quaternion");
  out.linear() = q.normalized().toRotationMatrix();
  out.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  if (!out.translation().allFinite()) throw std::runtime_error("invalid translation");
  return out;
}

static void pose_to_msg(const Pose &p, geometry_msgs::msg::Pose &out) {
  Eigen::Quaterniond q(p.rotation());
  out.position.x = p.translation().x(); out.position.y = p.translation().y(); out.position.z = p.translation().z();
  out.orientation.x = q.x(); out.orientation.y = q.y(); out.orientation.z = q.z(); out.orientation.w = q.w();
}

static Pose pose_from_transform(const geometry_msgs::msg::Transform &t) {
  Pose out = Pose::Identity();
  Eigen::Quaterniond q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
  if (!std::isfinite(q.norm()) || q.norm() < 0.5) throw std::runtime_error("invalid TF quaternion");
  out.linear() = q.normalized().toRotationMatrix();
  out.translation() = Eigen::Vector3d(t.translation.x, t.translation.y, t.translation.z);
  if (!out.translation().allFinite()) throw std::runtime_error("invalid TF translation");
  return out;
}

// Reject malformed transformations before they are used by an Isometry inverse.
static bool valid_rigid_pose(const Pose &pose) {
  if (!pose.matrix().allFinite()) return false;
  const Eigen::Matrix3d r = pose.linear();
  return (r.transpose() * r - Eigen::Matrix3d::Identity()).norm() <= 1e-3 &&
      std::abs(r.determinant() - 1.0) <= 1e-3 &&
      (pose.matrix().row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() <= 1e-6;
}

static Cloud::Ptr downsample(const Cloud::ConstPtr &in, float leaf) {
  auto out = std::make_shared<Cloud>();
  pcl::VoxelGrid<pcl::PointXYZI> filter;
  filter.setInputCloud(in); filter.setLeafSize(leaf, leaf, leaf); filter.filter(*out);
  return out;
}

struct Keyframe {
  int64_t stamp;
  Pose raw;
  Pose optimized;
  Cloud::ConstPtr body;
  std::optional<Pose> map_match;
  std::string selection_reason;
  double selection_distance_m = 0.0;
  double selection_angle_rad = 0.0;
  // Received deskewed samples, one per independent ray-source voxel.
  Cloud::ConstPtr ray_body;
};

using VoxelKey = voxel_ray_evidence::Key;
using VoxelHash = voxel_ray_evidence::Hash;

struct VoxelEvidence {
  bool old_static = false;
  enum class Keep { None, Prior, New, Both } keep = Keep::None;
  size_t new_count = 0;
  size_t hit_frames = 0;
  size_t free_frames = 0;
};

struct StaticMapResult {
  Cloud::Ptr cloud = std::make_shared<Cloud>();
  Cloud::Ptr registration_cloud;
  size_t voxels_evaluated = 0;
  size_t endpoint_point_observations = 0;
  size_t retained_old = 0;
  size_t retained_new = 0;
  size_t new_voxels_confirmed_by_evidence = 0;
  size_t retained_existing_old_with_new_hits = 0;
  size_t total_hit_frame_observations = 0;
  size_t total_free_frame_observations = 0;
  size_t voxels_with_1_hit = 0;
  size_t voxels_with_2_hits = 0;
  size_t voxels_with_3_or_more_hits = 0;
  size_t new_voxels_below_hit_threshold = 0;
  size_t new_voxels_free_dominated = 0;
  size_t old_voxels_cleared_near_reobserved = 0;
  size_t removed_old = 0;
  size_t added_new = 0;
  size_t excluded_new = 0;
};

struct NdtResult {
  Pose pose = Pose::Identity();
  double fitness = std::numeric_limits<double>::quiet_NaN();
  MatchQuality quality;
  double elapsed_ms = 0.0;
  int iterations = 0;
  bool converged = false;
  std::string termination_reason = "unknown";
};

struct NdtDiagnostics {
  bool attempted = false;
  bool converged = false;
  bool accepted = false;
  bool has_final_transform = false;
  double fitness = std::numeric_limits<double>::quiet_NaN();
  double elapsed_ms = 0.0;
  double delta_translation_m = std::numeric_limits<double>::quiet_NaN();
  double delta_rotation_deg = std::numeric_limits<double>::quiet_NaN();
  double overlap_ratio = std::numeric_limits<double>::quiet_NaN();
  double overlap_distance_m = std::numeric_limits<double>::quiet_NaN();
  Pose result = Pose::Identity();
  size_t source_points = 0;
  size_t target_points = 0;
  std::string rejection_reason;
};

struct NdtSolverConfig {
  double resolution = 1.0;
  double step_size = 0.1;
  double translation_epsilon_m = 0.01;
  double rotation_epsilon_deg = 0.1;
  int max_iterations = 35;
  double max_translation_correction_m = 2.0;
  double max_rotation_correction_rad = 0.6;
  double target_crop_radius_m = 20.0;
  double source_voxel_size_m = 0.3;
  double local_xy_radius_m = 0.5;
  double local_xy_step_m = 0.5;
  double local_yaw_radius_deg = 5.0;
  double local_yaw_step_deg = 5.0;
  double full_xy_radius_m = 2.0;
  double full_xy_step_m = 1.0;
  double full_yaw_radius_deg = 15.0;
  double full_yaw_step_deg = 15.0;
  int max_ndt_calls = 80;
  bool allow_high_confidence_early_exit = false;
  double high_max_xy_correction_m = 0.5;
  double high_max_yaw_correction_deg = 5.0;
  double ambiguity_translation_m = 0.5;
  double ambiguity_rotation_deg = 5.0;
  double ambiguity_relative_fitness_gap = 0.05;
  double ambiguity_overlap_gap = 0.02;
  double ambiguity_inlier_rmse_gap_m = 0.02;
};

struct MatchInput {
  size_t request_id = 0;
  uint64_t request_generation = 0;
  uint64_t map_generation = 0;
  size_t attempt_id = 0;
  int64_t request_deadline_ns = 0;
  int64_t sensor_stamp_ns = 0;
  Cloud::ConstPtr source_cloud;
  nav_msgs::msg::Odometry paired_odometry;
  Pose sensor_extrinsics = Pose::Identity();  // T_base_imu
  std::shared_ptr<const Cloud> target_map;
  Pose candidate_prior = Pose::Identity();     // T_map_imu at paired cloud time
  Pose candidate_base_prior = Pose::Identity();// T_map_base at paired cloud time
  std::optional<Pose> committed_correction_snapshot;
  uint64_t correction_generation = 0;
  NdtSolverConfig solver_config;
  MatchQualityThresholds quality_config;
  bool relocalization_request = false;
  size_t remaining_ndt_calls = 80;
  bool allow_full_search = true;
  std::shared_ptr<std::atomic<size_t>> ndt_call_counter;
};

struct MatchResult {
  size_t request_id = 0;
  uint64_t request_generation = 0;
  uint64_t map_generation = 0;
  uint64_t correction_generation = 0;
  size_t attempt_id = 0;
  int64_t sensor_stamp_ns = 0;
  bool relocalization_request = false;
  bool cancelled = false;
  bool accepted = false;
  bool ambiguous = false;
  bool full_search_ran = false;
  std::string stage = "TRACK";
  std::string reason = "unknown";
  size_t ndt_calls = 0;
  int iterations = 0;
  double ndt_ms = 0.0;
  double quality_ms = 0.0;
  double fitness = std::numeric_limits<double>::quiet_NaN();
  std::optional<Pose> matched_map_imu;
  MatchQuality quality;
};

struct CancellationToken {
  const std::atomic<uint64_t> *request_generation = nullptr;
  uint64_t expected_request_generation = 0;
  const std::atomic<uint64_t> *map_generation = nullptr;
  uint64_t expected_map_generation = 0;
  const std::atomic<bool> *stopping = nullptr;
  int64_t deadline_ns = 0;

  bool cancelled() const {
    return (request_generation && request_generation->load() != expected_request_generation) ||
        (map_generation && map_generation->load() != expected_map_generation) ||
        (stopping && stopping->load()) ||
        (deadline_ns > 0 && std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count() >= deadline_ns);
  }
};

struct Edge { size_t i, j; Pose relative; double weight; };

// Same relative-pose graph as laser_slam_3d, with an anchored first vertex.
struct EdgeCost {
  explicit EdgeCost(const Pose &measurement, double weight) : weight_(weight) {
    Eigen::Quaterniond q(measurement.rotation());
    measured_q_ = {q.w(), q.x(), q.y(), q.z()};
    measured_t_ = measurement.translation();
  }
  template <typename T> bool operator()(const T *ti, const T *qi, const T *tj, const T *qj, T *r) const {
    T inv_i[4] = {qi[0], -qi[1], -qi[2], -qi[3]};
    T delta[3] = {tj[0]-ti[0], tj[1]-ti[1], tj[2]-ti[2]};
    T local[3]; ceres::QuaternionRotatePoint(inv_i, delta, local);
    for (int k=0;k<3;++k) r[k] = T(weight_) * (local[k] - T(measured_t_[k]));
    T predicted[4]; ceres::QuaternionProduct(inv_i, qj, predicted);
    T inv_m[4] = {T(measured_q_[0]), -T(measured_q_[1]), -T(measured_q_[2]), -T(measured_q_[3])};
    T error[4]; ceres::QuaternionProduct(inv_m, predicted, error);
    for (int k=0;k<3;++k) r[k+3] = T(2.0*weight_) * error[k+1];
    return true;
  }
  double weight_;
  std::array<double,4> measured_q_;
  Eigen::Vector3d measured_t_;
};

struct PriorCost {
  explicit PriorCost(const Pose &measurement, double weight) : weight_(weight) {
    Eigen::Quaterniond q(measurement.rotation());
    measured_q_ = {q.w(), q.x(), q.y(), q.z()};
    measured_t_ = measurement.translation();
  }
  template <typename T> bool operator()(const T *t, const T *q, T *r) const {
    for (int k=0;k<3;++k) r[k] = T(weight_) * (t[k] - T(measured_t_[k]));
    T inv_m[4] = {T(measured_q_[0]), -T(measured_q_[1]), -T(measured_q_[2]), -T(measured_q_[3])};
    T error[4]; ceres::QuaternionProduct(inv_m, q, error);
    for (int k=0;k<3;++k) r[k+3] = T(2.0*weight_) * error[k+1];
    return true;
  }
  double weight_;
  std::array<double,4> measured_q_;
  Eigen::Vector3d measured_t_;
};

class Backend : public rclcpp::Node {
 private:
  // Define before member function signatures that use ActiveRequest.
  struct ActiveRequest {
    size_t id = 0;
    uint64_t generation = 0;
    uint64_t map_generation = 0;
    int64_t start_ns = 0;
    int64_t deadline_ns = 0;
    int64_t data_deadline_ns = 0;
    int64_t click_reference_stamp_ns = 0;
    size_t attempts = 0;
    size_t ndt_calls = 0;
    size_t full_search_runs = 0;
    bool in_flight = false;
    double ndt_ms = 0.0;
    double quality_ms = 0.0;
    int64_t first_attempt_ns = 0;
    bool had_committed_pose = false;
    std::shared_ptr<std::atomic<size_t>> ndt_call_counter =
        std::make_shared<std::atomic<size_t>>(0);
    Pose clicked_map_base = Pose::Identity();
    std::optional<Pose> click_map_odom;
  };

 public:
  struct WorkItem {
    int64_t stamp;
    nav_msgs::msg::Odometry odom;
    sensor_msgs::msg::PointCloud2 cloud;
    uint64_t request_generation;
    uint64_t map_generation;
  };
  struct WorkerCommand {
    std::optional<WorkItem> pair;
    std::function<void()> task;
  };
  Backend() : Node("lio_backend") {
    mode_ = declare_parameter<std::string>("mode", "mapping");
    map_path_ = declare_parameter<std::string>("map_path", "");
    output_dir_ = declare_parameter<std::string>("output_dir", "");
    require_grid_export_ = declare_parameter<bool>("require_grid_export", false);
    pcd_only_ = declare_parameter<bool>("pcd_only", false);
    declare_parameter<bool>("diagnostics_enabled", false);
    declare_parameter<std::string>("diagnostics_topic", "slam/backend_diagnostics");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "livox_frame");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "Odometry");
    cloud_topic_ = declare_parameter<std::string>("imu_cloud_topic", "cloud_registered_body");
    keyframe_distance_ = declare_parameter<double>("keyframe_distance", 1.0);
    keyframe_angle_ = declare_parameter<double>("keyframe_angle", 0.25);
    loop_distance_ = declare_parameter<double>("loop_distance", 5.0);
    loop_min_separation_ = declare_parameter<int>("loop_min_separation", 30);
    max_fitness_ = declare_parameter<double>("max_fitness", 1.5);
    max_alignment_translation_ = declare_parameter<double>("max_alignment_translation", 2.0);
    max_alignment_angle_ = declare_parameter<double>("max_alignment_angle", 0.6);
    const auto &overrides = get_node_parameters_interface()->get_parameter_overrides();
    std::ostringstream settings;
    auto positive = [&](const char *name, double fallback, const char *origin = "default") {
      double value = declare_parameter<double>(name, fallback);
      if (!std::isfinite(value) || value <= 0 || value > std::numeric_limits<float>::max() ||
          value < std::numeric_limits<float>::min())
        throw std::invalid_argument(std::string(name) + " must be finite, positive and float-representable");
      settings << ' ' << name << '=' << value << '(' << (overrides.count(name) ? "explicit" : origin) << ')';
      return value;
    };
    const double legacy = positive("voxel_size", 0.3);
    registration_source_voxel_size_ = positive("registration_source_voxel_size", legacy, "voxel_size");
    registration_target_voxel_size_ = positive("registration_target_voxel_size", legacy, "voxel_size");
    prior_geometry_voxel_size_ = positive("prior_geometry_voxel_size", legacy, "voxel_size");
    incremental_map_voxel_size_ = positive("incremental_map_voxel_size", legacy, "voxel_size");
    keyframe_voxel_size_ = positive("keyframe_voxel_size", legacy, "voxel_size");
    loop_closure_voxel_size_ = positive("loop_closure_voxel_size", legacy, "voxel_size");
    evidence_voxel_size_ = positive("evidence_voxel_size", legacy, "voxel_size");
    raycast_source_voxel_size_ = positive("raycast_source_voxel_size", legacy, "voxel_size");
    output_map_voxel_size_ = positive("output_map_voxel_size", legacy, "voxel_size");
    ray_step_ratio_ = positive("ray_step_ratio", 0.5);
    static_map_use_dda_ = declare_parameter<bool>("static_map_use_dda", true);
    mapping_preview_period_s_ = positive("mapping_preview_period_s", 3.0);
    mapping_preview_max_points_ = declare_parameter<int>("mapping_preview_max_points", 50000);
    if (mapping_preview_period_s_ < 1.0 || mapping_preview_period_s_ > 60.0 ||
        mapping_preview_max_points_ < 1000 || mapping_preview_max_points_ > 100000)
      throw std::invalid_argument("invalid mapping preview limits");
    ray_endpoint_margin_ratio_ = positive("ray_endpoint_margin_ratio", 1.5);
    ndt_overlap_distance_ = positive("ndt_overlap_distance", 2 * legacy, "2*voxel_size");
    static_min_hit_frames_ = declare_parameter<int>("static_min_hit_frames", 3);
    old_clear_min_free_frames_ = declare_parameter<int>("old_clear_min_free_frames", 5);
    incremental_config_.leaf = positive("incremental_mapping.voxel_size_m", 0.10);
    incremental_config_.block_m = positive("incremental_mapping.block_size_m", 10.0);
    incremental_config_.high = positive("incremental_mapping.cache_high_watermark", 0.90);
    incremental_config_.low = positive("incremental_mapping.cache_low_watermark", 0.70);
    const int cache_mb = declare_parameter<int>("incremental_mapping.cache_memory_limit_mb", 512);
    const int crop_points = declare_parameter<int>("incremental_mapping.max_crop_points", 1500000);
    if (cache_mb < 16 || cache_mb > 4096 || crop_points < 100 || crop_points > 5000000)
      throw std::invalid_argument("invalid incremental cache or crop budget");
    incremental_config_.cache_bytes = static_cast<size_t>(cache_mb) * 1024 * 1024;
    incremental_config_.max_crop_points = static_cast<size_t>(crop_points);
    incremental_evidence_.rate_hz = positive("incremental_mapping.clearing_rate_hz", 5.0);
    incremental_evidence_.range_m = positive("incremental_mapping.clearing_range_m", 15.0);
    incremental_evidence_.window_s = positive("incremental_mapping.evidence_window_s", 5.0);
    const int max_rays = declare_parameter<int>("incremental_mapping.max_rays", 600);
    if (max_rays<1 || max_rays>10000) throw std::invalid_argument("invalid incremental ray limit");
    incremental_evidence_.max_rays = static_cast<size_t>(max_rays);
    incremental_evidence_.min_hit = declare_parameter<int>("incremental_mapping.min_hit_frames", static_min_hit_frames_);
    incremental_evidence_.min_free = declare_parameter<int>("incremental_mapping.min_free_frames", old_clear_min_free_frames_);
    incremental_preview_period_s_ = positive("incremental_mapping.preview_period_s", 1.0);
    incremental_keyframe_period_s_ = positive("incremental_mapping.max_keyframe_period_s", 2.0);
    incremental_ndt_period_s_ = positive("incremental_mapping.ndt_period_s", 0.5);
    const int max_tentative=declare_parameter<int>("incremental_mapping.tentative_max_voxels",120000);
    if(max_tentative<1||max_tentative>1000000)throw std::invalid_argument("invalid tentative voxel cap");
    incremental_evidence_.max_tentative_voxels=static_cast<size_t>(max_tentative);
    incremental_drift_cfg_.max_position=positive("incremental_mapping.tentative_max_position_drift_m",.50);
    incremental_drift_cfg_.max_angle=positive("incremental_mapping.tentative_max_angle_drift_rad",.20);
    incremental_drift_cfg_.promotion_position=positive("incremental_mapping.promotion_max_position_drift_m",.30);
    incremental_drift_cfg_.promotion_angle=positive("incremental_mapping.promotion_max_angle_drift_rad",.10);
    incremental_drift_cfg_.max_gap_seconds=positive("incremental_mapping.lio_max_input_gap_s",2.);
    incremental_drift_cfg_.position_per_second=positive("incremental_mapping.drift_position_per_second",.003);
    incremental_drift_cfg_.position_per_meter=positive("incremental_mapping.drift_position_per_meter",.012);
    incremental_drift_cfg_.position_per_radian=positive("incremental_mapping.drift_position_per_radian",.01);
    incremental_drift_cfg_.angle_per_second=positive("incremental_mapping.drift_angle_per_second",.0008);
    incremental_drift_cfg_.angle_per_meter=positive("incremental_mapping.drift_angle_per_meter",.003);
    incremental_drift_cfg_.angle_per_radian=positive("incremental_mapping.drift_angle_per_radian",.012);
    incremental_lio_max_position_std_m_ = positive("incremental_mapping.lio_max_position_std_m", 0.25);
    incremental_lio_max_angle_std_rad_ = positive("incremental_mapping.lio_max_angle_std_rad", 0.15);
    incremental_lio_min_geometry_ratio_ = positive("incremental_mapping.lio_min_geometry_ratio", 0.01);
    incremental_drift_cfg_.covariance_position_limit=incremental_lio_max_position_std_m_;
    incremental_drift_cfg_.covariance_angle_limit=incremental_lio_max_angle_std_rad_;
    if(incremental_ndt_period_s_<0.1||incremental_ndt_period_s_>5.||
       !incremental_drift_cfg_.valid()||incremental_lio_min_geometry_ratio_>1.)
      throw std::invalid_argument("invalid incremental LIO limits");
    incremental_target_refresh_period_s_ = positive("incremental_mapping.ndt_target_refresh_period_s", 1.0);
    if (incremental_preview_period_s_ < 1.0 || incremental_preview_period_s_ > 60.0 ||
        incremental_keyframe_period_s_ > 60.0 ||
        incremental_target_refresh_period_s_ < 0.1 || incremental_target_refresh_period_s_ > 60.0)
      throw std::invalid_argument("invalid incremental mapping periods");
    ndt_resolution_ = positive("ndt_resolution", 1.0);
    ndt_step_size_ = positive("ndt_step_size", 0.1);
    ndt_translation_epsilon_m_ = positive("ndt_translation_epsilon_m", 0.01);
    ndt_rotation_epsilon_deg_ = positive("ndt_rotation_epsilon_deg", 0.1);
    ndt_max_iterations_ = declare_parameter<int>("ndt_max_iterations", 35);
    request_timeout_s_ = positive("relocalization_request_timeout_s", 15.0);
    data_wait_timeout_s_ = positive("relocalization_data_wait_timeout_s", 3.0);
    max_frame_attempts_ = declare_parameter<int>("relocalization_max_frame_attempts", 3);
    max_full_search_runs_ = declare_parameter<int>("relocalization_max_full_search_runs", 1);
    max_ndt_calls_ = declare_parameter<int>("relocalization_max_total_ndt_calls", 80);
    max_pair_age_s_ = positive("localization_max_pair_age_s", 2.0);
    max_future_stamp_s_ = positive("localization_max_future_stamp_s", 0.10);
    tf_max_odom_age_s_ = positive("localization_tf_max_odom_age_s", 0.30);
    tf_max_correction_age_s_ = declare_parameter<double>("localization_tf_max_correction_age_s", 0.0);
    if (!std::isfinite(tf_max_correction_age_s_) || tf_max_correction_age_s_ < 0.0)
      throw std::invalid_argument("localization_tf_max_correction_age_s must be finite and nonnegative");
    correction_warn_age_s_ = positive("localization_correction_warn_age_s", 2.0);
    settings << " localization_tf_max_correction_age_s=" << tf_max_correction_age_s_;
    allow_high_confidence_early_exit_ = declare_parameter<bool>("relocalization_allow_high_confidence_early_exit", false);
    high_max_xy_correction_m_ = positive("relocalization_high_max_xy_correction_m", 0.5);
    high_max_yaw_correction_deg_ = positive("relocalization_high_max_yaw_correction_deg", 5.0);
    ambiguity_translation_m_ = positive("relocalization_ambiguity_translation_m", 0.5);
    ambiguity_rotation_deg_ = positive("relocalization_ambiguity_rotation_deg", 5.0);
    ambiguity_relative_fitness_gap_ = positive("relocalization_ambiguity_relative_fitness_gap", 0.05);
    ambiguity_overlap_gap_ = positive("relocalization_ambiguity_overlap_gap", 0.02);
    ambiguity_inlier_rmse_gap_m_ = positive("relocalization_ambiguity_inlier_rmse_gap_m", 0.02);
    quality_limits_.overlap_distance_m = positive("quality_inlier_distance_m", 0.30);
    quality_limits_.min_overlap_ratio = positive("quality_min_overlap_ratio", 0.60);
    quality_limits_.max_inlier_rmse_m = positive("quality_max_inlier_rmse_m", 0.20);
    quality_limits_.max_full_rmse_m = positive("quality_max_full_rmse_m", 0.50);
    quality_limits_.high_overlap_ratio = positive("quality_high_overlap_ratio", 0.80);
    quality_limits_.high_inlier_rmse_m = positive("quality_high_inlier_rmse_m", 0.15);
    quality_limits_.high_full_rmse_m = positive("quality_high_full_rmse_m", 0.35);
    quality_limits_.robust_distance_cap_m = positive("quality_robust_distance_cap_m", 1.0);
    quality_limits_.max_robust_rmse_m = positive("quality_max_robust_rmse_m", 0.50);
    quality_limits_.high_robust_rmse_m = positive("quality_high_robust_rmse_m", 0.35);
    quality_limits_.min_geometry_eigenvalue_ratio = positive("quality_min_geometry_eigenvalue_ratio", 0.001);
    quality_limits_.min_source_points = 30;
    quality_limits_.min_target_points = 100;
    quality_limits_.min_ndt_weight = positive("quality_min_ndt_weight", 0.05);
    quality_limits_.min_ndt_support_ratio = positive("quality_min_ndt_support_ratio", 0.50);
    quality_limits_.high_ndt_support_ratio = positive("quality_high_ndt_support_ratio", 0.60);
    quality_limits_.geometry_rotation_scale_m = positive("quality_geometry_rotation_scale_m", 5.0);
    quality_limits_.high_geometry_eigenvalue_ratio = positive("quality_high_geometry_eigenvalue_ratio", 0.01);
    if (!relocalization_quality_detail::valid_ndt(quality_limits_) ||
        !relocalization_quality_detail::valid_robust(quality_limits_))
      throw std::invalid_argument("invalid NDT support or geometry thresholds");
    if (quality_limits_.min_overlap_ratio > 1 || quality_limits_.high_overlap_ratio > 1 ||
        quality_limits_.high_overlap_ratio < quality_limits_.min_overlap_ratio ||
        quality_limits_.high_inlier_rmse_m > quality_limits_.max_inlier_rmse_m ||
        quality_limits_.high_full_rmse_m > quality_limits_.max_full_rmse_m)
      throw std::invalid_argument("invalid relocalization quality thresholds");
    if (max_pair_age_s_ > 3600.0 || max_future_stamp_s_ > 60.0 ||
        request_timeout_s_ > 86400.0 || data_wait_timeout_s_ > request_timeout_s_ ||
        high_max_yaw_correction_deg_ >= 180.0 ||
        ambiguity_rotation_deg_ >= 180.0 || ambiguity_overlap_gap_ > 1.0 ||
        ambiguity_relative_fitness_gap_ > 1.0)
      throw std::invalid_argument("invalid localization time or ambiguity thresholds");
    if (max_frame_attempts_ < 1 || max_full_search_runs_ < 1 || max_ndt_calls_ < 1)
      throw std::invalid_argument("relocalization attempt and NDT call budgets must be positive");
    if (ndt_translation_epsilon_m_ >= ndt_step_size_ ||
        ndt_rotation_epsilon_deg_ >= 180.0 || ndt_max_iterations_ < 1)
      throw std::invalid_argument("invalid NDT convergence settings");
    const double ndt_translation_epsilon_sq =
        ndt_translation_epsilon_m_ * ndt_translation_epsilon_m_;
    const double ndt_rotation_epsilon_cos =
        std::cos(ndt_rotation_epsilon_deg_ * M_PI / 180.0);
    settings << " ndt_resolution_m=" << ndt_resolution_
             << " ndt_step_size_m=" << ndt_step_size_
             << " ndt_translation_epsilon_m=" << ndt_translation_epsilon_m_
             << " ndt_translation_epsilon_squared=" << ndt_translation_epsilon_sq
             << " ndt_rotation_epsilon_deg=" << ndt_rotation_epsilon_deg_
             << " ndt_rotation_epsilon_cos=" << ndt_rotation_epsilon_cos
             << " ndt_line_search_min_step_parameter=" << ndt_translation_epsilon_sq / 2.0
             << " ndt_max_iterations=" << ndt_max_iterations_
             << " relocalization_request_timeout_s=" << request_timeout_s_
             << " relocalization_data_wait_timeout_s=" << data_wait_timeout_s_
             << " relocalization_max_frame_attempts=" << max_frame_attempts_
             << " relocalization_max_full_search_runs=" << max_full_search_runs_
             << " relocalization_max_total_ndt_calls=" << max_ndt_calls_
             << " quality_inlier_distance_m=" << quality_limits_.overlap_distance_m
             << " quality_min_overlap_ratio=" << quality_limits_.min_overlap_ratio
             << " quality_max_inlier_rmse_m=" << quality_limits_.max_inlier_rmse_m
             << " quality_max_full_rmse_m=" << quality_limits_.max_full_rmse_m
             << " quality_high_overlap_ratio=" << quality_limits_.high_overlap_ratio
             << " quality_high_inlier_rmse_m=" << quality_limits_.high_inlier_rmse_m
             << " quality_high_full_rmse_m=" << quality_limits_.high_full_rmse_m
             << " quality_robust_distance_cap_m=" << quality_limits_.robust_distance_cap_m
             << " quality_max_robust_rmse_m=" << quality_limits_.max_robust_rmse_m
             << " quality_high_robust_rmse_m=" << quality_limits_.high_robust_rmse_m
             << " quality_min_geometry_eigenvalue_ratio=" << quality_limits_.min_geometry_eigenvalue_ratio
             << " quality_min_ndt_weight=" << quality_limits_.min_ndt_weight
             << " quality_min_ndt_support_ratio=" << quality_limits_.min_ndt_support_ratio
             << " quality_high_ndt_support_ratio=" << quality_limits_.high_ndt_support_ratio
             << " quality_geometry_rotation_scale_m=" << quality_limits_.geometry_rotation_scale_m
             << " quality_high_geometry_eigenvalue_ratio=" << quality_limits_.high_geometry_eigenvalue_ratio
             << " relocalization_allow_high_confidence_early_exit=" << std::boolalpha << allow_high_confidence_early_exit_
             << " relocalization_high_max_xy_correction_m=" << high_max_xy_correction_m_
             << " relocalization_high_max_yaw_correction_deg=" << high_max_yaw_correction_deg_
             << " localization_max_pair_age_s=" << max_pair_age_s_
             << " localization_max_future_stamp_s=" << max_future_stamp_s_
             << " pcl_version=" << PCL_MAJOR_VERSION << '.' << PCL_MINOR_VERSION
             << '.' << PCL_REVISION_VERSION;
    ray_max_length_ = positive("ray_max_length", 30.0);
    if (ray_max_length_ <= evidence_voxel_size_ ||
        ray_max_length_ <= evidence_voxel_size_ * (ray_step_ratio_ + ray_endpoint_margin_ratio_) ||
        ray_max_length_ * std::numeric_limits<double>::epsilon() >= evidence_voxel_size_ * ray_step_ratio_)
      throw std::invalid_argument("ray_max_length must allow a representable step before the endpoint margin");
    (void)nav_async::Diagnostics::instance();
    stats_.enabled = declare_parameter<bool>("performance_statistics_enabled", false);
    const double period = positive("performance_statistics_period_s", 5.0);
    if (period < 0.1 || period > 86400)
      throw std::invalid_argument("performance_statistics_period_s must be in [0.1,86400]");
    settings << " performance_statistics_enabled=" << std::boolalpha << stats_.enabled
             << (overrides.count("performance_statistics_enabled") ? "(explicit)" : "(default)");
    RCLCPP_INFO(get_logger(), "Backend settings (m, ratios unitless, period in s):%s", settings.str().c_str());
    if (raycast_source_voxel_size_ < keyframe_voxel_size_)
      RCLCPP_WARN(get_logger(), "Ray sampling limited by stored keyframes, using all stored endpoints");
    if (stats_.enabled)
      stats_timer_ = create_wall_timer(std::chrono::duration<double>(period), [this] {
        size_t odom_size = 0, cloud_size = 0, pending_peak = 0, evicted = 0;
        {
          std::lock_guard<std::mutex> lock(pair_mutex_);
          odom_size = odoms_.size();
          cloud_size = clouds_.size();
          pending_peak = pending_peak_;
          evicted = evicted_;
          pending_peak_ = evicted_ = 0;
        }
        stats_.report(get_logger(), odom_size, cloud_size, pending_peak, evicted);
      });
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    localization_radius_ = declare_parameter<double>("localization_radius", 20.0);
    search_xy_ = declare_parameter<double>("initial_pose_search_xy", 2.0);
    search_step_ = declare_parameter<double>("initial_pose_search_step", 1.0);
    search_yaw_deg_ = declare_parameter<double>("initial_pose_search_yaw_deg", 15.0);
    search_yaw_step_deg_ = declare_parameter<double>("initial_pose_search_yaw_step_deg", 15.0);
    local_search_xy_ = positive("relocalization_local_xy_radius_m", 0.5);
    local_search_step_ = positive("relocalization_local_xy_step_m", 0.5);
    local_search_yaw_deg_ = positive("relocalization_local_yaw_radius_deg", 5.0);
    local_search_yaw_step_deg_ = positive("relocalization_local_yaw_step_deg", 5.0);
    // Bound seed generation before converting floating ratios to integer loops.
    const auto valid_grid = [](double xy, double step, double yaw, double yaw_step) {
      if (!std::isfinite(xy) || !std::isfinite(step) || !std::isfinite(yaw) ||
          !std::isfinite(yaw_step) || xy < 0.0 || xy > 1000000.0 || step <= 0.0 || yaw < 0.0 ||
          yaw >= 180.0 || yaw_step <= 0.0) return false;
      const double x = xy / step, a = yaw / yaw_step;
      if (!std::isfinite(x) || !std::isfinite(a) || x > 100.0 || a > 100.0) return false;
      const double side = 2.0 * std::round(x) + 1.0;
      return side * side * (2.0 * std::round(a) + 1.0) <= 10000.0;
    };
    if (!valid_grid(search_xy_, search_step_, search_yaw_deg_, search_yaw_step_deg_) ||
        !valid_grid(local_search_xy_, local_search_step_, local_search_yaw_deg_, local_search_yaw_step_deg_) ||
        local_search_xy_ > search_xy_ || local_search_yaw_deg_ > search_yaw_deg_ ||
        !std::isfinite(max_fitness_) || !std::isfinite(localization_radius_) ||
        !std::isfinite(max_alignment_translation_) || !std::isfinite(max_alignment_angle_))
      throw std::invalid_argument("invalid or excessive NDT search grid/limits");
    RCLCPP_INFO(get_logger(), "Relocalization search: local_xy=%.3f step=%.3f local_yaw=%.3f step=%.3f "
        "full_xy=%.3f step=%.3f full_yaw=%.3f step=%.3f ambiguity_xy_or_translation=%.3f "
        "ambiguity_rotation_deg=%.3f relative_fitness_gap=%.3f overlap_gap=%.3f inlier_rmse_gap=%.3f",
        local_search_xy_, local_search_step_, local_search_yaw_deg_, local_search_yaw_step_deg_,
        search_xy_, search_step_, search_yaw_deg_, search_yaw_step_deg_, ambiguity_translation_m_,
        ambiguity_rotation_deg_, ambiguity_relative_fitness_gap_, ambiguity_overlap_gap_, ambiguity_inlier_rmse_gap_m_);
    if ((mode_ != "mapping" && mode_ != "localization") || keyframe_distance_ <= 0 ||
        keyframe_angle_ <= 0 || loop_distance_ <= 0 || loop_min_separation_ < 2 ||
        max_fitness_ <= 0 || localization_radius_ <= 0 ||
        max_alignment_translation_ <= 0 || max_alignment_angle_ <= 0 ||
        static_min_hit_frames_ < 2 || old_clear_min_free_frames_ < 2)
      throw std::runtime_error("invalid backend configuration");
    auto qos = rclcpp::SensorDataQoS();
    cloud_qos_ = qos;
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic_, qos,
        [this](nav_msgs::msg::Odometry::SharedPtr m) { on_odom(*m); });
    create_cloud_subscription();
    grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "slam/occupancy_grid", rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(state_mutex_);
          latest_grid_ = std::move(m);
          ++live_grid_receive_sequence_;
          live_grid_receive_ros_ns_ = now().nanoseconds();
          live_grid_receive_monotonic_ns_ = monotonic_now_ns();
        });
    initial_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) { on_initial(*m); });
    correction_pub_ = create_publisher<geometry_msgs::msg::TransformStamped>("map_to_odom", 10);
    if (mode_ == "localization") {
      localization_correction_epoch_ = static_cast<uint64_t>(monotonic_now_ns());
      localization_correction_pub_ = create_publisher<nav2_msgs::msg::LocalizationCorrection>(
          "localization_correction", rclcpp::QoS(1).reliable().transient_local());
      correction_status_pub_ = create_publisher<std_msgs::msg::String>(
          "localization_correction_status", rclcpp::QoS(1).reliable().transient_local());
      revoke_localization_correction();
    }
    status_pub_ = create_publisher<std_msgs::msg::String>("backend_status", rclcpp::QoS(1).transient_local());
    diagnostics_pub_ = create_publisher<std_msgs::msg::String>(
        get_parameter("diagnostics_topic").as_string(), 50);
    static_map_diagnostics_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "slam/static_map_diagnostics", rclcpp::QoS(1).reliable());
    if (mode_ == "mapping" && !map_path_.empty()) {
      incremental_quality_sub_ = create_subscription<geometry_msgs::msg::Vector3Stamped>(
          "lio_mapping_quality", qos,[this](geometry_msgs::msg::Vector3Stamped::ConstSharedPtr m){
            if(m->header.frame_id!=odom_frame_)return;
            {
              std::lock_guard<std::mutex> lock(incremental_quality_mutex_);
              incremental_quality_[stamp_ns(m->header.stamp)] =
                  m->vector.z==1. && std::isfinite(m->vector.x) &&
                  m->vector.x>=incremental_lio_min_geometry_ratio_ && m->vector.y==0.;
              while(incremental_quality_.size()>80)incremental_quality_.erase(incremental_quality_.begin());
            }
            incremental_quality_cv_.notify_all();
          });
      tentative_cloud_pub_=create_publisher<sensor_msgs::msg::PointCloud2>(
          "slam/incremental_tentative_cloud",rclcpp::QoS(1).reliable().transient_local());
      incremental_status_pub_ = create_publisher<std_msgs::msg::String>(
          "slam/incremental_mapping_status", rclcpp::QoS(1).reliable().transient_local());
    }
    if (mode_ == "mapping")
      mapping_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "slam/mapping_cloud", rclcpp::QoS(1).reliable().transient_local());
    save_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    optimize_srv_ = create_service<std_srvs::srv::Trigger>("optimize_and_save_map",
        [this](std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          try { optimize_and_save(*response); }
          catch (const std::exception &e) { response->message = e.what(); }
        }, rmw_qos_profile_services_default, save_group_);
    reload_srv_ = create_service<std_srvs::srv::Trigger>("reload_map",
        [this](std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response) { reload_map(*response); });
    clear_localization_srv_ = create_service<std_srvs::srv::Trigger>("clear_localization",
        [this](std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          clear_localization(*response);
        });
    relocation_watch_ = create_wall_timer(std::chrono::milliseconds(50),
        [this] { watch_relocalization(); });
    cloud_watchdog_ = create_wall_timer(std::chrono::seconds(2), [this] { watch_cloud_health(); });
    if (!map_path_.empty() && !load_map())
      throw std::runtime_error("map_path was provided but map could not be loaded");
    if (mode_ == "mapping" && map_path_.empty()) {
      map_convention_ = "gravity_aligned_base_origin_v1";
      coordinate_datum_ = "base_link_at_mapping_start";
    }
    publish_status((target_ || incremental_mapper_) ? "waiting_initialpose" : (mode_ == "mapping" ? "mapping_new" : "waiting_map"));
    // Separate latest-only diagnostic worker; no access to matcher or map state.
    debug_stream_ = std::make_unique<lio_logging::DebugStream>(*this);
    online_dynamic_ = std::make_unique<OnlineDynamicDetector>(
        *this, *tf_buffer_, odom_frame_, imu_frame_, lidar_frame_, debug_stream_.get());
    worker_thread_ = std::thread([this] { worker_loop(); });
    if (mapping_cloud_pub_) {
      try {
        if(incremental_mapper_) incremental_thread_=std::thread([this]{incremental_lio_loop();});
        mapping_preview_thread_ = std::thread([this] { mapping_preview_loop(); });
      }
      catch (...) {
        worker_stopping_.store(true);
        work_cv_.notify_all();
        {std::lock_guard<std::mutex> lock(incremental_mutex_);incremental_cv_.notify_all();}
        incremental_quality_cv_.notify_all();
        if(incremental_thread_.joinable())incremental_thread_.join();
        worker_thread_.join();
        throw;
      }
    }
  }

  ~Backend() override {
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      mapping_preview_stopping_.store(true);
    }
    mapping_preview_cv_.notify_all();
    if (mapping_preview_thread_.joinable()) mapping_preview_thread_.join();
    if (online_dynamic_) online_dynamic_->stop();
    {
      std::lock_guard<std::mutex> lock(work_mutex_);
      worker_stopping_.store(true);
      for (auto it = work_queue_.begin(); it != work_queue_.end();) {
        if (it->pair) it = work_queue_.erase(it);
        else ++it;
      }
    }
    relocation_generation_.fetch_add(1);
    work_cv_.notify_all();
    {std::lock_guard<std::mutex> lock(incremental_mutex_);incremental_cv_.notify_all();}
    incremental_quality_cv_.notify_all();
    if(incremental_thread_.joinable())incremental_thread_.join();
    if (worker_thread_.joinable()) worker_thread_.join();
    cancel_active_request("shutdown");
    cancel_trace("shutdown");
    incremental_mapper_.reset();
    if (!incremental_cache_root_.empty() && !incremental_cache_fault_) {
      std::error_code error;
      fs::remove_all(incremental_cache_root_, error);
      if (error) RCLCPP_WARN(get_logger(), "Cannot remove incremental cache: %s", error.message().c_str());
    }
  }

 private:
  static int64_t stamp_ns(const builtin_interfaces::msg::Time &t) {
    return int64_t(t.sec) * 1000000000LL + t.nanosec;
  }
  static int64_t monotonic_now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static std::string semantic_frame(const std::string &frame) {
    const auto slash = frame.find_last_of('/');
    return slash == std::string::npos ? frame : frame.substr(slash + 1);
  }
  void publish_status(const std::string &value) {
    std_msgs::msg::String m; m.data = value; status_pub_->publish(m);
  }
  static std::string pose_json(const Pose &pose) {
    const Eigen::Quaterniond q(pose.rotation());
    std::ostringstream out;
    out << std::setprecision(12) << '[' << pose.translation().x() << ','
        << pose.translation().y() << ',' << pose.translation().z() << ','
        << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w() << ']';
    return out.str();
  }
  static std::string json_escape(const std::string &value) {
    std::ostringstream out;
    for (const unsigned char ch : value) {
      switch (ch) {
        case '"': out << "\\\""; break;
        case '\\': out << "\\\\"; break;
        case '\n': out << "\\n"; break;
        case '\r': out << "\\r"; break;
        case '\t': out << "\\t"; break;
        default:
          if (ch < 0x20) out << ' ';
          else out << static_cast<char>(ch);
      }
    }
    return out.str();
  }
  bool diagnostics_enabled() const {
    return get_parameter("diagnostics_enabled").as_bool();
  }
  void publish_diagnostic(const std::string &json) {
    if (!diagnostics_enabled() || !diagnostics_pub_) return;
    std_msgs::msg::String message;
    message.data = json;
    diagnostics_pub_->publish(message);
  }
  static void json_number(std::ostream &out, double value) {
    if (std::isfinite(value)) out << std::setprecision(12) << value;
    else out << "null";
  }
  void publish_ndt_diagnostic(const char *scope, const NdtDiagnostics &diag,
                              int64_t sensor_stamp_ns,
                              int source_keyframe_id = -1,
                              int target_keyframe_id = -1) {
    if (!diagnostics_enabled()) return;
    std::ostringstream event;
    event << "{\"event\":\"ndt_alignment\",\"scope\":\"" << scope
          << "\",\"sensor_stamp_ns\":" << sensor_stamp_ns
          << ",\"publish_ros_ns\":" << now().nanoseconds()
          << ",\"publish_monotonic_ns\":" << monotonic_now_ns()
          << ",\"source_keyframe_id\":" << source_keyframe_id
          << ",\"target_keyframe_id\":" << target_keyframe_id
          << ",\"attempted\":" << (diag.attempted ? "true" : "false")
          << ",\"converged\":" << (diag.converged ? "true" : "false")
          << ",\"accepted_by_existing_gates\":" << (diag.accepted ? "true" : "false")
          << ",\"source_points\":" << diag.source_points
          << ",\"target_points\":" << diag.target_points
          << ",\"elapsed_ms\":"; json_number(event, diag.elapsed_ms);
    event << ",\"fitness\":"; json_number(event, diag.fitness);
    event << ",\"fitness_limit_existing\":"; json_number(event, max_fitness_);
    event << ",\"delta_translation_m\":"; json_number(event, diag.delta_translation_m);
    event << ",\"translation_limit_existing_m\":"; json_number(event, max_alignment_translation_);
    event << ",\"delta_rotation_deg\":"; json_number(event, diag.delta_rotation_deg);
    event << ",\"rotation_limit_existing_deg\":";
    json_number(event, max_alignment_angle_ * 180.0 / M_PI);
    event << ",\"overlap_ratio_diagnostic_only\":"; json_number(event, diag.overlap_ratio);
    event << ",\"overlap_distance_threshold_m_diagnostic_only\":";
    json_number(event, diag.overlap_distance_m);
    event << ",\"rejection_reason\":\"" << json_escape(diag.rejection_reason)
          << "\",\"result_pose_xyz_qxyzw\":";
    if (diag.has_final_transform) event << pose_json(diag.result);
    else event << "null";
    event << '}';
    publish_diagnostic(event.str());
  }
  struct GridSnapshot {
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid;
    uint64_t sequence;
    builtin_interfaces::msg::Time stamp;
  };
  void publish_saved_map_diagnostic(const GridSnapshot &snapshot, const fs::path &session_dir,
                                   const StaticMapResult &static_map,
                                   int loop_edges, bool grid_saved) {
    if (!diagnostics_enabled()) return;
    std::ostringstream event;
    event << std::setprecision(12)
          << "{\"event\":\"saved_map_artifacts\",\"save_trigger\":\"optimize_and_save_map_service\""
          << ",\"session_directory\":\"" << json_escape(session_dir.string())
          << "\",\"pcd_path\":\"" << json_escape((session_dir / "optimized_map.pcd").string())
          << "\",\"pcd_point_count\":" << static_map.cloud->size()
          << ",\"pcd_geometry_pose_source\":\"ceres_optimized_historical_keyframes\""
          << ",\"pcd_rebuilt_after_graph_optimization\":true"
          << ",\"grid_saved\":" << (grid_saved ? "true" : "false")
          << ",\"saved_grid_path\":\"" << (grid_saved ? json_escape((session_dir / "map.yaml").string()) : "") << "\""
          << ",\"grid_source\":\"latest_live_occupancy_grid_snapshot\""
          << ",\"grid_reprojected_after_graph_optimization\":false"
          << ",\"pcd_and_saved_grid_share_optimized_historical_geometry\":false"
          << ",\"live_grid_receive_sequence\":" << snapshot.sequence
          << ",\"loop_edges_added_at_save\":" << loop_edges;
    if (snapshot.grid) {
      event << ",\"live_grid_stamp_ns\":" << stamp_ns(snapshot.grid->header.stamp)
            << ",\"live_grid_frame\":\"" << json_escape(snapshot.grid->header.frame_id)
            << "\",\"live_grid_resolution_m\":" << snapshot.grid->info.resolution
            << ",\"live_grid_width_cells\":" << snapshot.grid->info.width
            << ",\"live_grid_height_cells\":" << snapshot.grid->info.height
            << ",\"live_grid_origin_xyz\":[" << snapshot.grid->info.origin.position.x << ','
            << snapshot.grid->info.origin.position.y << ',' << snapshot.grid->info.origin.position.z << ']';
    } else {
      event << ",\"live_grid_stamp_ns\":null";
    }
    event << ",\"static_voxel_count\":" << static_map.voxels_evaluated
          << ",\"static_voxel_retained_old\":" << static_map.retained_old
          << ",\"static_voxel_retained_new\":" << static_map.retained_new
          << ",\"static_voxel_removed_old\":" << static_map.removed_old
          << ",\"static_voxel_excluded_new\":" << static_map.excluded_new << '}';
    publish_diagnostic(event.str());

    sensor_msgs::msg::PointCloud2 cloud_message;
    pcl::toROSMsg(*static_map.cloud, cloud_message);
    cloud_message.header.frame_id = map_frame_;
    cloud_message.header.stamp = snapshot.stamp;
    static_map_diagnostics_pub_->publish(cloud_message);
  }
  bool ensure_sensor_transforms() {
    if (have_sensor_transforms_) return true;
    try {
      const auto base_from_imu = tf_buffer_->lookupTransform(
          base_frame_, imu_frame_, tf2::TimePointZero);
      const auto imu_from_lidar = tf_buffer_->lookupTransform(
          imu_frame_, lidar_frame_, tf2::TimePointZero);
      base_from_imu_ = pose_from_transform(base_from_imu.transform);
      sensor_origin_in_imu_ = pose_from_transform(imu_from_lidar.transform).translation();
      have_sensor_transforms_ = true;
      RCLCPP_INFO(get_logger(), "Using static TF mounts %s->%s->%s",
          base_frame_.c_str(), lidar_frame_.c_str(), imu_frame_.c_str());
      return true;
    } catch (const tf2::TransformException &error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Waiting for static sensor TF (%s <- %s and %s <- %s): %s",
          base_frame_.c_str(), imu_frame_.c_str(), imu_frame_.c_str(),
          lidar_frame_.c_str(), error.what());
      return false;
    }
  }
  // Serialized by the existing request/state locks. This is a data snapshot,
  // not a TF broadcaster. Revocations carry a new epoch even when a new
  // accepted correction immediately replaces the invalid sample.
  void publish_correction_status(const char *status) {
    if (!correction_status_pub_ || correction_status_ == status) return;
    correction_status_ = status;
    std_msgs::msg::String msg;
    msg.data = status;
    correction_status_pub_->publish(msg);
  }

  void revoke_localization_correction() {
    if (!localization_correction_pub_) return;
    nav2_msgs::msg::LocalizationCorrection msg;
    msg.epoch = ++localization_correction_epoch_;
    msg.valid = false;
    publish_correction_status("unavailable");
    msg.correction.header.frame_id = map_frame_;
    msg.correction.child_frame_id = odom_frame_;
    localization_correction_pub_->publish(msg);
  }

  void publish_committed_localization_correction(
      const Eigen::Vector3d &anchor, const Eigen::Matrix<double, 6, 6> &covariance) {
    if (!localization_correction_pub_ || !map_to_odom_ || !target_ ||
        active_request_ || relocation_blocked_ || worker_stopping_.load()) return;
    const int64_t obs = correction_timing_.observation_ns;
    if (obs <= 0) return;
    const auto stamp = rclcpp::Time(obs, get_clock()->get_clock_type());
    // Zero deadline means the backend does not expire an accepted correction.
    // The observation stamp itself is never changed by dead reckoning.
    const auto deadline = tf_max_correction_age_s_ > 0.0
        ? stamp + rclcpp::Duration::from_seconds(tf_max_correction_age_s_)
        : rclcpp::Time(0, 0, get_clock()->get_clock_type());
    if (tf_max_correction_age_s_ > 0.0 && now() > deadline) return;
    nav2_msgs::msg::LocalizationCorrection msg;
    msg.valid = true;
    msg.epoch = localization_correction_epoch_;
    msg.valid_until = deadline;
    msg.anchor.x = anchor.x();
    msg.anchor.y = anchor.y();
    msg.anchor.z = anchor.z();
    for (int row = 0; row < 6; ++row) {
      for (int col = 0; col < 6; ++col) {
        msg.covariance[row * 6 + col] = covariance(row, col);
      }
    }
    msg.correction.header.stamp = stamp;
    msg.correction.header.frame_id = map_frame_;
    msg.correction.child_frame_id = odom_frame_;
    const auto & transform = *map_to_odom_;
    const Eigen::Quaterniond q(transform.rotation());
    msg.correction.transform.translation.x = transform.translation().x();
    msg.correction.transform.translation.y = transform.translation().y();
    msg.correction.transform.translation.z = transform.translation().z();
    msg.correction.transform.rotation.x = q.x();
    msg.correction.transform.rotation.y = q.y();
    msg.correction.transform.rotation.z = q.z();
    msg.correction.transform.rotation.w = q.w();
    localization_correction_pub_->publish(msg);
  }

  void publish_map_to_odom(const Pose &map_odom, const builtin_interfaces::msg::Time &stamp) {
    if(incremental_mapper_){
      if(stamp_ns(stamp)<=incremental_published_stamp_)return;
      incremental_published_stamp_=stamp_ns(stamp);
    }
    geometry_msgs::msg::TransformStamped correction;
    correction.header.stamp = stamp;
    correction.header.frame_id = map_frame_;
    correction.child_frame_id = odom_frame_;
    correction.transform.translation.x = map_odom.translation().x();
    correction.transform.translation.y = map_odom.translation().y();
    correction.transform.translation.z = map_odom.translation().z();
    const Eigen::Quaterniond rotation(map_odom.rotation());
    correction.transform.rotation.x = rotation.x();
    correction.transform.rotation.y = rotation.y();
    correction.transform.rotation.z = rotation.z();
    correction.transform.rotation.w = rotation.w();
    correction_pub_->publish(correction);
    if (diagnostics_enabled()) {
      std::ostringstream event;
      event << std::setprecision(12)
            << "{\"event\":\"map_to_odom_correction\",\"stamp_ns\":" << stamp_ns(stamp)
            << ",\"publish_ros_ns\":" << now().nanoseconds()
            << ",\"publish_monotonic_ns\":" << monotonic_now_ns()
            << ",\"parent_frame\":\"" << json_escape(map_frame_)
            << "\",\"child_frame\":\"" << json_escape(odom_frame_)
            << "\",\"translation_xyz\":[" << map_odom.translation().x() << ','
            << map_odom.translation().y() << ',' << map_odom.translation().z()
            << "],\"rotation_xyzw\":[" << rotation.x() << ',' << rotation.y() << ','
            << rotation.z() << ',' << rotation.w() << "],\"source\":\"backend_map_to_odom\"}";
      publish_diagnostic(event.str());
    }
  }
  // Called only by the validated localization odometry callback. The accepted
  // correction is a piecewise-constant map->odom relation, not a new observation.
  // Never stamp it with wall time or with an unvalidated odometry sample.
  void publish_localization_on_odom(const builtin_interfaces::msg::Time &stamp) {
    // Do not wait behind a reload or a commit. A subsequent odom callback retries.
    // Keep the established request -> state lock order, including publication,
    // so a failed/active relocation or map reload cannot race an old correction.
    std::unique_lock<std::mutex> request_lock(request_mutex_, std::try_to_lock);
    if (!request_lock.owns_lock() || active_request_ || relocation_blocked_) return;
    std::unique_lock<std::mutex> state_lock(state_mutex_, std::try_to_lock);
    if (!state_lock.owns_lock() || !map_to_odom_ || !target_ || worker_stopping_.load()) return;
    const int64_t key = stamp_ns(stamp), current = now().nanoseconds();
    if (!correction_timing_.can_publish(key, current, tf_max_odom_age_s_,
                                       tf_max_correction_age_s_, max_future_stamp_s_)) {
      if (tf_max_correction_age_s_ > 0.0 &&
          correction_timing_.observation_age_s(current) > tf_max_correction_age_s_)
        publish_correction_status("expired");
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "[LOCALIZATION_TF_HELD] odom_age_s=%.3f correction_observation_age_s=%.3f "
          "last_published_ns=%lld",
          (static_cast<long double>(current) - key) * 1e-9L > 0
              ? static_cast<double>((static_cast<long double>(current) - key) * 1e-9L) : 0.0,
          static_cast<double>((static_cast<long double>(current) -
                               correction_timing_.observation_ns) * 1e-9L),
          static_cast<long long>(correction_timing_.published_ns));
      return;
    }
    if (correction_timing_.degraded(current, correction_warn_age_s_)) {
      publish_correction_status("dead_reckoning");
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "[LOCALIZATION_DEGRADED] correction_observation_age_s=%.3f "
          "last_valid_correction_preserved=true",
          static_cast<double>(correction_timing_.observation_age_s(current)));
    } else {
      if (correction_status_ == "dead_reckoning")
        RCLCPP_INFO(get_logger(), "[LOCALIZATION_RECOVERED] NDT correction refreshed");
      publish_correction_status("tracking");
    }
    publish_map_to_odom(*map_to_odom_, stamp);
    correction_timing_.published_ns = key;
    RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000,
        "[LOCALIZATION_TF_PUBLISHED] observation_ns=%lld commit_ros_ns=%lld effective_ns=%lld",
        static_cast<long long>(correction_timing_.observation_ns),
        static_cast<long long>(correction_timing_.commit_ros_ns), static_cast<long long>(key));
  }
  bool localization_stamp_fresh(int64_t stamp) const {
    const int64_t current = now().nanoseconds();
    if (stamp <= 0 || current <= 0) return false;
    const long double age = (static_cast<long double>(current) - stamp) * 1e-9L;
    return age <= max_pair_age_s_ && age >= -max_future_stamp_s_;
  }
  void initialize_new_map_origin(const Pose &odom_imu,
                                 const builtin_interfaces::msg::Time &stamp) {
    const Pose odom_base = odom_imu * base_from_imu_.inverse();
    const Eigen::Vector3d forward = odom_base.linear().col(0);
    const double horizontal_forward = std::hypot(forward.x(), forward.y());
    if (!std::isfinite(horizontal_forward) || horizontal_forward < 1e-6) {
      throw std::runtime_error("cannot initialize map X axis from vertical base_link forward axis");
    }
    const double yaw = std::atan2(forward.y(), forward.x());
    Pose map_from_odom = Pose::Identity();
    map_from_odom.linear() = Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    map_from_odom.translation() = -map_from_odom.linear() * odom_base.translation();
    map_to_odom_ = map_from_odom;
    map_convention_ = "gravity_aligned_base_origin_v1";
    coordinate_datum_ = "base_link_at_mapping_start";
    publish_map_to_odom(*map_to_odom_, stamp);
    RCLCPP_INFO(get_logger(),
        "initialized new map at the first base_link pose: map is gravity aligned, base origin is (0,0,0), yaw=%.3f rad",
        yaw);
  }
  void create_cloud_subscription() {
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(cloud_topic_, cloud_qos_,
        [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { on_cloud(std::move(*m)); });
  }
  // DDS discovery occasionally leaves this participant's point cloud endpoint in a
  // state where the peer is discovered but no sample is ever delivered: odometry
  // keeps flowing while the cloud callback never fires and localization stays in
  // waiting_initialpose forever. Recreating the subscription recovers it, so watch
  // for that condition instead of relying on startup order.
  void watch_cloud_health() {
    if (cloud_seen_) { cloud_watchdog_->cancel(); return; }
    if (!first_odom_wall_) return;
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_odom_wall_).count() > 3.0) return;
    const double silent = std::chrono::duration<double>(now - *first_odom_wall_).count();
    if (silent < 5.0) return;
    if (cloud_resubscribe_attempts_ >= 15) {
      RCLCPP_ERROR(get_logger(),
          "no cloud on %s for %.0f s while odometry flows (%zu msgs); giving up after %d resubscribe attempts",
          cloud_topic_.c_str(), silent, odom_count_, cloud_resubscribe_attempts_);
      cloud_watchdog_->cancel();
      return;
    }
    ++cloud_resubscribe_attempts_;
    RCLCPP_WARN(get_logger(),
        "no cloud on %s for %.0f s while odometry flows (%zu msgs); recreating subscription (attempt %d)",
        cloud_topic_.c_str(), silent, odom_count_, cloud_resubscribe_attempts_);
    create_cloud_subscription();
  }
  // Legacy mapping trace; the new localization worker uses ActiveRequest instead.
  struct Trace {
    size_t id = 0, attempt = 0, calls = 0, consecutive_failures = 0;
    int64_t deadline = 0, data_deadline = 0;
    int64_t start = 0, idle = 0, last_log = 0;
    double wait = 0, prep = 0, target = 0, ndt = 0, checks = 0;
    double frame_prep = 0, frame_target = 0, grid = 0, commit = 0;
    int64_t stamp = 0;
    double score = std::numeric_limits<double>::quiet_NaN(), ms = 0;
    int iterations = 0;
    bool converged = false;
    const char *reason = "waiting_pair";
    std::string previous;
#ifdef LIO_NDT_ITERATION_TRACE
    std::array<size_t, 6> exits{};
#endif
  } trace_;
  std::atomic<size_t> request_sequence_{0};
  int64_t request_last_wait_log_ns_ = 0;
  rclcpp::TimerBase::SharedPtr relocation_watch_;
  static double since_ms(int64_t start) { return (monotonic_now_ns() - start) * 1e-6; }
#ifdef LIO_NDT_ITERATION_TRACE
  void report_iterations(int candidate, size_t points) {
    if (!trace_.id) return;
    const auto &sample = ndt_probe::sample;
    static constexpr const char *names[] = {"unknown", "zero_direction", "nan_direction",
                                            "small_step", "limit", "limit_and_step"};
    auto &count = trace_.exits[sample.exit];
    ++count;
    for (size_t i = 0; i < sample.count; ++i) {
      const auto &r = sample.rows[i];
      LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_ITERATION] request_id=%zu attempt_id=%zu "
          "candidate_id=%d iteration=%zu objective=%.15g delta_objective=%.12g "
          "delta_translation_m=%.12g delta_rotation_rad=%.12g gradient_norm=%.12g "
          "supported=%zu source_points=%zu derivative_evaluations=%d line_exit=%s "
          "svd_available=%d sv_max=%.12g sv_min=%.12g",
          trace_.id, trace_.attempt, candidate, i, r.score, r.change, r.translation,
          r.rotation, r.gradient, r.supported, points, r.trials, r.line_exit,
          int(i + 1 < sample.count || sample.exit == ndt_probe::Sample::zero_direction ||
              sample.exit == ndt_probe::Sample::nan_direction), r.sv_max, r.sv_min);
    }
    LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_EXIT] request_id=%zu attempt_id=%zu "
        "candidate_id=%d exit=%s count_for_reason=%zu", trace_.id, trace_.attempt,
        candidate, names[sample.exit], count);
  }
#endif
  void log_wait() {
    auto &t = trace_;
    t.last_log = monotonic_now_ns();
    RCLCPP_INFO(get_logger(), "[RELOCALIZATION_WAITING_DATA] request_id=%zu attempts=%zu "
        "last_reason=%s pending_odom=%zu pending_cloud=%zu total_ms=%.3f",
        t.id, t.attempt, t.reason, odoms_.size(), clouds_.size(), since_ms(t.start));
  }
  void terminate_request(const char *terminal, const char *reason) {
    if (!trace_.id) return;
    RCLCPP_WARN(get_logger(), "[RELOCALIZATION_%s] request_id=%zu reason=%s attempts=%zu ndt_calls=%zu total_ms=%.3f committed_pose_preserved=%s navigation_ready=false",
        terminal, trace_.id, reason, trace_.attempt, trace_.calls, since_ms(trace_.start),
        map_to_odom_ ? "true" : "unavailable");
    trace_ = {};
    candidate_map_to_odom_.reset();
    initialpose_clicked_base_.reset();
    search_pending_result_.reset();
    search_pending_ = false;
    publish_status("localization_failed");
  }
  void cancel_trace(const char *why) {
    if (!trace_.id) return;
    RCLCPP_INFO(get_logger(), "[RELOCALIZATION_CANCELLED] request_id=%zu attempts=%zu reason=%s total_ms=%.3f",
        trace_.id, trace_.attempt, why, since_ms(trace_.start));
    trace_ = {};
  }
  void finish_attempt(const char *reason, size_t source, size_t target) {
    auto &t = trace_;
    if (!t.id) return;
    const bool ok = reason == nullptr;
    t.reason = ok ? "accepted" : reason;
    if (ok || t.previous != t.reason || since_ms(t.last_log) >= 5000 ||
        diagnostics_enabled() || rcutils_logging_logger_is_enabled_for(get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG)) {
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_MATCH_%s] request_id=%zu attempt_id=%zu "
          "sensor_stamp_ns=%lld source_points=%zu target_points=%zu preprocess_ms=%.3f target_prepare_ms=%.3f "
          "grid_ndt_ms=%.3f ndt_ms=%.3f iterations=%d converged=%d fitness_score=%.9g "
          "accepted=%d reason=%s consecutive_success=%d total_ms=%.3f",
          ok ? "ACCEPTED" : "REJECTED", t.id, t.attempt, static_cast<long long>(t.stamp), source, target, t.frame_prep,
          t.frame_target, t.grid, t.ms, t.iterations, t.converged, t.score, ok,
          t.reason, ok, since_ms(t.start));
      t.last_log = monotonic_now_ns();
      t.previous = t.reason;
    }
    if (ok) {
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_COMPLETED] request_id=%zu attempts=%zu "
          "total_ms=%.3f data_wait_ms=%.3f preprocess_ms=%.3f target_prepare_ms=%.3f "
          "ndt_total_ms=%.3f align_calls=%zu quality_ms=%.3f commit_ms=%.3f confirmation_wait_ms=0 "
          "fitness_score=%.9g map_to_odom_committed=true status=localized",
          t.id, t.attempt, since_ms(t.start), t.wait, t.prep, t.target, t.ndt, t.calls, t.checks, t.commit, t.score);
      t = {};
    } else {
      ++t.consecutive_failures;
      t.idle = monotonic_now_ns();
      if (t.calls >= static_cast<size_t>(max_ndt_calls_))
        terminate_request("FAILED", "ndt_call_budget_exhausted");
    }
  }
  void trim_pending() {
    pending_peak_ = std::max(pending_peak_, odoms_.size() + clouds_.size());
    while (odoms_.size() > 40) { odoms_.erase(odoms_.begin()); ++evicted_; }
    while (clouds_.size() > 40) { clouds_.erase(clouds_.begin()); ++evicted_; }
  }
  void on_odom(const nav_msgs::msg::Odometry &m) {
    stats_.count(BackendStatistics::Event::OdomReceived);
    // LIO_DETAIL(debug_stream_.get(), get_logger(), "Odometry sample frame=%s child=%s stamp=%lld",
    //     m.header.frame_id.c_str(), m.child_frame_id.c_str(),
    //     static_cast<long long>(stamp_ns(m.header.stamp)));
    if (m.header.frame_id != odom_frame_) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Unexpected odom frame: %s", m.header.frame_id.c_str()); return; }
    if (m.child_frame_id != imu_frame_) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Unexpected odometry child frame: %s (expected %s)", m.child_frame_id.c_str(), imu_frame_.c_str()); return; }
    ++odom_count_;
    last_odom_wall_ = std::chrono::steady_clock::now();
    if (!first_odom_wall_) first_odom_wall_ = last_odom_wall_;
    try { (void)pose_from_msg(m.pose.pose); }
    catch (const std::exception &e) { RCLCPP_WARN(get_logger(), "Odom rejected: %s", e.what()); return; }
    const auto odom_stamp = stamp_ns(m.header.stamp);
    if (mode_ == "localization" && !localization_stamp_fresh(odom_stamp)) {
      NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "[MATCH_INPUT_DROPPED] reason=odom_stamp_not_fresh stamp=%lld",
          static_cast<long long>(odom_stamp));
      return;
    }
    if (mode_ == "localization") publish_localization_on_odom(m.header.stamp);
    if(incremental_mapper_ && localization_stamp_fresh(odom_stamp)){
      std::lock_guard<std::mutex> lock(state_mutex_);
      if(map_to_odom_&&!mapping_click_&&!candidate_map_to_odom_)
        publish_map_to_odom(*map_to_odom_,m.header.stamp);
    }
    {
      std::lock_guard<std::mutex> lock(pair_mutex_);
      odoms_[odom_stamp] = m;
      trim_pending();
    }
    {
      std::lock_guard<std::mutex> lock(odom_state_mutex_);
      odom_history_[odom_stamp] = pose_from_msg(m.pose.pose);
      while (odom_history_.size() > 200) odom_history_.erase(odom_history_.begin());
      if (mode_ == "localization") {
        const int64_t cutoff = now().nanoseconds() - static_cast<int64_t>(max_pair_age_s_ * 1e9);
        while (!odom_history_.empty() && odom_history_.begin()->first < cutoff)
          odom_history_.erase(odom_history_.begin());
      }
    }
    const auto key = odom_stamp;
    if (has_pair(key)) consume(key);
    try_initialize_active_request();
  }
  void on_cloud(sensor_msgs::msg::PointCloud2 &&m) {
    stats_.count(BackendStatistics::Event::CloudReceived);
    cloud_seen_ = true;
    // LIO_DETAIL(debug_stream_.get(), get_logger(), "Cloud sample frame=%s stamp=%lld points=%u",
    //     m.header.frame_id.c_str(), static_cast<long long>(stamp_ns(m.header.stamp)),
    //     m.width * m.height);
    const auto key = stamp_ns(m.header.stamp);
    if (mode_ == "localization" && !localization_stamp_fresh(key)) {
      NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "[MATCH_INPUT_DROPPED] reason=cloud_stamp_not_fresh stamp=%lld",
          static_cast<long long>(key));
      return;
    }
    {
      std::lock_guard<std::mutex> lock(pair_mutex_);
      clouds_[key] = std::move(m);
      trim_pending();
    }
    if (has_pair(key)) consume(key);
  }
  bool has_pair(int64_t key) {
    std::lock_guard<std::mutex> lock(pair_mutex_);
    return odoms_.count(key) && clouds_.count(key);
  }
  void consume(int64_t key) {
    nav_msgs::msg::Odometry odom;
    sensor_msgs::msg::PointCloud2 cloud;
    {
      std::lock_guard<std::mutex> lock(pair_mutex_);
      auto oi = odoms_.find(key);
      auto ci = clouds_.find(key);
      if (oi == odoms_.end() || ci == clouds_.end()) return;
      odom = std::move(oi->second);
      cloud = std::move(ci->second);
      odoms_.erase(oi);
      clouds_.erase(ci);
    }
    stats_.count(BackendStatistics::Event::ExactPair);
    // A pair can expire while waiting for its counterpart. Do not spend
    // dynamic-detector copying or worker capacity on it in localization mode.
    if (mode_ == "localization" && !localization_stamp_fresh(key)) {
      NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "[MATCH_INPUT_DROPPED] reason=stale_before_enqueue stamp=%lld",
          static_cast<long long>(key));
      return;
    }
    // Diagnostic failure must never prevent the original NDT pair enqueue.
    if (online_dynamic_) online_dynamic_->offer(odom, cloud);
    const auto request_generation=relocation_generation_.load(), map_generation=map_generation_.load();
    if(incremental_mapper_){
      {
        std::lock_guard<std::mutex> lock(incremental_mutex_);
        if(!incremental_pending_||key>incremental_pending_->stamp)
          incremental_pending_=WorkItem{key,odom,cloud,request_generation,map_generation};
      }
      incremental_cv_.notify_one();
    }
    size_t dropped_now = 0;
    size_t dropped_total = 0;
    {
      std::lock_guard<std::mutex> lock(work_mutex_);
      size_t queued_pairs = 0;
      for (const auto &command : work_queue_) queued_pairs += command.pair.has_value();
      while (queued_pairs >= 2) {
        const auto oldest_pair = std::find_if(work_queue_.begin(), work_queue_.end(),
            [](const WorkerCommand &command) { return command.pair.has_value(); });
        if (oldest_pair == work_queue_.end()) break;
        work_queue_.erase(oldest_pair);
        --queued_pairs;
        ++worker_dropped_frames_;
        ++dropped_now;
      }
      WorkerCommand command;
      command.pair = WorkItem{key, std::move(odom), std::move(cloud),
                              request_generation, map_generation};
      work_queue_.push_back(std::move(command));
      dropped_total = worker_dropped_frames_;
    }
    if (dropped_now > 0) {
      stats_.count(BackendStatistics::Event::WorkerQueueDrop, dropped_now);
      NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "[MATCH_INPUT_DROPPED] reason=freshness_queue_capacity dropped_now=%zu dropped_total=%zu",
          dropped_now, dropped_total);
    }
    work_cv_.notify_one();
  }
  bool incremental_lio_trusted(const nav_msgs::msg::Odometry &odom,int64_t stamp,bool wait,
                               incremental_map::LioUncertainty *uncertainty=nullptr) {
    // Exact sensor stamp, never the latest unrelated diagnostic.
    {
      std::unique_lock<std::mutex> lock(incremental_quality_mutex_);
      if(wait) incremental_quality_cv_.wait_for(lock,std::chrono::milliseconds(40),[&]{
        return worker_stopping_.load()||incremental_quality_.count(stamp);
      });
      auto it=incremental_quality_.find(stamp);
      if(it==incremental_quality_.end()||!it->second)return false;
    }
    Eigen::Matrix<double,6,6> cov;
    for(int r=0;r<6;++r)for(int c=0;c<6;++c)cov(r,c)=odom.pose.covariance[r*6+c];
    if(!cov.allFinite()||!cov.isApprox(cov.transpose(),1e-6)||cov.diagonal().minCoeff()<=0.)return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> solver(cov);
    if(solver.info()!=Eigen::Success||solver.eigenvalues().minCoeff() < -1e-9)return false;
    // Trace is a conservative upper bound on the largest eigenvalue.
    const incremental_map::LioUncertainty u{std::sqrt(cov.topLeftCorner<3,3>().trace()),
                                            std::sqrt(cov.bottomRightCorner<3,3>().trace())};
    if(uncertainty)*uncertainty=u;
    return u.valid()&&u.position_std_m<=incremental_lio_max_position_std_m_ &&
           u.angle_std_rad<=incremental_lio_max_angle_std_rad_;
  }
  // Caller holds state_mutex_. A frozen preview cannot be staged or promoted;
  // clearing the anchor forces the next successful NDT to start a new session.
  void freeze_incremental_layer(const char *reason){
    incremental_mapper_->freeze_tentative();
    incremental_risk_raw_.reset();incremental_anchor_stamp_=0;
    incremental_lio_state_=reason;
  }
  // state_mutex_ serializes the sample watermark and drift proxy with NDT
  // commits. An older NDT result may only use the newer accumulated budget
  // as a conservative veto; promotion still excludes its own and future hits.
  incremental_map::DriftResult advance_incremental_risk(int64_t stamp,const Pose &raw,
      incremental_map::LioUncertainty uncertainty){
    if(!incremental_risk_raw_)return incremental_map::DriftResult::Invalid;
    if(stamp<=incremental_drift_.stamp)
      return incremental_drift_.within(incremental_drift_cfg_)?
          incremental_map::DriftResult::NonMonotonic:incremental_map::DriftResult::Uncertainty;
    // A latest-only mailbox can skip frames. Explicitly rejected geometry
    // samples between consumed pairs must not be hidden by that skip.
    {
      std::lock_guard<std::mutex> lock(incremental_quality_mutex_);
      for(auto it=incremental_quality_.upper_bound(incremental_drift_.stamp);
          it!=incremental_quality_.end()&&it->first<stamp;++it){
        if(!it->second)return incremental_map::DriftResult::Invalid;
      }
    }
    const Pose delta=incremental_risk_raw_->inverse()*raw;
    const auto result=incremental_drift_.advance(stamp,delta.translation().norm(),
        Eigen::AngleAxisd(delta.rotation()).angle(),uncertainty,incremental_drift_cfg_);
    if(result==incremental_map::DriftResult::Accepted)incremental_risk_raw_=raw;
    return result;
  }
  void incremental_lio_loop(){
    int64_t last_processed_stamp=0;
    while(!worker_stopping_.load()){
      std::optional<WorkItem> item;
      {
        std::unique_lock<std::mutex> lock(incremental_mutex_);
        incremental_cv_.wait(lock,[this]{return worker_stopping_.load()||incremental_pending_.has_value();});
        if(worker_stopping_.load())return;
        item=std::move(incremental_pending_);incremental_pending_.reset();
      }
      try{
        if(item->stamp<=last_processed_stamp)continue;
        last_processed_stamp=item->stamp;
        if(mapping_saving_.load()||!localization_stamp_fresh(item->stamp)||
           item->cloud.header.frame_id!=imu_frame_||item->odom.child_frame_id!=imu_frame_||
           item->odom.header.frame_id!=odom_frame_)continue;
        const Pose raw=pose_from_msg(item->odom.pose.pose);
        incremental_map::LioUncertainty uncertainty;
        const bool trusted=incremental_lio_trusted(item->odom,item->stamp,true,&uncertainty);
        Pose correction;
        uint64_t generation;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if(item->map_generation!=map_generation_.load()||item->request_generation!=relocation_generation_.load()||
             !map_to_odom_||mapping_click_||candidate_map_to_odom_||search_pending_||
             mapping_saving_.load()||incremental_cache_fault_||item->stamp<=incremental_anchor_stamp_)continue;
          // No anchor means waiting for the next independent NDT match. Keep
          // the previously reported reason and any frozen diagnostic snapshot.
          if(!incremental_risk_raw_)continue;
          if(!trusted){
            incremental_mapper_->discard_tentative();
            incremental_lio_state_="untrusted";
            incremental_risk_raw_.reset();incremental_anchor_stamp_=0;
            continue;
          }
          const auto risk=advance_incremental_risk(item->stamp,raw,uncertainty);
          if(risk==incremental_map::DriftResult::NonMonotonic)continue;
          if(risk!=incremental_map::DriftResult::Accepted){
            freeze_incremental_layer(risk==incremental_map::DriftResult::InputGap?"bounded_input_gap":
                risk==incremental_map::DriftResult::Uncertainty?"bounded_uncertainty":"untrusted");
            continue;
          }
          correction=*map_to_odom_;generation=correction_generation_;
        }
        if(uint64_t(item->cloud.width)*item->cloud.height>incremental_evidence_.max_points)continue;
        Cloud input;pcl::fromROSMsg(item->cloud,input);
        const Pose pose=correction*raw;
        std::vector<incremental_map::Point> points;points.reserve(input.size());
        for(const auto &point:input){
          if(!pcl::isFinite(point))continue;
          const Eigen::Vector3d p=pose*Eigen::Vector3d(point.x,point.y,point.z);
          points.push_back({float(p.x()),float(p.y()),float(p.z()),std::isfinite(point.intensity)?point.intensity:0.f});
        }
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if(generation!=correction_generation_||item->request_generation!=relocation_generation_.load()||
             item->map_generation!=map_generation_.load()||mapping_saving_.load()||incremental_cache_fault_||
             !incremental_risk_raw_||!localization_stamp_fresh(item->stamp))continue;
          const Eigen::Vector3d origin=pose.translation();
          if(incremental_mapper_->stage({origin.x(),origin.y(),origin.z()},points,item->stamp))
            incremental_lio_state_="staging";
        }
      }catch(const std::exception &e){
        std::lock_guard<std::mutex> lock(state_mutex_);
        if(incremental_risk_raw_){
          incremental_mapper_->discard_tentative();incremental_lio_state_="frame_error";
          incremental_risk_raw_.reset();incremental_anchor_stamp_=0;
        }
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"[INCREMENTAL_LIO] %s",e.what());
      }
    }
  }
  void worker_loop() {
    for (;;) {
      WorkerCommand command;
      {
        std::unique_lock<std::mutex> lock(work_mutex_);
        work_cv_.wait(lock, [this] { return worker_stopping_.load() || !work_queue_.empty(); });
        if (worker_stopping_.load() && work_queue_.empty()) return;
        command = std::move(work_queue_.front());
        work_queue_.pop_front();
      }
      try {
        if (command.task) command.task();
        else if (command.pair) {
          stats_.count(BackendStatistics::Event::WorkerDequeued);
          process_pair(std::move(*command.pair));
        }
      } catch (const std::exception &error) {
        RCLCPP_ERROR(get_logger(), "[MATCH_WORKER_EXCEPTION] %s", error.what());
      } catch (...) {
        RCLCPP_ERROR(get_logger(), "[MATCH_WORKER_EXCEPTION] unknown exception");
      }
    }
  }
  NdtSolverConfig solver_config() const {
    NdtSolverConfig config;
    config.resolution = ndt_resolution_;
    config.step_size = ndt_step_size_;
    config.translation_epsilon_m = ndt_translation_epsilon_m_;
    config.rotation_epsilon_deg = ndt_rotation_epsilon_deg_;
    config.max_iterations = ndt_max_iterations_;
    config.max_translation_correction_m = max_alignment_translation_;
    config.max_rotation_correction_rad = max_alignment_angle_;
    config.target_crop_radius_m = localization_radius_;
    config.source_voxel_size_m = registration_source_voxel_size_;
    config.local_xy_radius_m = local_search_xy_;
    config.local_xy_step_m = local_search_step_;
    config.local_yaw_radius_deg = local_search_yaw_deg_;
    config.local_yaw_step_deg = local_search_yaw_step_deg_;
    config.full_xy_radius_m = search_xy_;
    config.full_xy_step_m = search_step_;
    config.full_yaw_radius_deg = search_yaw_deg_;
    config.full_yaw_step_deg = search_yaw_step_deg_;
    config.max_ndt_calls = max_ndt_calls_;
    config.allow_high_confidence_early_exit = allow_high_confidence_early_exit_;
    config.high_max_xy_correction_m = high_max_xy_correction_m_;
    config.high_max_yaw_correction_deg = high_max_yaw_correction_deg_;
    config.ambiguity_translation_m = ambiguity_translation_m_;
    config.ambiguity_rotation_deg = ambiguity_rotation_deg_;
    config.ambiguity_relative_fitness_gap = ambiguity_relative_fitness_gap_;
    config.ambiguity_overlap_gap = ambiguity_overlap_gap_;
    config.ambiguity_inlier_rmse_gap_m = ambiguity_inlier_rmse_gap_m_;
    return config;
  }
  void try_initialize_active_request() {
    if (mode_ != "localization") return;
    {
      std::lock_guard<std::mutex> request_lock(request_mutex_);
      if (!active_request_ || active_request_->click_map_odom) return;
    }
    Pose base_from_imu;
    {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      if (!ensure_sensor_transforms()) return;
      base_from_imu = base_from_imu_;
    }
    size_t id = 0;
    uint64_t generation = 0;
    int64_t reference_stamp = 0;
    Pose clicked_base = Pose::Identity();
    {
      std::lock_guard<std::mutex> request_lock(request_mutex_);
      if (!active_request_ || active_request_->click_map_odom ||
          monotonic_now_ns() >= active_request_->deadline_ns ||
          monotonic_now_ns() >= active_request_->data_deadline_ns) return;
      id = active_request_->id;
      generation = active_request_->generation;
      reference_stamp = active_request_->click_reference_stamp_ns;
      clicked_base = active_request_->clicked_map_base;
    }
    const auto odom_base = odom_base_at(reference_stamp, base_from_imu);
    if (!odom_base) return;
    const Pose click_map_odom = clicked_base * odom_base->inverse();
    {
      std::lock_guard<std::mutex> request_lock(request_mutex_);
      if (!active_request_ || active_request_->id != id ||
          active_request_->generation != generation || active_request_->click_map_odom ||
          monotonic_now_ns() >= active_request_->deadline_ns ||
          monotonic_now_ns() >= active_request_->data_deadline_ns) return;
      active_request_->click_map_odom = click_map_odom;
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_DATA_READY] request_id=%zu click_reference_stamp_ns=%lld",
          id, static_cast<long long>(reference_stamp));
    }
  }
  // Caller owns request_mutex_. Keep terminal state and publication ordered
  // with on_initial() and try_commit_match(). Never clear the motion block here.
  void fail_active_request_locked(const char *reason) {
    if (!active_request_) return;
    const ActiveRequest failed = *active_request_;
    active_request_.reset();
    relocation_generation_.fetch_add(1);
    relocation_blocked_ = true;
    revoke_localization_correction();
    publish_status("localization_failed");
    RCLCPP_ERROR(get_logger(), "[RELOCALIZATION_FAILED] request_id=%zu generation=%llu reason=%s attempts=%zu "
        "ndt_calls=%zu total_ms=%.3f committed_pose_preserved=%s navigation_ready=false",
        failed.id, static_cast<unsigned long long>(failed.generation), reason, failed.attempts,
        failed.ndt_call_counter ? failed.ndt_call_counter->load() : failed.ndt_calls,
        (monotonic_now_ns() - failed.start_ns) * 1e-6,
        failed.had_committed_pose ? "true" : "false");
  }
  size_t request_calls_locked(const ActiveRequest &request) const {
    return request.ndt_call_counter ? request.ndt_call_counter->load() : request.ndt_calls;
  }
  const char *request_budget_failure_locked(const ActiveRequest &request, int64_t current) const {
    if (current >= request.deadline_ns) return "request_timeout";
    if ((!request.click_map_odom || request.attempts == 0) && current >= request.data_deadline_ns)
      return "data_wait_timeout";
    if (!request.in_flight && request.attempts >= static_cast<size_t>(max_frame_attempts_))
      return "frame_attempt_budget_exhausted";
    if (!request.in_flight && request_calls_locked(request) >= static_cast<size_t>(max_ndt_calls_))
      return "ndt_call_budget_exhausted";
    return nullptr;
  }
  // Called with state_mutex_ held. Keep the original click time across retries.
  void advance_mapping_click() {
    if (!mapping_click_) return;
    const auto &click = *mapping_click_;
    if (monotonic_now_ns() >= click.deadline) {
      RCLCPP_WARN(get_logger(), "[RELOCALIZATION_FAILED] request_id=%zu mode=mapping_prior_map "
          "reason=data_wait_timeout waiting_for=%s", click.id, click.waiting);
      mapping_click_.reset();
      publish_status("localization_failed");
      return;
    }
    if (!ensure_sensor_transforms()) {
      mapping_click_->waiting = "static_sensor_tf";
      return;
    }
    const auto odom_base = odom_base_at(click.stamp, base_from_imu_);
    if (!odom_base) {
      mapping_click_->waiting = "click_odom_not_bracketed";
      return;
    }
    candidate_map_to_odom_ = click.base * odom_base->inverse();
    initialpose_clicked_base_ = click.base;
    search_pending_ = true;
    RCLCPP_INFO(get_logger(), "[RELOCALIZATION_CLICK_READY] request_id=%zu mode=mapping_prior_map",
        click.id);
    mapping_click_.reset();
  }
  void watch_relocalization() {
    if (mode_ == "mapping") {
      std::unique_lock<std::mutex> lock(state_mutex_, std::try_to_lock);
      if (lock.owns_lock()) advance_mapping_click();
      return;
    }
    std::lock_guard<std::mutex> request_lock(request_mutex_);
    if (!active_request_) return;
    const int64_t current = monotonic_now_ns();
    if (const char *failure = request_budget_failure_locked(*active_request_, current)) {
      fail_active_request_locked(failure);
      return;
    }
    if (current - request_last_wait_log_ns_ >= 5000000000LL) {
      request_last_wait_log_ns_ = current;
      const auto &waiting = *active_request_;
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_%s] request_id=%zu attempts=%zu "
          "ndt_calls=%zu click_odom_ready=%s total_ms=%.3f",
          waiting.in_flight ? "COMPUTING" : "WAITING_DATA", waiting.id, waiting.attempts,
          request_calls_locked(waiting), waiting.click_map_odom ? "true" : "false",
          (current - waiting.start_ns) * 1e-6);
    }
  }
  void cancel_active_request(const char *reason) {
    std::lock_guard<std::mutex> request_lock(request_mutex_);
    if (!active_request_) return;
    const ActiveRequest cancelled = *active_request_;
    active_request_.reset();
    relocation_generation_.fetch_add(1);
    relocation_blocked_ = true;
    revoke_localization_correction();
    RCLCPP_INFO(get_logger(), "[RELOCALIZATION_CANCELLED] request_id=%zu reason=%s attempts=%zu "
        "ndt_calls=%zu total_ms=%.3f",
        cancelled.id, reason, cancelled.attempts, request_calls_locked(cancelled),
        (monotonic_now_ns() - cancelled.start_ns) * 1e-6);
  }
  void process_localization_pair(WorkItem item) {
    static thread_local nav_stage_probe::Window probe_window;
    nav_stage_probe::Trace probe(probe_window,get_logger(),"LIO_BACKEND_FRAME_PERF",100.);
    probe.arm(item.stamp);
    Timer frame{stats_, "online.frame"};
    if (worker_stopping_.load() || item.map_generation != map_generation_.load() ||
        item.request_generation != relocation_generation_.load()) return;
    if (item.cloud.header.frame_id != imu_frame_ || item.odom.child_frame_id != imu_frame_ ||
        item.odom.header.frame_id != odom_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Rejecting paired localization data with unexpected frames cloud=%s odom=%s/%s",
          item.cloud.header.frame_id.c_str(), item.odom.header.frame_id.c_str(),
          item.odom.child_frame_id.c_str());
      return;
    }

    // Check again after queueing, before allocating and converting the cloud.
    // The locked check below still guards freshness and monotonicity at use.
    if (!localization_stamp_fresh(item.stamp)) {
      NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "[MATCH_INPUT_DROPPED] reason=stale_before_conversion stamp=%lld",
          static_cast<long long>(item.stamp));
      return;
    }
    probe.mark("input_checks");
    Cloud::Ptr raw_source = std::make_shared<Cloud>();
    try { pcl::fromROSMsg(item.cloud, *raw_source); }
    catch (const std::exception &error) {
      RCLCPP_WARN(get_logger(), "[RELOCALIZATION_CANDIDATE_REJECTED] reason=cloud_conversion error=%s",
          error.what());
      return;
    }
    if (raw_source->size() < 30) return;
    probe.mark("cloud_convert");

    MatchInput input;
    input.sensor_stamp_ns = item.stamp;
    input.paired_odometry = item.odom;
    input.source_cloud = std::move(raw_source);
    input.map_generation = item.map_generation;
    input.solver_config = solver_config();
    input.quality_config = quality_limits_;
    {
      std::unique_lock<std::mutex> request_lock(request_mutex_);
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      if (item.map_generation != map_generation_.load() ||
          item.request_generation != relocation_generation_.load() || worker_stopping_.load()) return;
      if (!localization_stamp_fresh(item.stamp) ||
          (last_localization_pair_stamp_ && item.stamp <= *last_localization_pair_stamp_)) {
        NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "[MATCH_INPUT_DROPPED] reason=stale_or_nonmonotonic_pair stamp=%lld",
            static_cast<long long>(item.stamp));
        return;
      }
      if (!target_) {
        if (!relocation_blocked_) publish_status("waiting_map");
        return;
      }
      if (!ensure_sensor_transforms()) return;
      // In localization mode the loaded registration map is immutable.
      input.target_map = std::shared_ptr<const Cloud>(target_);
      input.sensor_extrinsics = base_from_imu_;
      input.committed_correction_snapshot = map_to_odom_;
      input.correction_generation = correction_generation_;
      input.request_generation = item.request_generation;
      last_localization_pair_stamp_ = item.stamp;
      last_paired_stamp_ = item.odom.header.stamp;
      const Pose odom_imu = pose_from_msg(item.odom.pose.pose);
      const Pose odom_base = odom_imu * input.sensor_extrinsics.inverse();
      latest_raw_ = odom_imu;
      latest_raw_stamp_ = item.odom.header.stamp;

      if (active_request_) {
        auto &request = *active_request_;
        if (request.map_generation != item.map_generation) return;
        if (const char *failure = request_budget_failure_locked(request, monotonic_now_ns())) {
          fail_active_request_locked(failure);
          return;
        }
        if (!request.click_map_odom || item.stamp < request.click_reference_stamp_ns || request.in_flight) {
          return;
        }
        input.request_id = request.id;
        input.request_generation = request.generation;
        input.request_deadline_ns = request.deadline_ns;
        input.attempt_id = ++request.attempts;
        request.in_flight = true;
        if (request.first_attempt_ns == 0) request.first_attempt_ns = monotonic_now_ns();
        input.relocalization_request = true;
        input.ndt_call_counter = request.ndt_call_counter;
        input.candidate_prior = *request.click_map_odom * odom_imu;
        input.candidate_base_prior = *request.click_map_odom * odom_base;
        const size_t started_calls = request_calls_locked(request);
        input.remaining_ndt_calls = started_calls >= static_cast<size_t>(max_ndt_calls_)
            ? 0 : static_cast<size_t>(max_ndt_calls_) - started_calls;
        input.allow_full_search = request.full_search_runs < static_cast<size_t>(max_full_search_runs_);
      } else if (relocation_blocked_) {
        // Preserve the last verified relation internally; stop refreshing TF
        // and do not resume tracking until a new valid relocation commits.
        return;
      } else if (input.committed_correction_snapshot) {
        input.candidate_prior = *input.committed_correction_snapshot * odom_imu;
        input.candidate_base_prior = *input.committed_correction_snapshot * odom_base;
      } else {
        publish_status("waiting_initialpose");
        return;
      }
      // Matching only computes/commits the correction. Valid odometry callbacks
      // independently publish the last committed relation within its age budget.
    }

    probe.mark("state_snapshot_including_locks");
    CancellationToken token;
    token.request_generation = &relocation_generation_;
    token.expected_request_generation = input.request_generation;
    token.map_generation = &map_generation_;
    token.expected_map_generation = input.map_generation;
    token.stopping = &worker_stopping_;
    token.deadline_ns = input.request_deadline_ns;
    if (input.relocalization_request) {
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_DIRECT_STARTED] request_id=%zu attempt_id=%zu "
          "source_points=%zu sensor_stamp_ns=%lld",
          input.request_id, input.attempt_id, input.source_cloud->size(),
          static_cast<long long>(input.sensor_stamp_ns));
    }
    probe.mark("match_setup");
    MatchResult result;
    try {
      result = compute_match(input, matcher_context_, token);
    } catch (const std::exception &error) {
      result.request_id = input.request_id;
      result.request_generation = input.request_generation;
      result.map_generation = input.map_generation;
      result.correction_generation = input.correction_generation;
      result.attempt_id = input.attempt_id;
      result.sensor_stamp_ns = input.sensor_stamp_ns;
      result.relocalization_request = input.relocalization_request;
      result.reason = std::string("match_exception:") + error.what();
      RCLCPP_ERROR(get_logger(), "[MATCH_WORKER_EXCEPTION] request_id=%zu attempt_id=%zu %s",
          input.request_id, input.attempt_id, error.what());
    } catch (...) {
      result.request_id = input.request_id;
      result.request_generation = input.request_generation;
      result.map_generation = input.map_generation;
      result.correction_generation = input.correction_generation;
      result.attempt_id = input.attempt_id;
      result.sensor_stamp_ns = input.sensor_stamp_ns;
      result.relocalization_request = input.relocalization_request;
      result.reason = "match_exception:unknown";
      RCLCPP_ERROR(get_logger(), "[MATCH_WORKER_EXCEPTION] request_id=%zu attempt_id=%zu unknown exception",
          input.request_id, input.attempt_id);
    }
    probe.mark("compute_match_inclusive");
    frame.work = result.ndt_calls;
    stats_.record("relocalization.quality", result.quality_ms, input.source_cloud->size(),
                  result.quality.inlier_points);
    if (result.cancelled || token.cancelled()) return;
    LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_MATCH_RESULT] request_id=%zu attempt_id=%zu "
        "stage=%s calls=%zu iterations=%d confidence=%s fitness=%.6f overlap=%.4f "
        "accepted=%s reason=%s ndt_ms=%.3f quality_ms=%.3f",
        result.request_id, result.attempt_id, result.stage.c_str(), result.ndt_calls,
        result.iterations, confidence_name(result.quality.confidence), result.fitness,
        result.quality.overlap_ratio, result.accepted ? "true" : "false",
        result.reason.c_str(), result.ndt_ms, result.quality_ms);
    probe.mark("match_result_diagnostics");
    (void)try_commit_match(input, result);
    probe.mark("commit_including_publish");
    probe.complete();
  }
  bool try_commit_match(const MatchInput &input, const MatchResult &result) {
    // Global order when both are needed: request_mutex_ -> state_mutex_.
    std::unique_lock<std::mutex> request_lock(request_mutex_);
    if (input.map_generation != map_generation_.load() ||
        input.request_generation != relocation_generation_.load() || worker_stopping_.load()) return false;
    if (result.request_id != input.request_id || result.request_generation != input.request_generation ||
        result.map_generation != input.map_generation || result.correction_generation != input.correction_generation ||
        result.attempt_id != input.attempt_id || result.sensor_stamp_ns != input.sensor_stamp_ns ||
        result.relocalization_request != input.relocalization_request) {
      if (input.relocalization_request && active_request_ && active_request_->id == input.request_id)
        fail_active_request_locked("result_identity_mismatch");
      return false;
    }
    if (input.relocalization_request) {
      if (!active_request_ || active_request_->id != input.request_id ||
          active_request_->generation != input.request_generation ||
          active_request_->map_generation != input.map_generation ||
          active_request_->attempts != input.attempt_id || !active_request_->in_flight) return false;
      if (monotonic_now_ns() >= active_request_->deadline_ns) {
        fail_active_request_locked("request_timeout");
        return false;
      }
      active_request_->in_flight = false;
      active_request_->ndt_calls = request_calls_locked(*active_request_);
      active_request_->ndt_ms += result.ndt_ms;
      active_request_->quality_ms += result.quality_ms;
      if (result.full_search_ran) ++active_request_->full_search_runs;
    } else if (active_request_ || relocation_blocked_) {
      return false;
    }

    std::lock_guard<std::mutex> state_lock(state_mutex_);
    const int64_t commit_now = monotonic_now_ns();
    if (input.map_generation != map_generation_.load() ||
        input.correction_generation != correction_generation_ || !target_) return false;
    if (input.relocalization_request && commit_now >= input.request_deadline_ns) {
      fail_active_request_locked("request_timeout");
      return false;
    }
    const char *reject = nullptr;
    if (result.cancelled || result.ambiguous || !result.accepted) reject = result.reason.c_str();
    else if (!result.matched_map_imu || !valid_rigid_pose(*result.matched_map_imu)) reject = "invalid_matched_pose";
    else if (!std::isfinite(result.fitness) ||
        !quality_passes(result.quality, input.quality_config))
      reject = "commit_quality_gate";
    else if (!correction_timing_.can_commit(input.sensor_stamp_ns))
      reject = "nonmonotonic_commit_stamp";
    else if (!input.relocalization_request && !localization_stamp_fresh(input.sensor_stamp_ns))
      reject = "tracking_result_stale";

    std::optional<Pose> correction;
    Eigen::Matrix<double, 6, 6> covariance;
    Eigen::Vector3d anchor;
    if (!reject) {
      const Pose paired_odom_imu = pose_from_msg(input.paired_odometry.pose.pose);
      Pose matched = *result.matched_map_imu;
      const auto &quality = result.quality;
      const auto &limits = input.quality_config;
      anchor = paired_odom_imu.translation();
      covariance = ndt_anchor_covariance(
          quality.geometry_basis, quality.geometry_eigenvalues,
          limits.geometry_rotation_scale_m, limits.high_geometry_eigenvalue_ratio,
          quality.robust_rmse, quality.support_ratio);
      if (!covariance.allFinite() || covariance.diagonal().minCoeff() <= 0.0)
        reject = "invalid_ndt_covariance";
      if (quality.geometry_condition < limits.high_geometry_eigenvalue_ratio) {
        if (input.relocalization_request || !map_to_odom_) {
          // An initial absolute pose cannot safely borrow unobservable axes
          // from a GPS/click guess. Require fully observable initial geometry.
          reject = "initial_geometry_weak";
        } else {
          matched = attenuate_geometry_correction(
              *map_to_odom_ * paired_odom_imu, matched,
              quality.geometry_basis, quality.geometry_eigenvalues,
              limits.geometry_rotation_scale_m, limits.high_geometry_eigenvalue_ratio);
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
              "[NDT_GEOMETRY_DOWNWEIGHT] ratio=%.6g full_weight_ratio=%.6g",
              quality.geometry_condition, limits.high_geometry_eigenvalue_ratio);
        }
      }
      correction = matched * paired_odom_imu.inverse();
      if (!valid_rigid_pose(*correction)) reject = "invalid_correction";
    }
    if (reject) {
      // Failure must never change map_to_odom_, correction generation, or
      // accepted observation time. Odometry can continue from the last commit;
      // the correction age is diagnostic unless a finite limit is configured.
      if (input.relocalization_request) {
        RCLCPP_WARN(get_logger(), "[RELOCALIZATION_%s] request_id=%zu attempt_id=%zu reason=%s ndt_calls=%zu",
            result.ambiguous ? "AMBIGUOUS" : "RETRY", input.request_id, input.attempt_id, reject,
            result.ndt_calls);
        if (result.ambiguous) {
          // A later restricted search could hide the alternative hypothesis;
          // without independent disambiguation, require a new user prior.
          fail_active_request_locked("ambiguous_candidates");
        } else if (const char *failure = request_budget_failure_locked(*active_request_, monotonic_now_ns())) {
          fail_active_request_locked(failure);
        }
      } else {
        publish_status("localization_rejected");
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "[LOCALIZATION_TRACK_REJECTED] reason=%s committed_pose_preserved=true", reject);
      }
      return false;
    }

    // Common mandatory gate for TRACK and relocalization. No failed result
    // has a value here, and request/map/correction generations are still locked.
    const int64_t commit_started = monotonic_now_ns();
    if (input.relocalization_request && commit_started >= input.request_deadline_ns) {
      fail_active_request_locked("request_timeout");
      return false;
    }
    map_to_odom_ = *correction;
    ++correction_generation_;
    candidate_map_to_odom_.reset();
    initialpose_clicked_base_.reset();
    correction_timing_.commit(input.sensor_stamp_ns, now().nanoseconds());
    if (input.relocalization_request) relocation_blocked_ = false;
    publish_status("localization_committed");
    if (input.relocalization_request) {
      const ActiveRequest completed = *active_request_;
      active_request_.reset();
      relocation_generation_.fetch_add(1);
      const double total_ms = (monotonic_now_ns() - completed.start_ns) * 1e-6;
      const double commit_ms = (monotonic_now_ns() - commit_started) * 1e-6;
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_COMMITTED] request_id=%zu stage=%s map_to_odom_committed=true",
          completed.id, result.stage.c_str());
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_COMPLETED] request_id=%zu winning_stage=%s "
          "attempts=%zu ndt_calls=%zu total_ms=%.3f ndt_total_ms=%.3f quality_total_ms=%.3f "
          "data_wait_ms=%.3f commit_ms=%.3f final_fitness=%.9g final_overlap_ratio=%.6f "
          "final_inlier_rmse=%.6f final_full_rmse=%.6f final_robust_rmse=%.6f final_robust_mse=%.6f final_support_ratio=%.6f "
          "final_voxel_support_ratio=%.6f final_geometry_ratio=%.6g "
          "final_confidence=%s map_to_odom_committed=true",
          completed.id, result.stage.c_str(), completed.attempts,
          completed.ndt_call_counter ? completed.ndt_call_counter->load() : completed.ndt_calls,
          total_ms, completed.ndt_ms, completed.quality_ms,
          completed.first_attempt_ns > 0
              ? std::max(0.0, (completed.first_attempt_ns - completed.start_ns) * 1e-6) : total_ms,
          commit_ms, result.fitness,
          result.quality.overlap_ratio, result.quality.inlier_rmse, result.quality.full_rmse,
          result.quality.robust_rmse, result.quality.robust_mse,
          result.quality.support_ratio, result.quality.voxel_support_ratio,
          result.quality.geometry_condition, confidence_name(result.quality.confidence));
      LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_COMMIT_TIMING] request_id=%zu commit_ms=%.3f",
          completed.id, commit_ms);
    }
    publish_committed_localization_correction(anchor, covariance);
    return true;
  }
  void process_pair(WorkItem item) {
    if (mode_ == "localization") {
      process_localization_pair(std::move(item));
      return;
    }
    process_legacy_pair(std::move(item));
  }
  void process_legacy_pair(WorkItem item) {
    const int64_t key = item.stamp;
    auto odom = std::move(item.odom);
    auto cloud_msg = std::move(item.cloud);
    Timer frame{stats_, "online.frame"};
    if (stats_.enabled) stats_.record("online.stamp_age_at_pair", (now().nanoseconds() - key) * 1e-6);
    if (item.request_generation != relocation_generation_.load()) return;
    if (incremental_mapper_ && (!localization_stamp_fresh(key) || mapping_saving_.load())) return;
    std::unique_lock<std::mutex> lock(state_mutex_);
    if (item.map_generation != map_generation_.load() ||
        item.request_generation != relocation_generation_.load() || mapping_click_) return;
    LIO_DETAIL(debug_stream_.get(), get_logger(), "Consuming synchronized odometry/cloud at stamp=%lld",
        static_cast<long long>(key));
    if (incremental_mapper_ && (odom.header.frame_id != odom_frame_ ||
        key <= last_incremental_pair_stamp_ || mapping_saving_.load())) return;
    if (incremental_mapper_) {
      const auto tick=monotonic_now_ns();
      if(map_to_odom_&&!candidate_map_to_odom_&&!search_pending_&&
         tick-incremental_last_ndt_start_ns_<int64_t(incremental_ndt_period_s_*1e9))return;
      incremental_last_ndt_start_ns_=tick;
      last_incremental_pair_stamp_=key;
    }
    if (cloud_msg.header.frame_id != imu_frame_ || odom.child_frame_id != imu_frame_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cloud/odom body frames differ: %s/%s", cloud_msg.header.frame_id.c_str(), odom.child_frame_id.c_str());
      return;
    }
    try {
      if (!ensure_sensor_transforms()) return;
      Pose raw = pose_from_msg(odom.pose.pose);
      last_paired_stamp_ = odom.header.stamp;
      if (diagnostics_enabled()) {
        const Pose map_pose = map_to_odom_ ? *map_to_odom_ * raw : raw;
        std::ostringstream event;
        event << std::setprecision(12)
              << "{\"event\":\"backend_frame\",\"sensor_stamp_ns\":" << key
              << ",\"odom_stamp_ns\":" << stamp_ns(odom.header.stamp)
              << ",\"cloud_stamp_ns\":" << stamp_ns(cloud_msg.header.stamp)
              << ",\"odom_frame\":\"" << json_escape(odom.header.frame_id) << "\""
              << ",\"cloud_frame\":\"" << json_escape(cloud_msg.header.frame_id) << "\""
              << ",\"raw_odom_pose_xyz_qxyzw\":" << pose_json(raw)
              << ",\"map_pose_before_graph_optimization_xyz_qxyzw\":" << pose_json(map_pose)
              << ",\"map_to_odom_pose_xyz_qxyzw\":"
              << (map_to_odom_ ? pose_json(*map_to_odom_) : "null")
              << ",\"keyframe_count\":" << keyframes_.size() << '}';
        publish_diagnostic(event.str());
      }
      if (mode_ == "mapping" && map_path_.empty() && !target_ && !map_to_odom_) {
        initialize_new_map_origin(raw, odom.header.stamp);
      }
      if ((target_ || incremental_mapper_) && !map_to_odom_ && !candidate_map_to_odom_) {
        publish_status("waiting_initialpose");
        return;
      }
      // map -> odom is a global correction relation. Republish the last
      // accepted relation at every paired sensor sample time so consumers
      // retain exact-time TF coverage while NDT is skipped or rejects a scan.
      if (map_to_odom_) publish_map_to_odom(*map_to_odom_, odom.header.stamp);
      const auto prep_start = trace_.id ? monotonic_now_ns() : 0;
      auto body = std::make_shared<Cloud>(); pcl::fromROSMsg(cloud_msg, *body);
      if (body->size() < 30) {
        if (trace_.id) trace_.reason = "raw_cloud_too_small";
        return;
      }
      const auto input = body;
      // Share an identical filter result only within this scan. Never filter a coarser branch.
      if (target_ || incremental_mapper_ || registration_source_voxel_size_ == keyframe_voxel_size_) {
        Timer filter{stats_, "online.input_filter", input->size()};
        body = downsample(input, float(registration_source_voxel_size_));
        filter.out = body->size();
      }
      std::optional<Pose> map_match;
      bool incremental_correction_jump=false;
      search_pending_result_.reset();
      if (target_ || incremental_mapper_) {
        if (!incremental_mapper_) apply_mapping_registration(raw);
        const Pose active_correction = candidate_map_to_odom_ ? *candidate_map_to_odom_ : *map_to_odom_;
        Pose prior = active_correction * raw;
        const Pose odom_base = raw * base_from_imu_.inverse();
        const Pose center_map_base = active_correction * odom_base;
        const auto click_center_snapshot = initialpose_clicked_base_;
        const Cloud::ConstPtr registration_map_snapshot = registration_map_;
        const uint64_t correction_generation_snapshot = correction_generation_;
        const uint64_t request_generation_snapshot = relocation_generation_.load();
        if (candidate_map_to_odom_ && initialpose_clicked_base_)
          initialpose_clicked_base_ = center_map_base;
        const auto crop_start = trace_.id ? monotonic_now_ns() : 0;
        if (trace_.id) {
          auto &t = trace_;
          t.wait += (prep_start - t.idle) * 1e-6;
          t.idle = 0;
          ++t.attempt;
          t.stamp = key;
          t.frame_prep = (crop_start - prep_start) * 1e-6;
          t.prep += t.frame_prep;
          t.grid = t.ms = 0;
          t.iterations = 0;
          t.score = std::numeric_limits<double>::quiet_NaN();
          t.converged = false;
          t.reason = "insufficient_points";
        }
        const bool perform_search = search_pending_;
        const auto incremental_source = incremental_map::target_source(
            map_to_odom_.has_value(), candidate_map_to_odom_.has_value(), perform_search);
        if (perform_search) search_pending_ = false;
        std::optional<Pose> pending_candidate_correction;
        lock.unlock();
        Timer crop_time{stats_, "online.crop", registration_map_snapshot ? registration_map_snapshot->size() : 0};
        if (incremental_mapper_) {
          // Initial/re-requested localization is anchored to the immutable PCD.
          // Ordinary tracking matches only previously committed WorkingMap
          // geometry. Crop before align and before this scan can write anything.
          const Eigen::Vector3d center = center_map_base.translation();
          const double margin = 2.0;
          const bool moved = !incremental_crop_center_ ||
              (center - *incremental_crop_center_).cwiseAbs().maxCoeff() > margin;
          const auto revision = incremental_mapper_->revision();
          const auto refresh_ns = static_cast<int64_t>(incremental_target_refresh_period_s_*1e9);
          if (!online_target_.cloud || incremental_target_state_.needs_refresh(
                  incremental_source, revision, request_generation_snapshot, moved,
                  monotonic_now_ns(), refresh_ns)) {
            const double radius = localization_radius_ + search_xy_ + margin;
            const auto snapshot = incremental_mapper_->crop(
                {center.x()-radius,center.y()-radius,center.z()-radius},
                {center.x()+radius,center.y()+radius,center.z()+radius}, incremental_source);
            const auto &points = snapshot.points;
            auto local = std::make_shared<Cloud>();
            local->reserve(points.size());
            for (const auto &p : points) {
              pcl::PointXYZI point; point.x=p.x; point.y=p.y; point.z=p.z; point.intensity=p.intensity;
              local->push_back(point);
            }
            online_target_ = {{}, downsample(local, float(registration_target_voxel_size_)), nullptr};
            incremental_crop_center_ = center;
            incremental_target_state_ = {incremental_source, snapshot.revision,
                request_generation_snapshot, monotonic_now_ns(), true};
            LIO_DETAIL(debug_stream_.get(), get_logger(),
                "[INCREMENTAL_NDT_TARGET] source=%s revision=%llu points=%zu",
                incremental_source == incremental_map::TargetSource::Prior ? "prior" : "working",
                static_cast<unsigned long long>(snapshot.revision), online_target_.cloud->size());
          }
        } else {
          pcl::CropBox<pcl::PointXYZI> crop;
          crop.setInputCloud(registration_map_snapshot);
          const auto center = center_map_base.translation().cast<float>();
          const float radius = float(localization_radius_);
          crop.setMin(Eigen::Vector4f(center.x()-radius,center.y()-radius,center.z()-radius,1));
          crop.setMax(Eigen::Vector4f(center.x()+radius,center.y()+radius,center.z()+radius,1));
          pcl::Indices indices;
          crop.filter(indices);
          if (!online_target_.cloud || indices != online_target_.indices) {
            auto local = std::make_shared<Cloud>();
            pcl::copyPointCloud(*registration_map_snapshot, indices, *local);
            online_target_ = {std::move(indices), std::move(local), nullptr};
          }
        }
        const auto &local_map = online_target_.cloud;
        crop_time.out = local_map->size();
        crop_time.finish();
        if (trace_.id) {
          trace_.frame_target = since_ms(crop_start);
          trace_.target += trace_.frame_target;
          LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_CROP_READY] request_id=%zu attempt_id=%zu "
              "sensor_stamp_ns=%lld source_points=%zu target_points=%zu cached=%d",
              trace_.id, trace_.attempt, static_cast<long long>(key), body->size(),
              local_map->size(), bool(online_target_.matcher));
        }
        NdtDiagnostics match_diagnostics;
        MatchQuality tracked_quality;
        if (perform_search) {
          RCLCPP_INFO(get_logger(), "[RELOCALIZATION_DIRECT_STARTED] request_id=%zu attempt_id=%zu",
              trace_.id, trace_.attempt);
          MatchQuality direct_quality;
          NdtDiagnostics direct_diagnostics;
          auto direct = align(body, online_target_, prior, base_from_imu_,
                              diagnostics_enabled() ? &direct_diagnostics : nullptr,
                              &direct_quality);
          RCLCPP_INFO(get_logger(), "[RELOCALIZATION_DIRECT_FINISHED] request_id=%zu confidence=%s fitness=%.6f full_rmse=%.6f inlier_rmse=%.6f overlap=%.3f iterations=%d solver_converged=%s",
              trace_.id, confidence_name(direct_quality.confidence), direct_quality.fitness,
              direct_quality.full_rmse, direct_quality.inlier_rmse, direct_quality.overlap_ratio,
              trace_.iterations, direct ? "true" : "false");
          if (direct && direct_quality.confidence == MatchConfidence::HIGH) {
            map_match = direct;
            NdtResult direct_result;
            direct_result.pose = *direct;
            direct_result.fitness = direct_quality.fitness;
            direct_result.quality = direct_quality;
            direct_result.iterations = trace_.iterations;
            direct_result.converged = true;
            search_pending_result_ = direct_result;
          } else {
            auto local = search_initial_pose(body, local_map, center_map_base,
                base_from_imu_, local_search_xy_, local_search_step_,
              local_search_yaw_deg_, local_search_yaw_step_deg_, true, click_center_snapshot);
            auto improved = local;
            const char *winning_stage = "LOCAL";
            if (!improved || improved->quality.confidence != MatchConfidence::HIGH) {
              RCLCPP_INFO(get_logger(), "[RELOCALIZATION_FULL_SEARCH_STARTED] request_id=%zu",
                  trace_.id);
              auto full = search_initial_pose(body, local_map, center_map_base,
                  base_from_imu_, search_xy_, search_step_, search_yaw_deg_,
                  search_yaw_step_deg_, true, click_center_snapshot);
              if (full && (!improved ||
                  static_cast<int>(full->quality.confidence) > static_cast<int>(improved->quality.confidence) ||
                  (full->quality.confidence == improved->quality.confidence &&
                   full->fitness < improved->fitness))) {
                improved = full;
                winning_stage = "FULL";
              }
            }
            if (improved && improved->quality.confidence >= MatchConfidence::ACCEPTABLE) {
              pending_candidate_correction = improved->pose * raw.inverse();
              search_pending_result_ = improved;
              map_match = improved->pose;
              RCLCPP_INFO(get_logger(),
                  "[RELOCALIZATION_CANDIDATE_ACCEPTED] request_id=%zu stage=%s confidence=%s fitness=%.6f",
                  trace_.id, winning_stage, confidence_name(improved->quality.confidence),
                  improved->fitness);
            } else {
              RCLCPP_WARN(get_logger(), "[RELOCALIZATION_CANDIDATE_REJECTED] request_id=%zu reason=no_acceptable_candidate",
                  trace_.id);
            }
          }
        } else {
          map_match = align(body, online_target_, prior, base_from_imu_,
                            diagnostics_enabled() ? &match_diagnostics : nullptr, &tracked_quality);
        }
        lock.lock();
        if (item.map_generation != map_generation_.load() ||
            request_generation_snapshot != relocation_generation_.load() ||
            correction_generation_snapshot != correction_generation_) return;
        if (incremental_mapper_) incremental_reported_target_ = incremental_target_state_;
        if (pending_candidate_correction)
          candidate_map_to_odom_ = *pending_candidate_correction;
        MatchQuality selected_quality = tracked_quality;
        if (search_pending_result_) {
          selected_quality = search_pending_result_->quality;
          search_pending_result_.reset();
        }
        if (diagnostics_enabled()) {
          publish_ndt_diagnostic("localization_scan", match_diagnostics,
                                 stamp_ns(odom.header.stamp));
        }
        if (incremental_mapper_ && (mapping_saving_.load() || !localization_stamp_fresh(key))) {
          if (!mapping_saving_.load()) {
            incremental_mapper_->reset_evidence();
            incremental_write_state_ = "paused_no_fresh_scan";
          }
          return;
        }
        if (map_match && incremental_mapper_ &&
            (!selected_quality.geometry_available ||
             selected_quality.geometry_condition < quality_limits_.high_geometry_eigenvalue_ratio)) {
          map_match.reset();
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
              "[INCREMENTAL_GEOMETRY_REJECTED] ratio=%.6g", selected_quality.geometry_condition);
        }
        if (!map_match) {
          if (incremental_mapper_) {
            // Do not insert unvalidated geometry (it would become a future
            // matching target), or fall back to clearing from odometry alone.
            incremental_mapper_->reset_evidence();
            incremental_write_state_ = "paused_match_rejected";
          }
          if (map_to_odom_) publish_map_to_odom(*map_to_odom_, odom.header.stamp);
          publish_status("localization_rejected");
          finish_attempt(trace_.reason, body->size(), local_map->size());
          return;
        }
        const Pose matched_base = *map_match * base_from_imu_.inverse();
        if (initialpose_clicked_base_ && !within_initialpose_range(matched_base)) {
          if (incremental_mapper_) {
            incremental_mapper_->reset_evidence();
            incremental_write_state_ = "paused_initialpose_range";
          }
          if (map_to_odom_) publish_map_to_odom(*map_to_odom_, odom.header.stamp);
          publish_status("localization_rejected_initialpose_range");
          finish_attempt("initialpose_range", body->size(), local_map->size());
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
              "rejecting NDT result outside initialpose total range (xy %.2f m, yaw %.1f deg)",
              search_xy_, search_yaw_deg_);
          return;
        }
        if (item.request_generation != relocation_generation_.load() ||
            item.map_generation != map_generation_) {
          if (trace_.id) cancel_trace("stale_worker_result");
          return;
        }
        const auto commit_start = trace_.id ? monotonic_now_ns() : 0;
        ++correction_generation_;
        const Pose new_correction=*map_match*raw.inverse();
        if (incremental_mapper_ && map_to_odom_) {
          const Pose change=(*map_to_odom_*raw).inverse()*(*map_match);
          incremental_correction_jump=change.translation().norm()>2.*incremental_config_.leaf ||
              Eigen::AngleAxisd(change.rotation()).angle()>.10;
          if (incremental_correction_jump) {
            incremental_mapper_->reset_evidence();
            last_incremental_keyframe_.reset();
            incremental_mapper_->discard_tentative();
            incremental_risk_raw_.reset();incremental_anchor_stamp_=0;
            incremental_lio_state_="correction_jump";
            incremental_write_state_="paused_correction_jump";
            // Ordinary tracking must never move the global anchor by a large
            // single innovation. Explicit prior-map relocation may re-anchor.
            if(!candidate_map_to_odom_ && !initialpose_clicked_base_){
              publish_status("localization_rejected_correction_jump");
              finish_attempt("correction_jump",body->size(),local_map->size());
              return;
            }
          }
        }
        if(incremental_mapper_){
          incremental_map::LioUncertainty uncertainty;
          const bool trusted=incremental_lio_trusted(odom,key,false,&uncertainty);
          incremental_last_promotion_=incremental_lio_state_.rfind("bounded_",0)==0?"frozen_layer":"no_valid_anchor";
          if(!trusted)incremental_last_promotion_="lio_untrusted";
          if(!incremental_cache_fault_ && map_to_odom_ && !candidate_map_to_odom_ && !incremental_correction_jump && trusted &&
             incremental_risk_raw_ && key>incremental_anchor_stamp_){
            const auto risk=advance_incremental_risk(key,raw,uncertainty);
            if((risk==incremental_map::DriftResult::Accepted||risk==incremental_map::DriftResult::NonMonotonic)&&
                incremental_drift_.can_promote(incremental_drift_cfg_)){
              const Pose change=new_correction*map_to_odom_->inverse();
              try{
                const auto count=incremental_mapper_->promote(key,[&](incremental_map::Point p)
                    ->std::optional<incremental_map::Point>{
                  const Eigen::Vector3d old(p.x,p.y,p.z), corrected=change*old;
                  if(!corrected.allFinite()||(corrected-old).norm()>0.5*incremental_config_.leaf)return std::nullopt;
                  return incremental_map::Point{float(corrected.x()),float(corrected.y()),float(corrected.z()),p.intensity};
                },true); // retained, confirmed session geometry; same-cell and stamp gates still apply
                incremental_promoted_+=count;
                incremental_last_promotion_=count?"merged":"no_eligible_voxels";
              }catch(const std::exception &e){
                incremental_last_promotion_="cache_fault";
                incremental_cache_fault_=true;incremental_write_state_="cache_fault";
                RCLCPP_ERROR(get_logger(),"[INCREMENTAL_PROMOTION_FAULT] %s",e.what());
              }
            }else incremental_last_promotion_="drift_budget_rejected";
          }
          incremental_mapper_->discard_tentative();
          incremental_anchor_stamp_=trusted?key:0;
          if(trusted){
            incremental_risk_raw_=raw;
            incremental_drift_.reset(key,uncertainty);
          }else{
            incremental_risk_raw_.reset();
            incremental_drift_={};
          }
          incremental_lio_state_=trusted?"anchored":"untrusted";
        }
        map_to_odom_ = new_correction;
        candidate_map_to_odom_.reset();
        initialpose_clicked_base_.reset();
        publish_map_to_odom(*map_to_odom_, odom.header.stamp);
        publish_status("localization_committed");
        if (trace_.id) trace_.commit = since_ms(commit_start);
        finish_attempt(nullptr, body->size(), local_map->size());
      }
      if (incremental_mapper_) {
        if (!map_match || mapping_saving_.load() || incremental_cache_fault_ || incremental_correction_jump) return;
        if(!incremental_lio_trusted(odom,key,false)){
          incremental_mapper_->reset_evidence();
          incremental_write_state_="paused_lio_untrusted";return;
        }
        update_incremental_map(raw, *map_match, *input, key, body->size());
        return;
      }
      if (mode_ == "mapping") {
        ++keyframe_candidates_;
        std::string selection_reason = "first_keyframe";
        double selection_distance_m = 0.0;
        double selection_angle_rad = 0.0;
        if (!keyframes_.empty()) {
          Pose d = keyframes_.back().raw.inverse() * raw;
          selection_distance_m = d.translation().norm();
          selection_angle_rad = Eigen::AngleAxisd(d.rotation()).angle();
          const bool distance_met = selection_distance_m >= keyframe_distance_;
          const bool angle_met = selection_angle_rad >= keyframe_angle_;
          if (!distance_met && !angle_met) {
            ++keyframe_candidates_rejected_;
            std::ostringstream event;
            event << std::setprecision(12)
                  << "{\"event\":\"keyframe_candidate\",\"sensor_stamp_ns\":" << key
                  << ",\"selected\":false,\"selection_reason\":\"below_distance_and_angle\""
                  << ",\"distance_from_previous_m\":" << selection_distance_m
                  << ",\"angle_from_previous_rad\":" << selection_angle_rad
                  << ",\"distance_threshold_m\":" << keyframe_distance_
                  << ",\"angle_threshold_rad\":" << keyframe_angle_
                  << ",\"raw_odom_pose_xyz_qxyzw\":" << pose_json(raw)
                  << ",\"keyframe_count_before\":" << keyframes_.size() << '}';
            publish_diagnostic(event.str());
            return;
          }
          if (distance_met && angle_met) selection_reason = "distance_and_angle_threshold";
          else if (distance_met) selection_reason = "distance_threshold";
          else selection_reason = "angle_threshold";
        }
        const Pose map_imu = map_to_odom_ ? *map_to_odom_ * raw : raw;
        Timer keyframe{stats_, "online.keyframe", input->size()};
        auto stored = keyframe_voxel_size_ == registration_source_voxel_size_
            ? body : downsample(input, float(keyframe_voxel_size_));
        auto ray_body = std::make_shared<Cloud>();
        std::unordered_set<VoxelKey, VoxelHash> ray_cells;
        ray_body->reserve(stored->size());
        for (const auto &point : *input) {
          if (!pcl::isFinite(point)) continue;
          if (ray_cells.insert(cell({point.x, point.y, point.z}, raycast_source_voxel_size_)).second)
            ray_body->push_back(point);
        }
        keyframes_.push_back({key, raw, map_match.value_or(map_imu), stored, map_match,
                              selection_reason, selection_distance_m, selection_angle_rad, ray_body});
        keyframe.out = stored->size();
        keyframe.finish();
        ++keyframes_selected_;
        {
          const auto &keyframe = keyframes_.back();
          std::ostringstream event;
          event << std::setprecision(12)
                << "{\"event\":\"keyframe_candidate\",\"keyframe_id\":"
                << keyframes_.size() - 1 << ",\"sensor_stamp_ns\":" << key
                << ",\"selected\":true,\"selection_reason\":\"" << selection_reason << "\""
                << ",\"distance_from_previous_m\":" << selection_distance_m
                << ",\"angle_from_previous_rad\":" << selection_angle_rad
                << ",\"distance_threshold_m\":" << keyframe_distance_
                << ",\"angle_threshold_rad\":" << keyframe_angle_
                << ",\"raw_odom_pose_xyz_qxyzw\":" << pose_json(keyframe.raw)
                << ",\"map_pose_before_graph_optimization_xyz_qxyzw\":"
                << pose_json(keyframe.optimized)
                << ",\"input_point_count\":" << keyframe.body->size()
                << ",\"keyframe_count_after\":" << keyframes_.size() << '}';
          publish_diagnostic(event.str());
        }
        if (registration_map_) {
          Cloud transformed;
          Timer update{stats_, "online.incremental", registration_map_->size()};
          auto incremental = incremental_map_voxel_size_ == keyframe_voxel_size_ ? stored :
              incremental_map_voxel_size_ == registration_source_voxel_size_ ? body :
              downsample(input, float(incremental_map_voxel_size_));
          online_target_ = {};
          pcl::transformPointCloud(*incremental, transformed, keyframes_.back().optimized.matrix().cast<float>());
          *registration_map_ += transformed;
          // Keep the incremental target bounded by occupied voxel density.
          if (keyframes_.size() % 10 == 0)
            registration_map_ = downsample(registration_map_, float(incremental_map_voxel_size_));
          update.out = registration_map_->size();
        }
      }
    } catch (const std::exception &e) {
      if (!lock.owns_lock()) lock.lock();
      if (incremental_mapper_) {
        incremental_mapper_->reset_evidence();
        incremental_mapper_->discard_tentative();
        incremental_risk_raw_.reset();incremental_anchor_stamp_=0;
        if (!incremental_cache_fault_) incremental_write_state_ = "paused_frame_exception";
      }
      if (trace_.id && !trace_.idle) finish_attempt("frame_exception", 0, 0);
      RCLCPP_WARN(get_logger(), "Frame rejected: %s", e.what());
    }
  }
  // Online localization only. Legacy align() keeps the raw fitness gate.
  static bool quality_passes(const MatchQuality &quality, const MatchQualityThresholds &limits) {
    return quality.confidence >= MatchConfidence::ACCEPTABLE &&
        quality.support_available && std::isfinite(quality.support_ratio) &&
        quality.support_ratio >= limits.min_ndt_support_ratio && quality.support_ratio <= 1.0 &&
        quality.geometry_available && std::isfinite(quality.geometry_condition) &&
        quality.geometry_condition >= limits.min_geometry_eigenvalue_ratio && quality.geometry_condition <= 1.0 &&
        quality.source_points >= limits.min_source_points && quality.source_points > 0 &&
        quality.matched_points == quality.source_points &&
        std::isfinite(quality.fitness) && quality.fitness >= 0.0 &&
        std::isfinite(quality.robust_mse) && quality.robust_mse >= 0.0 &&
        std::isfinite(quality.overlap_ratio) && quality.overlap_ratio >= limits.min_overlap_ratio &&
        quality.overlap_ratio <= 1.0 &&
        std::isfinite(quality.inlier_rmse) && quality.inlier_rmse >= 0.0 &&
        quality.inlier_rmse <= limits.max_inlier_rmse_m &&
        std::isfinite(quality.robust_rmse) && quality.robust_rmse >= 0.0 &&
        quality.robust_rmse <= limits.max_robust_rmse_m;
  }
  static const char *confidence_name(MatchConfidence confidence) {
    switch (confidence) {
      case MatchConfidence::INVALID: return "INVALID";
      case MatchConfidence::LOW: return "LOW";
      case MatchConfidence::ACCEPTABLE: return "ACCEPTABLE";
      case MatchConfidence::HIGH: return "HIGH";
    }
    return "INVALID";
  }
  bool within_initialpose_range(const Pose &map_base) const {
    return within_initialpose_range(map_base, initialpose_clicked_base_);
  }
  bool within_initialpose_range(const Pose &map_base,
                                const std::optional<Pose> &click_center) const {
    if (!click_center) return true;
    const Eigen::Vector3d delta = map_base.translation() - click_center->translation();
    const double xy = delta.head<2>().norm();
    const auto yaw_of = [](const Pose &pose) {
      return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
    };
    const double yaw_delta = std::atan2(
        std::sin(yaw_of(map_base) - yaw_of(*click_center)),
        std::cos(yaw_of(map_base) - yaw_of(*click_center)));
    return std::isfinite(xy) && xy <= search_xy_ &&
        std::abs(yaw_delta) <= search_yaw_deg_ * M_PI / 180.0;
  }
  using Ndt = QualityNdt<pcl::PointXYZI>;
  struct TargetCache {
    pcl::Indices indices;
    Cloud::ConstPtr cloud;
    std::unique_ptr<Ndt> matcher;
  };
  struct MatcherContext {
    uint64_t map_generation = 0;
    const Cloud *map_identity = nullptr;
    pcl::Indices crop_indices;
    TargetCache target;
    // Worker-owned index; invalidate on loaded map identity or generation.
    lio_backend::ExactCropIndex<pcl::Indices::value_type> crop_index;
    const Cloud *crop_index_map_identity = nullptr;
    uint64_t crop_index_generation = 0;
  };
  TargetCache online_target_;
  struct AlignmentReply {
    std::optional<Pose> pose;
    NdtDiagnostics diagnostics;
  };
  AlignmentReply align_on_worker(Cloud::ConstPtr source, Cloud::ConstPtr target,
                                 const Pose &guess, const Pose &base_from_imu,
                                 bool with_diagnostics) {
    if (std::this_thread::get_id() == worker_thread_.get_id()) {
      auto &cache = matcher_context_.target;
      if (cache.cloud.get() != target.get()) {
        cache = TargetCache{};
        cache.cloud = std::move(target);
        matcher_context_.map_identity = nullptr;
        matcher_context_.crop_indices.clear();
        matcher_context_.map_generation = 0;
      }
      AlignmentReply reply;
      reply.pose = align(source, cache, guess, base_from_imu,
                         with_diagnostics ? &reply.diagnostics : nullptr);
      return reply;
    }
    auto promise = std::make_shared<std::promise<AlignmentReply>>();
    auto future = promise->get_future();
    WorkerCommand command;
    command.task = [this, source = std::move(source), target = std::move(target),
                    guess, base_from_imu, with_diagnostics, promise]() mutable {
      try {
        auto &cache = matcher_context_.target;
        if (cache.cloud.get() != target.get()) {
          cache = TargetCache{};
          cache.cloud = std::move(target);
          matcher_context_.map_identity = nullptr;
          matcher_context_.crop_indices.clear();
          matcher_context_.map_generation = 0;
        }
        AlignmentReply reply;
        reply.pose = align(source, cache, guess, base_from_imu,
                           with_diagnostics ? &reply.diagnostics : nullptr);
        promise->set_value(std::move(reply));
      } catch (...) {
        promise->set_exception(std::current_exception());
      }
    };
    {
      std::lock_guard<std::mutex> lock(work_mutex_);
      if (worker_stopping_.load()) throw std::runtime_error("matcher worker is stopping");
      work_queue_.push_back(std::move(command));
    }
    work_cv_.notify_one();
    return future.get();
  }
  void reset_matcher_cache_on_worker(uint64_t generation) {
    WorkerCommand command;
    command.task = [this, generation] {
      if (map_generation_.load() != generation) return;
      matcher_context_ = MatcherContext{};
      online_target_ = TargetCache{};
    };
    {
      std::lock_guard<std::mutex> lock(work_mutex_);
      if (worker_stopping_.load()) return;
      work_queue_.push_back(std::move(command));
    }
    work_cv_.notify_one();
  }
  MatchResult compute_match(const MatchInput &input, MatcherContext &context,
                            const CancellationToken &token) {
    static thread_local nav_stage_probe::Window probe_window;
    nav_stage_probe::Trace probe(probe_window,get_logger(),"LIO_BACKEND_MATCH_PERF",100.);
    probe.arm(input.sensor_stamp_ns);
    MatchResult output;
    output.request_id = input.request_id;
    output.request_generation = input.request_generation;
    output.map_generation = input.map_generation;
    output.correction_generation = input.correction_generation;
    output.attempt_id = input.attempt_id;
    output.sensor_stamp_ns = input.sensor_stamp_ns;
    output.relocalization_request = input.relocalization_request;
    const auto computation_started = std::chrono::steady_clock::now();
    auto cancelled = [&] {
      if (!token.cancelled()) return false;
      output.cancelled = true;
      output.reason = "cancelled_or_deadline_expired";
      return true;
    };
    if (!input.source_cloud || !input.target_map || input.source_cloud->empty()) {
      output.reason = "missing_match_input";
      return output;
    }
    if (cancelled()) return output;

    probe.mark("input_checks");
    Cloud::ConstPtr source = input.source_cloud;
    if (input.solver_config.source_voxel_size_m > 0.0) {
      auto filtered = downsample(source, static_cast<float>(input.solver_config.source_voxel_size_m));
      source = std::move(filtered);
    }
    if (source->size() < 30 || input.target_map->size() < 100) {
      output.reason = "insufficient_points";
      return output;
    }
    probe.mark("source_filter");
    const Pose center_map_base = input.candidate_base_prior;
    if (!valid_rigid_pose(center_map_base) || !valid_rigid_pose(input.candidate_prior)) {
      output.reason = "invalid_prior";
      return output;
    }
    const Eigen::Vector3f center = center_map_base.translation().cast<float>();
    const float radius = static_cast<float>(input.solver_config.target_crop_radius_m);
    if (context.crop_index_map_identity != input.target_map.get() ||
        context.crop_index_generation != input.map_generation) {
      context.crop_index.reset(*input.target_map);
      context.crop_index_map_identity = input.target_map.get();
      context.crop_index_generation = input.map_generation;
    }
    probe.mark("crop_index");
    const Eigen::Vector4f crop_min(center.x() - radius, center.y() - radius,
                                  center.z() - radius, 1.0f);
    const Eigen::Vector4f crop_max(center.x() + radius, center.y() + radius,
                                  center.z() + radius, 1.0f);
    pcl::Indices crop_indices;
    if (!context.crop_index.query(*input.target_map, crop_min.x(), crop_max.x(),
          crop_min.y(), crop_max.y(), crop_min.z(), crop_max.z(), crop_indices)) {
      pcl::CropBox<pcl::PointXYZI> crop;
      crop.setInputCloud(input.target_map);
      crop.setMin(crop_min);
      crop.setMax(crop_max);
      crop.filter(crop_indices);
    }
    if (crop_indices.size() < 100) {
      output.reason = "target_crop_too_small";
      return output;
    }
    probe.mark("crop_query");
    if (context.map_generation != input.map_generation ||
        context.map_identity != input.target_map.get() ||
        context.crop_indices != crop_indices || !context.target.matcher) {
      context.target = {};
      context.target.indices = crop_indices;
      auto cropped_target = std::make_shared<Cloud>();
      pcl::copyPointCloud(*input.target_map, crop_indices, *cropped_target);
      context.target.cloud = std::move(cropped_target);
      auto ndt = std::make_unique<Ndt>();
      ndt->setResolution(input.solver_config.resolution);
      ndt->setStepSize(input.solver_config.step_size);
      ndt->setTransformationEpsilon(input.solver_config.translation_epsilon_m *
                                    input.solver_config.translation_epsilon_m);
      ndt->setTransformationRotationEpsilon(std::cos(
          input.solver_config.rotation_epsilon_deg * M_PI / 180.0));
      ndt->setMaximumIterations(input.solver_config.max_iterations);
      ndt->setInputTarget(context.target.cloud);
      auto tree = ndt->getSearchMethodTarget();
      tree->setInputCloud(context.target.cloud);
      ndt->setSearchMethodTarget(tree, true);
      context.target.matcher = std::move(ndt);
      context.map_generation = input.map_generation;
      context.map_identity = input.target_map.get();
      context.crop_indices = std::move(crop_indices);
    }
    probe.mark("target_build_or_reuse");
    auto &ndt = *context.target.matcher;
    if (!ndt.has_quality_target_cells()) {
      output.reason = "no_usable_ndt_target_cells";
      return output;
    }
    const auto target_ready = std::chrono::steady_clock::now();
    stats_.record("relocalization.preprocess_target", std::chrono::duration<double, std::milli>(
        target_ready - computation_started).count(), input.source_cloud->size(),
        context.target.cloud->size());

    struct ScoredCandidate {
      Pose pose = Pose::Identity();
      Pose base_pose = Pose::Identity();
      MatchQuality quality;
      int iterations = 0;
      double ndt_ms = 0.0;
      std::string stage;
    };
    std::vector<ScoredCandidate> evaluated_candidates;
    const Pose base_from_imu = input.sensor_extrinsics;
    const auto yaw_of = [](const Pose &pose) {
      return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
    };
    const auto within_search_range = [&](const Pose &map_base) {
      const double xy = (map_base.translation() - center_map_base.translation()).head<2>().norm();
      const double dyaw = std::atan2(std::sin(yaw_of(map_base) - yaw_of(center_map_base)),
                                     std::cos(yaw_of(map_base) - yaw_of(center_map_base)));
      return std::isfinite(xy) && xy <= input.solver_config.full_xy_radius_m + 1e-6 &&
          std::abs(dyaw) <= input.solver_config.full_yaw_radius_deg * M_PI / 180.0 + 1e-6;
    };
    auto solve_candidate = [&](const Pose &guess_map_imu, const char *stage)
        -> std::optional<ScoredCandidate> {
      if (cancelled()) return std::nullopt;
      if (output.ndt_calls >= input.remaining_ndt_calls) {
        output.reason = "ndt_call_budget_exhausted";
        return std::nullopt;
      }
      probe.mark("candidate_selection");
      ndt.setInputSource(source);
      Cloud aligned;
      const auto started = std::chrono::steady_clock::now();
#ifdef LIO_NDT_ITERATION_TRACE
      ndt_probe::sample = {};
#endif
      if (input.ndt_call_counter) input.ndt_call_counter->fetch_add(1);
      probe.mark("ndt_prepare");
      ndt.align(aligned, guess_map_imu.matrix().cast<float>());
      probe.mark("ndt_align");
      const double elapsed_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - started).count();
#ifdef LIO_NDT_ITERATION_TRACE
      if (input.relocalization_request && !token.cancelled()) {
        const auto &sample = ndt_probe::sample;
        for (size_t i = 0; i < sample.count; ++i) {
          const auto &r = sample.rows[i];
          LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_ITERATION] request_id=%zu attempt_id=%zu "
              "candidate_id=%zu iteration=%zu objective=%.15g delta_objective=%.12g "
              "delta_translation_m=%.12g delta_rotation_rad=%.12g gradient_norm=%.12g "
              "supported=%zu source_points=%zu derivative_evaluations=%d line_exit=%s "
              "svd_available=%d sv_max=%.12g sv_min=%.12g",
              input.request_id, input.attempt_id, output.ndt_calls + 1, i, r.score, r.change,
              r.translation, r.rotation, r.gradient, r.supported, source->size(), r.trials, r.line_exit,
              int(i + 1 < sample.count || sample.exit == ndt_probe::Sample::zero_direction ||
                  sample.exit == ndt_probe::Sample::nan_direction), r.sv_max, r.sv_min);
        }
        static constexpr const char *names[] = {"unknown", "zero_direction", "nan_direction",
            "small_step", "limit", "limit_and_step"};
        const auto exit_index = static_cast<size_t>(sample.exit);
        LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_EXIT] request_id=%zu attempt_id=%zu candidate_id=%zu exit=%s",
            input.request_id, input.attempt_id, output.ndt_calls + 1,
            exit_index < sizeof(names) / sizeof(names[0]) ? names[exit_index] : "unknown");
      }
#endif
      ++output.ndt_calls;
      output.ndt_ms += elapsed_ms;
      output.iterations += ndt.getFinalNumIteration();
      stats_.record("relocalization.ndt_align", elapsed_ms, source->size(),
                    context.target.cloud->size(), ndt.getFinalNumIteration());
      if (cancelled()) return std::nullopt;
      if (!ndt.hasConverged()) return std::nullopt;
      const Eigen::Matrix4f final_matrix = ndt.getFinalTransformation();
      Pose matched = Pose::Identity();
      matched.matrix() = final_matrix.cast<double>();
      if (!valid_rigid_pose(matched)) return std::nullopt;
      probe.mark("ndt_post");
      const auto quality_started = std::chrono::steady_clock::now();
      const auto quality = evaluate_match_quality(
          *source, context.target.cloud->size(), final_matrix,
          *ndt.getSearchMethodTarget(), input.quality_config, &ndt);
      probe.mark("match_quality");
      output.quality_ms += std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - quality_started).count();
      LIO_DETAIL(debug_stream_.get(), get_logger(), "[NDT_QUALITY] request_id=%zu attempt_id=%zu stage=%s "
          "confidence=%s reason=%s overlap=%.4f full_rmse=%.6f inlier_rmse=%.6f robust_rmse=%.6f raw_fitness=%.6f robust_mse=%.6f "
          "support_available=%d support=%.4f voxel_support=%.4f geometry_available=%d geometry_ratio=%.6g",
          input.request_id, input.attempt_id, stage, confidence_name(quality.confidence),
          quality.reason.c_str(), quality.overlap_ratio, quality.full_rmse, quality.inlier_rmse,
          quality.robust_rmse, quality.fitness, quality.robust_mse,
          int(quality.support_available), quality.support_ratio, quality.voxel_support_ratio,
          int(quality.geometry_available), quality.geometry_condition);
      const Pose matched_base = matched * base_from_imu.inverse();
      const Pose guess_base = guess_map_imu * base_from_imu.inverse();
      const Pose delta = guess_base.inverse() * matched_base;
      const double correction_translation = delta.translation().norm();
      const double correction_rotation = Eigen::AngleAxisd(delta.rotation()).angle();
      if (!valid_rigid_pose(matched_base) ||
          (input.relocalization_request && !within_search_range(matched_base)) ||
          !quality_passes(quality, input.quality_config) ||
          !std::isfinite(correction_translation) || !std::isfinite(correction_rotation) ||
          correction_translation > input.solver_config.max_translation_correction_m ||
          correction_rotation > input.solver_config.max_rotation_correction_rad ||
          ndt.getFinalNumIteration() >= input.solver_config.max_iterations) {
        return std::nullopt;
      }
      LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_CANDIDATE] request_id=%zu attempt_id=%zu stage=%s "
          "iterations=%d fitness=%.6f overlap=%.4f support=%.4f voxel_support=%.4f geometry_ratio=%.6g confidence=%s ndt_ms=%.3f",
          input.request_id, input.attempt_id, stage, ndt.getFinalNumIteration(), quality.fitness,
          quality.overlap_ratio, quality.support_ratio, quality.voxel_support_ratio,
          quality.geometry_condition, confidence_name(quality.confidence), elapsed_ms);
      return ScoredCandidate{matched, matched_base, quality, ndt.getFinalNumIteration(), elapsed_ms, stage};
    };

    auto remember = [&](const std::optional<ScoredCandidate> &candidate) {
      if (candidate) evaluated_candidates.push_back(*candidate);
    };
    const Pose direct_prior = input.candidate_prior;
    auto direct = solve_candidate(direct_prior, "DIRECT");
    remember(direct);
    if (!input.relocalization_request) {
      output.stage = "TRACK";
      if (direct) {
        output.accepted = true;
        output.matched_map_imu = direct->pose;
        output.quality = direct->quality;
        output.fitness = direct->quality.fitness;
        output.reason = "tracked_match_accepted";
      } else {
        output.reason = "tracking_match_rejected";
      }
      probe.mark("candidate_post");
      probe.complete();
      return output;
    }

    // Fast paths are opt-in until the quality module's HIGH semantics (including
    // support/observability) have been independently verified on real data.
    const auto high_fast_eligible =
        [&](const ScoredCandidate &candidate) {

        const auto &cfg = input.solver_config;
        const auto &limits = input.quality_config;
        const auto &q = candidate.quality;

        const double xy =
            (candidate.base_pose.translation() -
            center_map_base.translation())
                .head<2>().norm();

        const double yaw_error =
            yaw_of(candidate.base_pose) -
            yaw_of(center_map_base);

        const double dyaw_deg =
            std::abs(std::atan2(
                std::sin(yaw_error),
                std::cos(yaw_error))) * 180.0 / M_PI;

        const bool enabled =
            cfg.allow_high_confidence_early_exit;

        const bool confidence_ok =
            q.confidence >= MatchConfidence::ACCEPTABLE;

        const bool support_ok =
            q.support_available &&
            q.support_ratio >= limits.high_ndt_support_ratio;

        const bool geometry_ok =
            q.geometry_available &&
            q.geometry_condition >=
                limits.high_geometry_eigenvalue_ratio;

        const bool iterations_ok =
            candidate.iterations < cfg.max_iterations;

        const bool overlap_ok =
            q.overlap_ratio >= limits.high_overlap_ratio;

        const bool inlier_ok =
            q.inlier_rmse <= limits.high_inlier_rmse_m;

        const bool robust_ok =
            q.robust_rmse <= limits.high_robust_rmse_m;

        const bool xy_ok =
            xy <= cfg.high_max_xy_correction_m;

        const bool yaw_ok =
            dyaw_deg <= cfg.high_max_yaw_correction_deg;

        const bool eligible =
            enabled &&
            confidence_ok &&
            support_ok &&
            geometry_ok &&
            iterations_ok &&
            overlap_ok &&
            inlier_ok &&
            robust_ok &&
            xy_ok &&
            yaw_ok;

        RCLCPP_INFO(
            get_logger(),
            "[RELOCALIZATION_FAST_EXIT] "
            "request_id=%zu stage=%s "
            "enabled=%d confidence_ok=%d "
            "support_ok=%d geometry_ok=%d "
            "iterations_ok=%d overlap_ok=%d "
            "inlier_ok=%d robust_ok=%d "
            "xy=%.4f xy_limit=%.4f xy_ok=%d "
            "yaw_deg=%.4f yaw_limit=%.4f yaw_ok=%d "
            "eligible=%d",
            input.request_id,
            candidate.stage.c_str(),
            int(enabled),
            int(confidence_ok),
            int(support_ok),
            int(geometry_ok),
            int(iterations_ok),
            int(overlap_ok),
            int(inlier_ok),
            int(robust_ok),
            xy,
            cfg.high_max_xy_correction_m,
            int(xy_ok),
            dyaw_deg,
            cfg.high_max_yaw_correction_deg,
            int(yaw_ok),
            int(eligible));

        return eligible;
    };
    if (direct && high_fast_eligible(*direct)) {
      output.stage = "DIRECT";
      output.accepted = true;
      output.matched_map_imu = direct->pose;
      output.quality = direct->quality;
      output.fitness = direct->quality.fitness;
      output.reason = "direct_high_confidence";
      probe.mark("candidate_post");
      probe.complete();
      return output;
    }

    std::unordered_set<std::string> seed_keys;
    auto pose_key = [&](const Pose &base) {
      const double yaw = yaw_of(base) - yaw_of(center_map_base);
      const Eigen::Vector3d offset = base.translation() - center_map_base.translation();
      const auto quantize = [](double v) { return std::llround(v * 1000000.0); };
      return std::to_string(quantize(offset.x())) + ":" +
          std::to_string(quantize(offset.y())) + ":" +
          std::to_string(quantize(std::atan2(std::sin(yaw), std::cos(yaw))));
    };
    seed_keys.insert(pose_key(center_map_base));
    auto run_grid = [&](double xy_radius, double xy_step, double yaw_radius_deg,
                        double yaw_step_deg, const char *stage) {
      std::vector<Pose> seeds;
      const int xy_reach = static_cast<int>(std::lround(xy_radius / xy_step));
      const int yaw_reach = static_cast<int>(std::lround(yaw_radius_deg / yaw_step_deg));
      for (int ix = -xy_reach; ix <= xy_reach; ++ix) {
        for (int iy = -xy_reach; iy <= xy_reach; ++iy) {
          for (int ia = -yaw_reach; ia <= yaw_reach; ++ia) {
            Pose seed_base = center_map_base;
            seed_base.translation() += Eigen::Vector3d(ix * xy_step, iy * xy_step, 0.0);
            seed_base.linear() = Eigen::AngleAxisd(ia * yaw_step_deg * M_PI / 180.0,
                Eigen::Vector3d::UnitZ()).toRotationMatrix() * center_map_base.linear();
            if ((seed_base.translation() - center_map_base.translation()).head<2>().norm() > xy_radius + 1e-6)
              continue;
            const auto dyaw = std::atan2(std::sin(yaw_of(seed_base) - yaw_of(center_map_base)),
                                         std::cos(yaw_of(seed_base) - yaw_of(center_map_base)));
            if (std::abs(dyaw) > yaw_radius_deg * M_PI / 180.0 + 1e-6) continue;
            const auto key = pose_key(seed_base);
            if (!seed_keys.insert(key).second) continue;
            seeds.push_back(seed_base);
          }
        }
      }
      std::sort(seeds.begin(), seeds.end(), [&](const Pose &a, const Pose &b) {
        const double da = (a.translation() - center_map_base.translation()).head<2>().norm();
        const double db = (b.translation() - center_map_base.translation()).head<2>().norm();
        if (da != db) return da < db;
        const double ya = std::abs(std::atan2(std::sin(yaw_of(a) - yaw_of(center_map_base)),
                                              std::cos(yaw_of(a) - yaw_of(center_map_base))));
        const double yb = std::abs(std::atan2(std::sin(yaw_of(b) - yaw_of(center_map_base)),
                                              std::cos(yaw_of(b) - yaw_of(center_map_base))));
        return ya < yb;
      });
      for (const auto &seed : seeds) {
        if (cancelled() || output.ndt_calls >= input.remaining_ndt_calls) return false;
        remember(solve_candidate(seed * base_from_imu, stage));
      }
      return true;
    };

    // Lexicographic ordering, followed by an explicit comparison of different
    // final base_link poses. A small gap is only evidence of ambiguity, not
    // proof that a search without such a pair found the unique global solution.
    const auto rank_candidates = [&] {
      std::sort(evaluated_candidates.begin(), evaluated_candidates.end(),
          [](const ScoredCandidate &a, const ScoredCandidate &b) {
            if (a.quality.confidence != b.quality.confidence)
              return a.quality.confidence > b.quality.confidence;
            if (a.quality.overlap_ratio != b.quality.overlap_ratio)
              return a.quality.overlap_ratio > b.quality.overlap_ratio;
            if (a.quality.inlier_rmse != b.quality.inlier_rmse)
              return a.quality.inlier_rmse < b.quality.inlier_rmse;
            return a.quality.robust_mse < b.quality.robust_mse;
          });
    };
    const auto ambiguous_best = [&] {
      if (evaluated_candidates.empty()) return false;
      const auto &best = evaluated_candidates.front();
      for (size_t i = 1; i < evaluated_candidates.size(); ++i) {
        const auto &other = evaluated_candidates[i];
        const double translation_gap = (other.base_pose.translation() - best.base_pose.translation()).norm();
        const double rotation_gap = Eigen::AngleAxisd(best.base_pose.rotation().transpose() *
            other.base_pose.rotation()).angle();
        const double score_gap = std::abs(other.quality.robust_mse - best.quality.robust_mse) /
            std::max(std::abs(best.quality.robust_mse), 1e-9);
        const double overlap_gap = std::abs(other.quality.overlap_ratio - best.quality.overlap_ratio);
        const double rmse_gap = std::abs(other.quality.inlier_rmse - best.quality.inlier_rmse);
        if ((translation_gap > input.solver_config.ambiguity_translation_m ||
             rotation_gap > input.solver_config.ambiguity_rotation_deg * M_PI / 180.0) &&
            (score_gap <= input.solver_config.ambiguity_relative_fitness_gap ||
             (overlap_gap <= input.solver_config.ambiguity_overlap_gap &&
              rmse_gap <= input.solver_config.ambiguity_inlier_rmse_gap_m))) return true;
      }
      return false;
    };
    output.stage = "LOCAL_SEARCH";
    LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_LOCAL_SEARCH_STARTED] request_id=%zu attempt_id=%zu",
        input.request_id, input.attempt_id);
    const bool local_complete = run_grid(input.solver_config.local_xy_radius_m, input.solver_config.local_xy_step_m,
             input.solver_config.local_yaw_radius_deg, input.solver_config.local_yaw_step_deg,
             "LOCAL_SEARCH");
    if (cancelled()) return output;
    if (!local_complete) {
      output.reason = "ndt_call_budget_exhausted_during_local_search";
      return output;
    }
    rank_candidates();
    const bool local_high = !evaluated_candidates.empty() &&
        high_fast_eligible(evaluated_candidates.front()) && !ambiguous_best();
    if (!local_high && input.allow_full_search) {
      output.stage = "FULL_SEARCH";
      if (output.ndt_calls >= input.remaining_ndt_calls) {
        output.reason = "ndt_call_budget_exhausted_before_full_search";
        return output;
      }
      output.full_search_ran = true;
      LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_FULL_SEARCH_STARTED] request_id=%zu attempt_id=%zu",
          input.request_id, input.attempt_id);
      const bool full_complete = run_grid(input.solver_config.full_xy_radius_m, input.solver_config.full_xy_step_m,
               input.solver_config.full_yaw_radius_deg, input.solver_config.full_yaw_step_deg,
               "FULL_SEARCH");
      if (cancelled()) return output;
      if (!full_complete) {
        output.reason = "ndt_call_budget_exhausted_during_full_search";
        return output;
      }
      rank_candidates();
    }
    if (cancelled()) return output;
    if (evaluated_candidates.empty()) {
      output.reason = "no_acceptable_candidate";
      return output;
    }
    if (ambiguous_best()) {
      output.ambiguous = true;
      output.reason = "multiple_quality_equivalent_base_poses";
      return output;
    }
    const auto &best = evaluated_candidates.front();
    output.accepted = true;
    output.stage = best.stage;
    output.matched_map_imu = best.pose;
    output.quality = best.quality;
    output.fitness = best.quality.fitness;
    output.reason = "candidate_quality_accepted";
    probe.mark("candidate_post");
    probe.complete();
    return output;
  }
  Ndt &matcher(TargetCache &cache) {
    if (!cache.matcher) {
      const bool tracing = &cache == &online_target_ && trace_.id;
      const auto begin = tracing ? monotonic_now_ns() : 0;
      Timer build{stats_, &cache == &online_target_ ? "online.ndt_target" : "save.ndt_target",
                  cache.cloud->size()};
      auto ndt = std::make_unique<Ndt>();
      ndt->setResolution(ndt_resolution_);
      ndt->setStepSize(ndt_step_size_);
      ndt->setTransformationEpsilon(ndt_translation_epsilon_m_ * ndt_translation_epsilon_m_);
      ndt->setTransformationRotationEpsilon(
          std::cos(ndt_rotation_epsilon_deg_ * M_PI / 180.0));
      ndt->setMaximumIterations(ndt_max_iterations_);
      ndt->setInputTarget(cache.cloud);
      // PCL normally defers this tree to the first align. Build it once for
      // this immutable crop and reuse it for fitness and optional overlap.
      auto tree = ndt->getSearchMethodTarget();
      tree->setInputCloud(cache.cloud);
      ndt->setSearchMethodTarget(tree, true);
      cache.matcher = std::move(ndt);
      if (tracing) {
        const double ms = since_ms(begin);
        trace_.target += ms;
        trace_.frame_target += ms;
      }
    }
    return *cache.matcher;
  }
  // NDT 是局部优化器：初值落在空体素里时梯度为零，会原样返回猜测值，表现为
  // converged=1 / delta≈0 / fitness 很大。以先验为中心在平移×偏航格子上各跑
  // 一次配准，取 fitness 最小者，把位姿拽回收敛域。只在收到 initialpose 后
  // 跑一次，不参与每帧循环。
  std::optional<NdtResult> search_initial_pose(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target,
                                               const Pose &center_map_base, const Pose &base_from_imu,
                                               double radius, double xy_step, double yaw_radius,
                                               double yaw_step_deg, bool skip_center,
                                               const std::optional<Pose> &click_center) {
    struct Candidate {
      NdtResult result;
      Pose base;
    };
    std::vector<Candidate> candidates;
    if (source->size() < 30 || target->size() < 100) return std::nullopt;
    const double step = std::max(0.05, xy_step);
    yaw_step_deg = std::max(0.5, yaw_step_deg);
    const int reach = static_cast<int>(std::lround(std::max(0.0, radius) / step));
    const int yaw_reach = static_cast<int>(std::lround(std::max(0.0, yaw_radius) / yaw_step_deg));
    const double yaw_step = yaw_step_deg * M_PI / 180.0;
    auto &ndt = matcher(online_target_);
    if (!ndt.has_quality_target_cells()) return std::nullopt;
    if (trace_.id) RCLCPP_INFO(get_logger(), "[RELOCALIZATION_NDT_STARTED] request_id=%zu "
        "attempt_id=%zu source_points=%zu target_points=%zu preprocess_ms=%.3f target_prepare_ms=%.3f grid=%dx%dx%d",
        trace_.id, trace_.attempt, source->size(), target->size(), trace_.frame_prep,
        trace_.frame_target, 2 * reach + 1, 2 * reach + 1, 2 * yaw_reach + 1);
    int evaluated = 0, converged = 0;
    for (int ix = -reach; ix <= reach; ++ix) {
      for (int iy = -reach; iy <= reach; ++iy) {
        for (int ia = -yaw_reach; ia <= yaw_reach; ++ia) {
          // Keep the search grid and click center in map->base_link semantics.
          // Only convert each candidate to map->imu for NDT's IMU-frame source.
          if (skip_center && ix == 0 && iy == 0 && ia == 0) continue;
          Pose guess_base = center_map_base;
          guess_base.translation() += Eigen::Vector3d(ix * step, iy * step, 0.0);
          guess_base.linear() = Eigen::AngleAxisd(ia * yaw_step, Eigen::Vector3d::UnitZ()).toRotationMatrix()
              * center_map_base.linear();
          const auto yaw_of = [](const Pose &pose) {
            return std::atan2(pose.linear()(1, 0), pose.linear()(0, 0));
          };
          const double xy = (guess_base.translation() - center_map_base.translation()).head<2>().norm();
          const double yaw_delta = std::abs(std::atan2(
              std::sin(yaw_of(guess_base) - yaw_of(center_map_base)),
              std::cos(yaw_of(guess_base) - yaw_of(center_map_base))));
          if (xy > radius || yaw_delta > yaw_radius * M_PI / 180.0) continue;
          if (trace_.id && trace_.calls >= static_cast<size_t>(max_ndt_calls_)) break;
          const Pose guess = guess_base * base_from_imu;
          ndt.setInputSource(source);
          Cloud aligned;
          Timer search{stats_, "online.search_align", source->size()};
#ifdef LIO_NDT_ITERATION_TRACE
          ndt_probe::sample = {};
#endif
          const auto begin = trace_.id ? monotonic_now_ns() : 0;
          ndt.align(aligned, guess.matrix().cast<float>());
          const auto end_align = trace_.id ? monotonic_now_ns() : 0;
          search.work = ndt.getFinalNumIteration();
          search.finish();
          ++evaluated;
#ifdef LIO_NDT_ITERATION_TRACE
          report_iterations(evaluated, source->size());
#endif
          const auto check = trace_.id ? monotonic_now_ns() : 0;
          const double ms = (end_align - begin) * 1e-6;
          if (trace_.id) {
            ++trace_.calls;
            trace_.ndt += ms;
            trace_.grid += ms;
          }
          if (!ndt.hasConverged()) {
            if (trace_.id) LIO_DETAIL(debug_stream_.get(), get_logger(),
                "[RELOCALIZATION_GRID] request_id=%zu attempt_id=%zu candidate_id=%d ndt_ms=%.3f iterations=%d converged=0 fitness_score=nan",
                trace_.id, trace_.attempt, evaluated, ms, ndt.getFinalNumIteration());
            continue;
          }
          ++converged;
          const Eigen::Matrix4f final_matrix = ndt.getFinalTransformation();
          const auto candidate_quality =
              evaluate_match_quality(*source, target->size(), final_matrix,
                  *ndt.getSearchMethodTarget(), quality_limits_, incremental_mapper_ ? &ndt : nullptr);
          const double score = candidate_quality.fitness;
          if (trace_.id) {
            trace_.checks += since_ms(check);
            LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_GRID] request_id=%zu attempt_id=%zu candidate_id=%d "
                "ndt_ms=%.3f iterations=%d converged=1 fitness_score=%.9g",
                trace_.id, trace_.attempt, evaluated, ms, ndt.getFinalNumIteration(), score);
          }
          if (!std::isfinite(score) ||
              candidate_quality.confidence < MatchConfidence::ACCEPTABLE ||
              (incremental_mapper_ && (!quality_passes(candidate_quality, quality_limits_) ||
                  ndt.getFinalNumIteration() >= ndt_max_iterations_))) continue;
          NdtResult result;
          result.pose.matrix() = final_matrix.cast<double>();
          result.fitness = score;
          result.quality = candidate_quality;
          result.converged = true;
          result.iterations = ndt.getFinalNumIteration();
          const Pose result_base = result.pose * base_from_imu.inverse();
          if (incremental_mapper_) {
            const Pose delta = guess_base.inverse() * result_base;
            if (!valid_rigid_pose(result.pose) || delta.translation().norm() > max_alignment_translation_ ||
                Eigen::AngleAxisd(delta.rotation()).angle() > max_alignment_angle_) continue;
          }
          if (click_center && !within_initialpose_range(result_base, click_center)) continue;
          candidates.push_back({result, result_base});
        }
      }
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b) {
      if (a.result.quality.confidence != b.result.quality.confidence)
        return a.result.quality.confidence > b.result.quality.confidence;
      return a.result.fitness < b.result.fitness;
    });
    RCLCPP_WARN(get_logger(), "initial pose search grid: evaluated=%d converged=%d legal=%zu",
        evaluated, converged, candidates.size());
    if (candidates.empty()) return std::nullopt;
    const auto &best = candidates.front().result;
    for (size_t i = 1; i < candidates.size(); ++i) {
      const auto &other = candidates[i].result;
      const double translation_gap =
          (other.pose.translation() - best.pose.translation()).norm();
      const double score_gap = std::abs(other.fitness - best.fitness) /
          std::max(std::abs(best.fitness), 1e-9);
      if (translation_gap > 0.5 && score_gap <= 0.05) {
        if (trace_.id) RCLCPP_WARN(get_logger(),
            "[RELOCALIZATION_AMBIGUOUS] request_id=%zu candidate_translation_gap_m=%.3f relative_score_gap=%.4f",
            trace_.id, translation_gap, score_gap);
        return std::nullopt;
      }
    }
    return best;
  }
  std::optional<Pose> align(const Cloud::ConstPtr &source, TargetCache &cache,
                            const Pose &guess, const Pose &base_from_imu,
                            NdtDiagnostics *diagnostics = nullptr,
                            MatchQuality *quality_output = nullptr) {
    const auto &target = cache.cloud;
    if (diagnostics) {
      diagnostics->attempted = true;
      diagnostics->source_points = source->size();
      diagnostics->target_points = target->size();
    }
    if (source->size() < 30 || target->size() < 100) {
      if (diagnostics) diagnostics->rejection_reason = "insufficient_points";
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "ndt skipped: source=%zu target=%zu points (need >=30 / >=100)", source->size(), target->size());
      return std::nullopt;
    }
    auto &ndt = matcher(cache);
    if (!ndt.has_quality_target_cells()) {
      if (diagnostics) diagnostics->rejection_reason = "no_usable_ndt_target_cells";
      return std::nullopt;
    }
    if (&cache == &online_target_ && trace_.id)
      LIO_DETAIL(debug_stream_.get(), get_logger(), "[RELOCALIZATION_FINAL_ALIGN_STARTED] request_id=%zu attempt_id=%zu",
          trace_.id, trace_.attempt);
    ndt.setInputSource(source);
    Cloud aligned;
#ifdef LIO_NDT_ITERATION_TRACE
    ndt_probe::sample = {};
#endif
    const auto started = std::chrono::steady_clock::now();
    ndt.align(aligned, guess.matrix().cast<float>());
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
    const bool online = &cache == &online_target_;
#ifdef LIO_NDT_ITERATION_TRACE
    if (online) report_iterations(0, source->size());
#endif
    const auto check_start = online && trace_.id ? monotonic_now_ns() : 0;
    stats_.record(online ? "online.ndt_align" : "save.ndt_align", elapsed_ms,
                  source->size(), 0, ndt.getFinalNumIteration());
    const bool converged = ndt.hasConverged();
    Pose result = Pose::Identity(); result.matrix() = ndt.getFinalTransformation().cast<double>();
    const auto tree = ndt.getSearchMethodTarget();
    const MatchQuality quality = evaluate_match_quality(
        *source, target->size(), result.matrix().cast<float>(), *tree, quality_limits_, incremental_mapper_ ? &ndt : nullptr);
    const double fitness = quality.fitness;
    if (quality_output) *quality_output = quality;
    // Preserve the existing correction bounds in base_link semantics even
    // though source points and the NDT result are now expressed at imu_link.
    const Pose guess_base = guess * base_from_imu.inverse();
    const Pose result_base = result * base_from_imu.inverse();
    const Pose delta = guess_base.inverse() * result_base;
    const double delta_t = delta.translation().norm();
    const double delta_r_deg = Eigen::AngleAxisd(delta.rotation()).angle() * 180.0 / M_PI;
    const bool pose_valid = result.matrix().allFinite();
    const bool accepted = converged && pose_valid &&
        (!incremental_mapper_ || (valid_rigid_pose(result) && quality_passes(quality, quality_limits_) &&
           ndt.getFinalNumIteration() < ndt_max_iterations_)) &&
        quality.confidence >= MatchConfidence::ACCEPTABLE &&
        std::isfinite(fitness) && fitness <= max_fitness_ &&
        delta_t <= max_alignment_translation_ && delta_r_deg * M_PI / 180.0 <= max_alignment_angle_;
    if (diagnostics) {
      diagnostics->converged = converged;
      diagnostics->has_final_transform = result.matrix().allFinite();
      diagnostics->fitness = fitness;
      diagnostics->overlap_ratio = quality.overlap_ratio;
      diagnostics->elapsed_ms = elapsed_ms;
      diagnostics->delta_translation_m = delta_t;
      diagnostics->delta_rotation_deg = delta_r_deg;
      diagnostics->result = result;
      diagnostics->accepted = accepted;
      diagnostics->overlap_distance_m = quality_limits_.overlap_distance_m;
      if (!converged) diagnostics->rejection_reason = "ndt_not_converged";
      else if (!std::isfinite(fitness)) diagnostics->rejection_reason = "nonfinite_fitness";
      else if (fitness > max_fitness_) diagnostics->rejection_reason = "fitness_above_existing_limit";
      else if (delta_t > max_alignment_translation_) diagnostics->rejection_reason = "translation_above_existing_limit";
      else if (delta_r_deg * M_PI / 180.0 > max_alignment_angle_) diagnostics->rejection_reason = "rotation_above_existing_limit";
      else diagnostics->rejection_reason = "accepted_by_existing_checks";
    }
    if (online && trace_.id) {
      auto &t = trace_;
      ++t.calls;
      t.ndt += elapsed_ms;
      t.ms = elapsed_ms;
      t.iterations = ndt.getFinalNumIteration();
      t.converged = converged;
      t.score = fitness;
      t.checks += since_ms(check_start);
      t.reason = !converged ? "not_converged" : !std::isfinite(fitness) ? "nonfinite_fitness" :
          !(fitness <= max_fitness_) ? "fitness" :
          !(delta_t <= max_alignment_translation_) ? "translation" : "rotation";
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "ndt %s: src=%zu tgt=%zu ms=%.0f converged=%d fitness=%.3f/%.3f "
        "delta_t=%.2fm/%.2f delta_r=%.1fdeg/%.1f => %s",
        cloud_topic_.c_str(), source->size(), target->size(), elapsed_ms, converged ? 1 : 0,
        fitness, max_fitness_, delta_t, max_alignment_translation_, delta_r_deg,
        max_alignment_angle_ * 180.0 / M_PI, accepted ? "accepted" : "rejected");
    if (!accepted) return std::nullopt;
    return result;
  }
  std::optional<Pose> odom_base_at(int64_t stamp, const Pose &base_from_imu) {
    std::lock_guard<std::mutex> lock(odom_state_mutex_);
    if (odom_history_.empty() || stamp <= 0) return std::nullopt;
    auto upper = odom_history_.lower_bound(stamp);
    if (upper == odom_history_.end()) return std::nullopt;
    if (upper->first == stamp) return upper->second * base_from_imu.inverse();
    if (upper == odom_history_.begin()) return std::nullopt;
    const auto lower = std::prev(upper);
    const int64_t gap = upper->first - lower->first;
    if (gap <= 0 || gap > 250000000LL) return std::nullopt;
    const double ratio = static_cast<double>(stamp - lower->first) / gap;
    const Eigen::Vector3d translation =
        lower->second.translation() * (1.0 - ratio) + upper->second.translation() * ratio;
    Eigen::Quaterniond q0(lower->second.rotation()), q1(upper->second.rotation());
    Eigen::Quaterniond q = q0.slerp(ratio, q1);
    Pose odom_imu = Pose::Identity();
    odom_imu.linear() = q.normalized().toRotationMatrix();
    odom_imu.translation() = translation;
    return odom_imu * base_from_imu.inverse();
  }
  void on_initial(const geometry_msgs::msg::PoseWithCovarianceStamped &m) {
    const auto id = request_sequence_.fetch_add(1) + 1;
    if (m.header.frame_id != map_frame_) {
      RCLCPP_ERROR(get_logger(), "[RELOCALIZATION_FAILED] request_id=%zu reason=wrong_frame frame=%s expected=%s",
          id, m.header.frame_id.c_str(), map_frame_.c_str());
      return;
    }
    Pose clicked_base;
    try {
      clicked_base = pose_from_msg(m.pose.pose);
    } catch (const std::exception &error) {
      RCLCPP_ERROR(get_logger(), "[RELOCALIZATION_FAILED] request_id=%zu reason=invalid_pose detail=%s",
          id, error.what());
      return;
    }
    bool committed_before_request = false;
    {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      if (!target_ && !incremental_mapper_) {
        RCLCPP_ERROR(get_logger(), "[RELOCALIZATION_FAILED] request_id=%zu reason=no_target", id);
        return;
      }
      committed_before_request = map_to_odom_.has_value();
    }

    int64_t click_reference_stamp = stamp_ns(m.header.stamp);
    // RViz and some clients leave stamp at zero. Anchor such a request to the
    // acceptance-time ROS clock, then require a bracketing odometry sample.
    if (click_reference_stamp <= 0) click_reference_stamp = now().nanoseconds();
    if ((mode_ == "localization" || incremental_mapper_) && !localization_stamp_fresh(click_reference_stamp)) {
      RCLCPP_ERROR(get_logger(), "[RELOCALIZATION_FAILED] request_id=%zu reason=click_stamp_not_fresh", id);
      return;
    }
    if (mode_ == "mapping") {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      if (incremental_mapper_) {
        incremental_mapper_->reset_evidence();
        last_incremental_keyframe_.reset();
        incremental_mapper_->discard_tentative();
        incremental_risk_raw_.reset();incremental_anchor_stamp_=0;
        incremental_drift_={};incremental_last_promotion_="none";
        incremental_lio_state_="waiting_relocalization";
        incremental_write_state_ = "waiting_relocalization";
        incremental_reported_target_ = {};
      }
      ++correction_generation_;
      ++mapping_preview_epoch_;
      pending_mapping_registration_.reset();
      relocation_generation_.fetch_add(1);
      candidate_map_to_odom_.reset();
      initialpose_clicked_base_.reset();
      search_pending_result_.reset();
      search_pending_ = false;
      mapping_click_ = MappingClick{id, click_reference_stamp,
        monotonic_now_ns() + static_cast<int64_t>(data_wait_timeout_s_ * 1e9), clicked_base, "sensor_data"};
      publish_status("relocalization_in_progress");
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_REQUESTED] request_id=%zu mode=mapping_prior_map "
          "click_reference_stamp_ns=%lld", id, static_cast<long long>(click_reference_stamp));
      advance_mapping_click();
      return;
    }
    const int64_t start = monotonic_now_ns();
    std::optional<ActiveRequest> superseded;
    {
      std::lock_guard<std::mutex> request_lock(request_mutex_);
      {
        std::lock_guard<std::mutex> state_lock(state_mutex_);
        if (!target_) {
          RCLCPP_ERROR(get_logger(), "[RELOCALIZATION_FAILED] request_id=%zu reason=no_target", id);
          return;
        }
        committed_before_request = map_to_odom_.has_value();
      }
      if (active_request_) superseded = *active_request_;
      const uint64_t generation = relocation_generation_.fetch_add(1) + 1;
      ActiveRequest request;
      request.id = id;
      request.generation = generation;
      request.map_generation = map_generation_.load();
      request.start_ns = start;
      request.deadline_ns = start + static_cast<int64_t>(request_timeout_s_ * 1e9);
      request.data_deadline_ns = start + static_cast<int64_t>(data_wait_timeout_s_ * 1e9);
      request.click_reference_stamp_ns = click_reference_stamp;
      request.clicked_map_base = clicked_base;
      request.had_committed_pose = committed_before_request;
      active_request_ = request;
      relocation_blocked_ = true;
      revoke_localization_correction();
      request_last_wait_log_ns_ = start;
      publish_status("relocalization_in_progress");
      if (superseded) {
        RCLCPP_INFO(get_logger(), "[RELOCALIZATION_CANCELLED] request_id=%zu reason=superseded_by_request "
            "attempts=%zu ndt_calls=%zu total_ms=%.3f",
            superseded->id, superseded->attempts,
            superseded->ndt_call_counter ? superseded->ndt_call_counter->load() : superseded->ndt_calls,
            (monotonic_now_ns() - superseded->start_ns) * 1e-6);
      }
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_REQUESTED] request_id=%zu sensor_stamp_ns=%lld "
          "click_reference_stamp_ns=%lld deadline_ms=%.0f",
          id, static_cast<long long>(stamp_ns(m.header.stamp)),
          static_cast<long long>(click_reference_stamp), request_timeout_s_ * 1000.0);
      RCLCPP_INFO(get_logger(), "[RELOCALIZATION_WAITING_DATA] request_id=%zu reason=awaiting_click_odom_or_paired_scan",
          id);
    }
    try_initialize_active_request();
  }
  bool load_map() {
    cancel_trace("map_reload");
    ++map_generation_;
    target_.reset(); registration_map_.reset();
    map_to_odom_.reset(); candidate_map_to_odom_.reset();
    correction_timing_.invalidate();
    revoke_localization_correction();
    ++correction_generation_;
    latest_raw_.reset();
    initialpose_clicked_base_.reset();
    search_pending_ = false;
    search_pending_result_.reset();
    map_convention_.reset(); map_id_.reset(); coordinate_datum_.reset();
    if (map_path_.empty()) return false;
    const auto metadata_path = fs::path(map_path_).parent_path() / "metadata.txt";
    if (fs::exists(metadata_path)) {
      std::ifstream metadata(metadata_path);
      std::string line;
      bool found_frame = false;
      bool found_point_frame = false;
      bool found_map_convention = false;
      while (std::getline(metadata, line)) {
        std::istringstream row(line);
        std::string key, value;
        row >> key >> value;
        if (key == "frame") {
          found_frame = true;
          if (semantic_frame(value) != "map") {
            RCLCPP_ERROR(get_logger(), "PCD metadata frame '%s' does not match configured map frame '%s'",
                value.c_str(), map_frame_.c_str());
            return false;
          }
        }
        if (key == "point_cloud_frame") {
          found_point_frame = true;
          if (semantic_frame(value) != "imu_link") {
            RCLCPP_ERROR(get_logger(), "PCD point_cloud_frame '%s' does not match configured IMU frame '%s'",
                value.c_str(), imu_frame_.c_str());
            return false;
          }
        }
        if (key == "map_convention") {
          found_map_convention = true;
          if (value != "gravity_aligned_odom_origin" &&
              value != "gravity_aligned_base_origin_v1") {
            RCLCPP_ERROR(get_logger(), "unsupported PCD map_convention '%s'; migrate a copy explicitly",
                value.c_str());
            return false;
          }
          map_convention_ = value;
        }
        if (key == "map_id") map_id_ = value;
        if (key == "coordinate_datum") coordinate_datum_ = value;
      }
      if (!found_frame) {
        RCLCPP_ERROR(get_logger(), "PCD metadata has no frame entry; refusing to guess the map frame");
        return false;
      }
      if (!found_point_frame) {
        RCLCPP_WARN(get_logger(),
            "Legacy PCD metadata has no point_cloud_frame. Assuming its stored points are already "
            "in %s; verify that the map was made from FAST-LIO IMU-body scans before navigation. "
            "Coordinates will be loaded unchanged, with no implicit transform or tilt correction.",
            map_frame_.c_str());
      }
      if (!found_map_convention) {
        RCLCPP_WARN(get_logger(),
            "Legacy PCD metadata has no map_convention. Verify gravity alignment and map origin; "
            "coordinates are loaded unchanged.");
      }
    } else {
      RCLCPP_WARN(get_logger(),
          "PCD has no metadata.txt. Assuming its stored points are already in %s; verify the "
          "source frame and gravity alignment before navigation. Coordinates will be loaded "
          "unchanged, with no implicit transform or tilt correction.", map_frame_.c_str());
    }
    if (mode_ == "mapping") {
      if (output_dir_.empty()) throw std::invalid_argument("incremental mapping requires output_dir");
      const auto nonce = std::chrono::system_clock::now().time_since_epoch().count();
      incremental_cache_root_ = fs::path(output_dir_) / (".working_cache_" + std::to_string(nonce));
      incremental_mapper_ = std::make_unique<incremental_map::IncrementalMapper>(
          map_path_, incremental_cache_root_, incremental_config_, incremental_evidence_);
      publish_status("waiting_initialpose");
      return true;
    }
    auto map = std::make_shared<Cloud>();
    if (pcl::io::loadPCDFile(map_path_, *map) != 0 || map->size() < 100) return false;
    Timer load{stats_, "load.target_filter", map->size()};
    target_ = downsample(map, float(registration_target_voxel_size_));
    load.out = target_->size();
    load.finish();
    if (target_->size() < 100) { target_.reset(); return false; }
    registration_map_ = target_;
    publish_status("waiting_initialpose");
    return true;
  }
  void clear_localization(std_srvs::srv::Trigger::Response &r) {
    if (mode_ != "localization") {
      r.message = "clear_localization requires localization mode";
      return;
    }
    cancel_active_request("navigation_stop");
    {
      std::lock_guard<std::mutex> request_lock(request_mutex_);
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      relocation_generation_.fetch_add(1);
      ++correction_generation_;
      relocation_blocked_ = true;
      map_to_odom_.reset();
      candidate_map_to_odom_.reset();
      initialpose_clicked_base_.reset();
      correction_timing_.invalidate();
      revoke_localization_correction();
      publish_status("localization_cleared");
    }
    r.success = true;
    r.message = "localization correction revoked; a new initial pose is required";
  }

  void reload_map(std_srvs::srv::Trigger::Response &r) {
    if (mode_ != "localization") { r.message = "reload_map requires localization mode"; return; }
    cancel_active_request("map_reload");
    map_path_ = get_parameter("map_path").as_string();
    {
      std::lock_guard<std::mutex> request_lock(request_mutex_);
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      relocation_generation_.fetch_add(1);
      relocation_blocked_ = false;
      r.success = load_map();
      if (!r.success) publish_status("waiting_map");
    }
    reset_matcher_cache_on_worker(map_generation_.load());
    r.message = r.success ? "map loaded; send initialpose" : "map load failed";
  }
  static VoxelKey cell(const Eigen::Vector3d &p, double width) {
    VoxelKey key{};
    if (!voxel_ray_evidence::key_of({p.x(), p.y(), p.z()}, width, key))
      throw std::out_of_range("point outside voxel index range");
    return key;
  }
  VoxelKey evidenceVoxel(const Eigen::Vector3d &p) const {
    return cell(p, evidence_voxel_size_);
  }
  struct PreviewCancelled {};
  using CancelBuild = std::function<bool()>;
  StaticMapResult build_static_map(const std::vector<Keyframe> &frames, std::ostream *voxel_log,
                                   bool make_registration = false, const CancelBuild &cancel = {}) {
    const auto check_cancel = [&] { if (cancel && cancel()) throw PreviewCancelled{}; };
    size_t cancel_counter = 0;
    const auto checkpoint = [&] { if ((++cancel_counter & 1023) == 0) check_cancel(); };
    Timer evidence{stats_, cancel ? "preview.evidence" : "save.evidence"};
    std::unordered_map<VoxelKey, VoxelEvidence, VoxelHash> voxels;
    std::unordered_map<VoxelKey, std::vector<size_t>, VoxelHash> hit_keyframes;
    std::unordered_map<VoxelKey, std::vector<size_t>, VoxelHash> free_keyframes;
    if (voxel_log) {
      *voxel_log << "voxel_x,voxel_y,voxel_z,old_static,new_endpoint_point_observations,hit_keyframe_count,"
                    "free_keyframe_count,hit_to_free_ratio,static_min_hit_frames,old_clear_min_free_frames,"
                    "nearby_reobserved,retained,decision,hit_keyframe_ids,free_keyframe_ids\n";
    }
    if (prior_geometry_) {
      voxels.reserve(prior_geometry_->size() + frames.size() * 1000);
      for (const auto &point : *prior_geometry_) {
        checkpoint();
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
        auto &v = voxels[evidenceVoxel(Eigen::Vector3d(point.x, point.y, point.z))];
        v.old_static = true;
      }
    }
    // First register ALL candidate occupied voxels. Otherwise a ray from an
    // early keyframe cannot contribute free evidence for a later first hit.
    for (const auto &kf : frames) {
      check_cancel();
      for (const auto &point : *kf.body) {
        checkpoint();
        if (!pcl::isFinite(point)) continue;
        voxels.try_emplace(evidenceVoxel(kf.optimized * Eigen::Vector3d(point.x, point.y, point.z)));
      }
      if (kf.ray_body) for (const auto &point : *kf.ray_body) {
        checkpoint();
        if (pcl::isFinite(point))
          voxels.try_emplace(evidenceVoxel(kf.optimized * Eigen::Vector3d(point.x, point.y, point.z)));
      }
    }
    const double ray_step = evidence_voxel_size_ * ray_step_ratio_;
    const double endpoint_margin = evidence_voxel_size_ * ray_endpoint_margin_ratio_;
    voxel_ray_evidence::Config static_ray;
    static_ray.voxel_size = evidence_voxel_size_;
    static_ray.ray_max_length = ray_max_length_;
    static_ray.ray_start_margin = ray_step;
    static_ray.ray_endpoint_margin = endpoint_margin;
    if (static_map_use_dda_) {
      // Bound DDA indices/step count; legacy sampling remains available.
      if (!std::isfinite(ray_max_length_ / evidence_voxel_size_) ||
          ray_max_length_ / evidence_voxel_size_ > 100000.0)
        throw std::runtime_error("static DDA ray/voxel ratio too large");
    }
    for (size_t keyframe_id = 0; keyframe_id < frames.size(); ++keyframe_id) {
      check_cancel();
      const auto &kf = frames[keyframe_id];
      size_t rays = 0, steps = 0;
      std::chrono::steady_clock::duration traversal{};
      std::unordered_set<VoxelKey, VoxelHash> hits;
      std::unordered_set<VoxelKey, VoxelHash> frees;
      const Eigen::Vector3d origin = kf.optimized * sensor_origin_in_imu_;
      for (const auto &point : *kf.body) {
        checkpoint();
        if (!pcl::isFinite(point)) continue;
        const auto key = evidenceVoxel(kf.optimized * Eigen::Vector3d(point.x, point.y, point.z));
        hits.insert(key);
        ++voxels[key].new_count;
      }
      // Use received endpoints, not centroids from the keyframe voxel filter.
      // The fixed LiDAR origin at scan end is still an approximation.
      const auto &ray_points = kf.ray_body ? *kf.ray_body : *kf.body;
      for (const auto &point : ray_points) {
        checkpoint();
        if (!pcl::isFinite(point)) continue;
        const Eigen::Vector3d world = kf.optimized * Eigen::Vector3d(point.x, point.y, point.z);
        hits.insert(evidenceVoxel(world));
        const Eigen::Vector3d ray = world - origin;
        const double range = ray.norm();
        if (range <= endpoint_margin || range > ray_max_length_) continue;
        const auto start = stats_.enabled ? std::chrono::steady_clock::now() :
            std::chrono::steady_clock::time_point{};
        ++rays;
        if (static_map_use_dda_) {
          const bool complete = voxel_ray_evidence::trace_ray(
              {origin.x(), origin.y(), origin.z()}, {world.x(), world.y(), world.z()}, static_ray,
              [&](const VoxelKey &crossed) {
                ++steps;
                checkpoint();
                if (voxels.find(crossed) != voxels.end()) frees.insert(crossed);
                return true;
              });
          if (!complete) throw std::runtime_error("static DDA traversal incomplete");
        } else {
          const Eigen::Vector3d direction = ray / range;
          for (double distance = ray_step; distance + endpoint_margin < range; distance += ray_step) {
            ++steps;
            checkpoint();
            const auto crossed = evidenceVoxel(origin + distance * direction);
            if (voxels.find(crossed) != voxels.end()) frees.insert(crossed);
          }
        }
        if (stats_.enabled) traversal += std::chrono::steady_clock::now() - start;
      }
      stats_.record(cancel ? "preview.ray_traversal" : "save.ray_traversal", std::chrono::duration<double, std::milli>(traversal).count(),
                    rays, frees.size(), steps);
      for (const auto &key : hits) {
        checkpoint();
        ++voxels[key].hit_frames;
        if (voxel_log) hit_keyframes[key].push_back(keyframe_id);
      }
      for (const auto &key : frees) {
        checkpoint();
        if (static_voxel_policy::free_vote(key, hits)) {
          ++voxels[key].free_frames;
          if (voxel_log) free_keyframes[key].push_back(keyframe_id);
        }
      }
    }
    StaticMapResult result;

    const auto write_voxel_row = [&](const VoxelKey &key, const VoxelEvidence &evidence,
                                     bool nearby_reobserved, bool retained,
                                     const std::string &decision) {
      if (!voxel_log) return;
      *voxel_log << key.x << ',' << key.y << ',' << key.z << ','
                 << (evidence.old_static ? 1 : 0) << ',' << evidence.new_count << ','
                 << evidence.hit_frames << ',' << evidence.free_frames << ',';
      if (evidence.free_frames == 0) *voxel_log << "inf";
      else *voxel_log << std::setprecision(12)
                      << static_cast<double>(evidence.hit_frames) /
                         static_cast<double>(evidence.free_frames);
      *voxel_log << ',' << static_min_hit_frames_ << ',' << old_clear_min_free_frames_
                 << ',' << (nearby_reobserved ? 1 : 0) << ',' << (retained ? 1 : 0)
                 << ',' << decision << ',';
      const auto hits = hit_keyframes.find(key);
      if (hits != hit_keyframes.end()) {
        for (size_t i = 0; i < hits->second.size(); ++i) {
          if (i) *voxel_log << ';';
          *voxel_log << hits->second[i];
        }
      }
      *voxel_log << ',';
      const auto frees = free_keyframes.find(key);
      if (frees != free_keyframes.end()) {
        for (size_t i = 0; i < frees->second.size(); ++i) {
          if (i) *voxel_log << ';';
          *voxel_log << frees->second[i];
        }
      }
      *voxel_log << '\n';
    };
    for (auto &[key, v] : voxels) {
      checkpoint();
      ++result.voxels_evaluated;
      result.endpoint_point_observations += v.new_count;
      result.total_hit_frame_observations += v.hit_frames;
      result.total_free_frame_observations += v.free_frames;
      if (v.hit_frames == 1) ++result.voxels_with_1_hit;
      else if (v.hit_frames == 2) ++result.voxels_with_2_hits;
      else if (v.hit_frames >= 3) ++result.voxels_with_3_or_more_hits;
      bool nearby_reobserved = false;
      if (v.old_static) {
        for (int dx = -1; dx <= 1 && !nearby_reobserved; ++dx)
          for (int dy = -1; dy <= 1 && !nearby_reobserved; ++dy)
            for (int dz = -1; dz <= 1; ++dz) {
              const auto neighbor = voxels.find({key.x + dx, key.y + dy, key.z + dz});
              if (neighbor != voxels.end() && neighbor->second.hit_frames >= 2) {
                nearby_reobserved = true;
                break;
              }
            }
      }
      // The 3x3x3 neighborhood is retained for audit only. A nearby wall
      // (or historical hits in this voxel) is not a veto on its free evidence.
      const auto decision_policy = static_voxel_policy::evaluate(v.old_static, v.new_count,
          v.hit_frames, v.free_frames, static_min_hit_frames_, old_clear_min_free_frames_);
      const bool old_cleared = decision_policy.clear_prior;
      if (old_cleared && nearby_reobserved)
        ++result.old_voxels_cleared_near_reobserved;
      const bool new_confirmed = decision_policy.confirm_new;
      if (v.new_count > 0 && v.hit_frames < size_t(static_min_hit_frames_))
        ++result.new_voxels_below_hit_threshold;
      else if (v.new_count > 0 && v.hit_frames < 2 * v.free_frames)
        ++result.new_voxels_free_dominated;
      if (old_cleared) ++result.removed_old;
      bool retained = false;
      std::string decision;
      if (v.old_static && !old_cleared) {
        retained = true;
        decision = "old_static_preserved";
        ++result.retained_old;
        if (v.new_count > 0) ++result.retained_existing_old_with_new_hits;
        // A confirmed fine surface may share a coarse evidence cell with an old point.
        v.keep = new_confirmed ? VoxelEvidence::Keep::Both : VoxelEvidence::Keep::Prior;
      } else if (new_confirmed) {
        retained = true;
        decision = "new_voxel_confirmed";
        ++result.retained_new;
        ++result.new_voxels_confirmed_by_evidence;
        v.keep = VoxelEvidence::Keep::New;
        ++result.added_new;
      } else {
        if (old_cleared) decision = "old_static_cleared_by_free_evidence";
        else if (v.new_count == 0) decision = "no_new_endpoint_evidence";
        else if (v.hit_frames < size_t(static_min_hit_frames_)) decision = "below_minimum_hit_frames";
        else decision = "free_space_evidence_dominates";
        if (v.new_count > 0) ++result.excluded_new;
        write_voxel_row(key, v, nearby_reobserved, retained, decision);
        continue;
      }
      if (new_confirmed && v.old_static && !old_cleared)
        ++result.new_voxels_confirmed_by_evidence;
      write_voxel_row(key, v, nearby_reobserved, retained, decision);
    }
    hit_keyframes.clear();
    free_keyframes.clear();
    evidence.in = result.endpoint_point_observations;
    evidence.out = voxels.size();
    evidence.finish();
    Timer geometry{stats_, cancel ? "preview.geometry" : "save.geometry", result.endpoint_point_observations +
        (prior_geometry_ ? prior_geometry_->size() : 0)};
    // Second pass: accumulate map-frame geometry without materializing a merged cloud.
    struct Bin {
      Eigen::Vector3d sum = Eigen::Vector3d::Zero();
      double intensity = 0;
      size_t count = 0;
    };
    std::unordered_map<VoxelKey, Bin, VoxelHash> output, registration;
    const auto add_bin = [&](auto &bins, double width, const Eigen::Vector3d &p, float intensity) {
      auto &bin = bins[cell(p, width)];
      bin.sum += p;
      bin.intensity += intensity;
      ++bin.count;
    };
    auto accumulate = [&](const Eigen::Vector3d &p, float intensity, VoxelEvidence::Keep source) {
      checkpoint();
      auto it = voxels.find(evidenceVoxel(p));
      if (it == voxels.end()) return;
      const auto &v = it->second;
      if (make_registration) {
        // Retain provisional new geometry for NDT expansion but not cleared old geometry.
        const bool cleared = v.old_static ? (v.keep != VoxelEvidence::Keep::Prior && v.keep != VoxelEvidence::Keep::Both) :
            static_voxel_policy::strong_free(v.hit_frames, v.free_frames, old_clear_min_free_frames_);
        if (!cleared) add_bin(registration, incremental_map_voxel_size_, p, intensity);
      }
      if (v.keep != source && v.keep != VoxelEvidence::Keep::Both) return;
      // At equal or coarser output widths preserve legacy prior precedence.
      if (it->second.keep == VoxelEvidence::Keep::Both && source == VoxelEvidence::Keep::New &&
          output_map_voxel_size_ >= evidence_voxel_size_) return;
      add_bin(output, output_map_voxel_size_, p, intensity);
    };
    if (prior_geometry_) {
      for (const auto &p : *prior_geometry_)
        if (pcl::isFinite(p)) accumulate({p.x, p.y, p.z}, p.intensity, VoxelEvidence::Keep::Prior);
    }
    for (const auto &kf : frames) {
      for (const auto &p : *kf.body)
        if (pcl::isFinite(p))
          accumulate(kf.optimized * Eigen::Vector3d(p.x, p.y, p.z), p.intensity, VoxelEvidence::Keep::New);
    }
    voxels.clear();
    const auto to_cloud = [&](const auto &bins, Cloud &cloud) {
      cloud.reserve(bins.size());
      for (const auto &entry : bins) {
        checkpoint();
        const auto &bin = entry.second;
        const Eigen::Vector3d center = bin.sum / double(bin.count);
        cloud.emplace_back(float(center.x()), float(center.y()), float(center.z()),
                           float(bin.intensity / bin.count));
      }
    };
    to_cloud(output, *result.cloud);
    if (make_registration) {
      result.registration_cloud = std::make_shared<Cloud>();
      to_cloud(registration, *result.registration_cloud);
    }
    check_cancel();
    geometry.out = result.cloud->size();
    return result;
  }
  // Snapshot the immutable keyframe clouds/poses under the state lock, then replay
  // the SAME static evidence as saving on a separate, latest-only worker.
  // No loop closure, TF update or file IO is performed by this worker.
  // The mapping worker has already verified the matching pose and exact stamp.
  // All geometry commits are serialized with relocation/save state changes.
  void update_incremental_map(const Pose &raw, const Pose &matched, const Cloud &input, int64_t stamp, size_t registration_points) {
    if (input.size() > incremental_evidence_.max_points) {
      incremental_write_state_ = "paused_oversized_scan";
      return;
    }
    Pose delta = Pose::Identity();
    if (last_incremental_keyframe_) delta = last_incremental_keyframe_->inverse()*raw;
    const bool keyframe = !last_incremental_keyframe_ ||
        delta.translation().norm() >= keyframe_distance_ ||
        Eigen::AngleAxisd(delta.rotation()).angle() >= keyframe_angle_ ||
        stamp-last_incremental_keyframe_stamp_ >= static_cast<int64_t>(incremental_keyframe_period_s_*1e9);
    try {
      std::vector<incremental_map::Point> points;
      points.reserve(input.size());
      for (const auto &point : input) {
        if (!pcl::isFinite(point)) continue;
        const Eigen::Vector3d p = matched * Eigen::Vector3d(point.x,point.y,point.z);
        points.push_back({float(p.x()),float(p.y()),float(p.z()),
                          std::isfinite(point.intensity) ? point.intensity : 0.f});
      }
      // End-of-scan LiDAR origin in map, matching the deskewed return frame.
      const Eigen::Vector3d origin = matched * sensor_origin_in_imu_;
      const Pose map_base=matched*base_from_imu_.inverse();
      const Eigen::Vector3d forward=map_base.rotation().col(0);
      const auto result = incremental_mapper_->update({origin.x(),origin.y(),origin.z()}, points, stamp, keyframe,
                                                        {forward.x(),forward.y(),forward.z()});
      if (result.applied) {
        if (keyframe) { last_incremental_keyframe_ = raw; last_incremental_keyframe_stamp_ = stamp; }
        if (diagnostics_enabled()) {
          std::ostringstream event;
          event<<"{\"event\":\"incremental_update\",\"sensor_stamp_ns\":"<<stamp
               <<",\"keyframe\":"<<(keyframe?"true":"false")<<",\"added\":"<<result.added
               <<",\"removed\":"<<result.removed<<",\"replaced\":"<<result.replaced
               <<",\"input_point_count\":"<<input.size()<<",\"registration_points\":"<<registration_points<<"}";
          publish_diagnostic(event.str());
        }
        incremental_write_state_ = "updating";
      }
    } catch (const std::exception &e) {
      incremental_cache_fault_ = true;
      incremental_write_state_ = "cache_fault";
      RCLCPP_ERROR(get_logger(), "[INCREMENTAL_MAP_FAULT] %s", e.what());
    }
  }
  void incremental_preview_loop() {
    while (!mapping_preview_stopping_.load()) {
      std::string state,lio_state,last_promotion;
      incremental_map::DriftBudget drift;
      size_t promoted=0; uint64_t preview_generation=0;
      incremental_map::TargetSnapshotState reported_target;
      {
        std::unique_lock<std::mutex> lock(state_mutex_);
        mapping_preview_cv_.wait_for(lock, std::chrono::duration<double>(incremental_preview_period_s_),
                                     [this]{return mapping_preview_stopping_.load();});
        if (mapping_preview_stopping_.load()) return;
        state = incremental_write_state_;
        if(incremental_risk_raw_&&incremental_drift_.stamp>0 &&
           now().nanoseconds()-incremental_drift_.stamp>int64_t(incremental_drift_cfg_.max_gap_seconds*1e9)){
          freeze_incremental_layer("bounded_input_gap");
        }
        lio_state=incremental_lio_state_;promoted=incremental_promoted_;preview_generation=correction_generation_;
        last_promotion=incremental_last_promotion_;drift=incremental_drift_;
        reported_target = incremental_reported_target_;
        if (mapping_saving_.load()) state = "saving";
        else if (state == "updating" && !localization_stamp_fresh(last_incremental_pair_stamp_))
          state = "paused_no_fresh_scan";
      }
      try {
        const auto preview = incremental_mapper_->try_preview(size_t(mapping_preview_max_points_));
        if (!preview) continue;
        const auto tentative=incremental_mapper_->tentative_preview(size_t(mapping_preview_max_points_));
        std::ostringstream status;
        status << "{\"write_state\":\"" << json_escape(state) << "\",\"blocks\":" << preview->stats.blocks
               << ",\"resident_blocks\":" << preview->stats.resident_blocks
               << ",\"resident_bytes\":" << preview->stats.resident_bytes
               << ",\"lio_write_state\":\"" << json_escape(lio_state) << "\""
               << ",\"tentative_voxels\":" << tentative.cells
               << ",\"tentative_confirmed_voxels\":" << tentative.confirmed
               << ",\"tentative_frozen\":" << (tentative.frozen?"true":"false")
               << ",\"tentative_capacity_limited\":" << (tentative.capacity_limited?"true":"false")
               << ",\"tentative_capacity\":" << incremental_evidence_.max_tentative_voxels
               << ",\"lio_drift_position_m\":" << drift.position()
               << ",\"lio_drift_angle_rad\":" << drift.angle()
               << ",\"lio_path_length_m\":" << drift.path_m
               << ",\"lio_anchor_elapsed_s\":" << drift.elapsed_s
               << ",\"last_promotion_result\":\"" << json_escape(last_promotion) << "\""
               << ",\"promoted_voxels\":" << promoted
               << ",\"map_revision\":" << preview->revision
               << ",\"ndt_target_source\":\"" << (!reported_target.valid ? "none" :
                   reported_target.source == incremental_map::TargetSource::Prior ? "prior" : "working") << "\""
               << ",\"ndt_target_revision\":" << reported_target.revision
               << ",\"occupied_voxels\":" << preview->stats.points
               << ",\"added_voxels\":" << preview->added << ",\"removed_voxels\":" << preview->removed << "}";
        std_msgs::msg::String status_msg; status_msg.data=status.str();
        incremental_status_pub_->publish(status_msg);
        if(tentative_cloud_pub_){
          Cloud cloud;
          for(const auto &p:tentative.points){
            pcl::PointXYZI point;point.x=p.x;point.y=p.y;point.z=p.z;point.intensity=p.intensity;cloud.push_back(point);
          }
          sensor_msgs::msg::PointCloud2 msg;pcl::toROSMsg(cloud,msg);
          msg.header.frame_id=map_frame_;
          msg.header.stamp=tentative.stamp>0?rclcpp::Time(tentative.stamp,get_clock()->get_clock_type()):now();
          std::lock_guard<std::mutex> lock(state_mutex_);
          if(preview_generation==correction_generation_&&!mapping_saving_.load())
            tentative_cloud_pub_->publish(msg);
        }
        if (preview->stamp<=0 || mapping_saving_.load()) continue;
        Cloud cloud;
        cloud.reserve(preview->points.size());
        for (const auto &p:preview->points) {
          pcl::PointXYZI point;point.x=p.x;point.y=p.y;point.z=p.z;point.intensity=p.intensity;cloud.push_back(point);
        }
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(cloud,msg);
        msg.header.frame_id=map_frame_;
        msg.header.stamp=rclcpp::Time(preview->stamp,get_clock()->get_clock_type());
        mapping_cloud_pub_->publish(msg);
      } catch (const std::exception &e) {
        std_msgs::msg::String status_msg;
        status_msg.data="{\"write_state\":\""+json_escape(state=="cache_fault"?state:"preview_failed")+"\"}";
        incremental_status_pub_->publish(status_msg);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "[INCREMENTAL_PREVIEW_FAILED] %s", e.what());
      }
    }
  }
  void save_incremental_map(std_srvs::srv::Trigger::Response &r) {
    struct SaveGuard {
      std::atomic<bool> &flag;
      explicit SaveGuard(std::atomic<bool> &f):flag(f){flag.store(true);}
      ~SaveGuard(){flag.store(false);}
    } guard(mapping_saving_);
    GridSnapshot snapshot;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (incremental_cache_fault_) {r.message="incremental cache fault; preserving session cache";return;}
      if (!map_to_odom_ || mapping_click_ || candidate_map_to_odom_) {
        r.message="waiting for committed initial localization";return;
      }
      ++correction_generation_; // invalidate in-flight NDT and LIO staging
      incremental_mapper_->discard_tentative();
      incremental_mapper_->reset_evidence();
      incremental_risk_raw_.reset();incremental_anchor_stamp_=0;
      incremental_drift_={};incremental_last_promotion_="none";
      incremental_lio_state_="waiting_ndt_after_save";
      snapshot={latest_grid_,live_grid_receive_sequence_,last_paired_stamp_};
    }
    const bool grid_ready = snapshot.grid && snapshot.grid->header.frame_id==map_frame_ &&
        snapshot.grid->info.width>0 && snapshot.grid->info.height>0 &&
        std::isfinite(snapshot.grid->info.resolution) && snapshot.grid->info.resolution>0 &&
        snapshot.grid->data.size()==size_t(snapshot.grid->info.width)*snapshot.grid->info.height &&
        std::any_of(snapshot.grid->data.begin(),snapshot.grid->data.end(),[](int8_t v){return v>=0;});
    if (!pcd_only_ && require_grid_export_ && !grid_ready) {r.message="waiting for observed grid";return;}
    const auto nonce=std::chrono::system_clock::now().time_since_epoch().count();
    const auto final_dir=fs::path(output_dir_)/("map_"+std::to_string(nonce));
    const auto staging=fs::path(final_dir.string()+".tmp");
    bool staging_created=false;
    try {
      if (!fs::create_directory(staging)) throw std::runtime_error("save staging already exists");
      staging_created=true;
      const auto n=incremental_mapper_->export_pcd(staging/"optimized_map.pcd");
      if (!pcd_only_ && grid_ready) save_occupancy_grid(*snapshot.grid,staging);
      // The map reference frame is unchanged. Preserve road/GPS references
      // verbatim, without copying a stale navigation grid from the parent.
      for (const char *name : {"net.yaml","road_network.json"}) {
        const auto source=fs::path(map_path_).parent_path()/name;
        if (fs::exists(source)) {
          if (!fs::is_regular_file(source) || fs::is_symlink(source) || fs::file_size(source)>4000000)
            throw std::runtime_error("invalid parent road file: "+source.string());
          fs::copy_file(source,staging/name);
        }
      }
      std::ofstream metadata(staging/"metadata.txt");
      metadata<<"frame map\nruntime_map_frame "<<map_frame_<<"\npoint_cloud_frame imu_link"
              <<"\nruntime_imu_frame "<<imu_frame_<<"\nmap_id "<<final_dir.filename().string()
              <<"\nparent_map "<<map_path_<<"\npcd_geometry_source incremental_working_map"
              <<"\npose_graph_optimized false\nstatic_voxels "<<n
              <<"\noutput_map_voxel_size_m "<<incremental_config_.leaf
              <<"\noccupancy_grid "<<(!pcd_only_&&grid_ready?"map.yaml":"none")
              <<"\noccupancy_grid_source live_slam_occupancy_grid\n";
      if (map_convention_) metadata<<"map_convention "<<*map_convention_<<"\n";
      if (coordinate_datum_) metadata<<"coordinate_datum "<<*coordinate_datum_<<"\n";
      if (map_id_) metadata<<"parent_map_id "<<*map_id_<<"\n";
      metadata.close();
      if (!metadata) throw std::runtime_error("metadata write failed");
      fs::rename(staging,final_dir);
      r.success=true;
      r.message="saved incremental PCD ("+std::to_string(n)+" points) to "+(final_dir/"optimized_map.pcd").string();
      publish_status("map_saved");
    } catch (const std::exception &e) {
      std::error_code error;
      if(staging_created) fs::remove_all(staging,error);
      r.message=e.what();
    }
  }
  void mapping_preview_loop() {
    if (incremental_mapper_) { incremental_preview_loop(); return; }
    size_t last_count = 0;
    uint64_t last_epoch = 0;
    const auto interval = std::chrono::duration<double>(mapping_preview_period_s_);
    while (!mapping_preview_stopping_.load()) {
      std::vector<Keyframe> frames;
      uint64_t epoch;
      bool continued;
      {
        std::unique_lock<std::mutex> lock(state_mutex_);
        mapping_preview_cv_.wait_for(lock, interval, [this] { return mapping_preview_stopping_.load(); });
        if (mapping_preview_stopping_.load()) return;
        if (mapping_saving_.load() || mapping_click_ || candidate_map_to_odom_ ||
            !map_to_odom_ || keyframes_.empty()) continue;
        epoch = mapping_preview_epoch_.load();
        if (keyframes_.size() == last_count && epoch == last_epoch) continue;
        frames = keyframes_;
        continued = bool(target_);
      }
      const auto cancelled = [&] {
        return mapping_preview_stopping_.load() || mapping_saving_.load() ||
            mapping_preview_epoch_.load() != epoch;
      };
      try {
        const auto start = std::chrono::steady_clock::now();
        auto result = build_static_map(frames, nullptr, continued, cancelled);
        if (cancelled()) continue;
        Cloud preview;
        // Whole-map bounded snapshot; never use the preview for NDT or Nav2.
        const size_t count = std::min(result.cloud->size(), size_t(mapping_preview_max_points_));
        preview.reserve(count);
        for (size_t i = 0; i < count; ++i)
          preview.push_back((*result.cloud)[i * result.cloud->size() / count]);
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(preview, msg);
        msg.header.frame_id = map_frame_;
        msg.header.stamp = rclcpp::Time(frames.back().stamp, get_clock()->get_clock_type());
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if (cancelled() || mapping_click_ || candidate_map_to_odom_) continue;
          if (result.registration_cloud && result.registration_cloud->size() >= 100)
            pending_mapping_registration_ = RegistrationSnapshot{epoch, frames.size(), std::move(result.registration_cloud)};
        }
        // The ROS publisher is used only here. An in-flight old snapshot can
        // finish with its original observation stamp, never a renewed stamp.
        if (cancelled()) continue;
        mapping_cloud_pub_->publish(msg);
        last_count = frames.size();
        last_epoch = epoch;
        const double ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start).count();
        RCLCPP_INFO(get_logger(), "[MAPPING_UPDATE] keyframes=%zu static_points=%zu preview_points=%zu "
            "removed_old=%zu removed_old_near_hits=%zu confirmed_new=%zu elapsed_ms=%.1f",
            last_count, result.cloud->size(), count, result.removed_old,
            result.old_voxels_cleared_near_reobserved, result.added_new, ms);
      } catch (const PreviewCancelled &) {
        // Save, shutdown or a pose-graph epoch change supersedes this replay.
      } catch (const std::exception &e) {
        RCLCPP_WARN(get_logger(), "[MAPPING_UPDATE_FAILED] %s", e.what());
      }
    }
  }

  // Only the existing matching worker may replace or mutate its NDT target.
  // Preserve frames admitted while a snapshot was being computed; never
  // overwrite a graph-optimized generation or apply a partial stale target.
  void apply_mapping_registration(const Pose &raw) {
    if (!pending_mapping_registration_ || !map_to_odom_ || mapping_saving_.load() ||
        candidate_map_to_odom_ || mapping_click_) return;
    auto pending = std::move(*pending_mapping_registration_);
    pending_mapping_registration_.reset();
    if (pending.epoch != mapping_preview_epoch_.load() ||
        pending.frame_count > keyframes_.size()) return;
    if (keyframes_.size() - pending.frame_count > 32) {
      RCLCPP_WARN(get_logger(), "[MAPPING_UPDATE] registration snapshot too far behind; waiting for next replay");
      return;
    }
    for (size_t i = pending.frame_count; i < keyframes_.size(); ++i) {
      const auto &kf = keyframes_[i];
      Cloud transformed;
      const auto points = incremental_map_voxel_size_ == keyframe_voxel_size_ ?
          kf.body : downsample(kf.body, float(incremental_map_voxel_size_));
      pcl::transformPointCloud(*points, transformed, kf.optimized.matrix().cast<float>());
      *pending.cloud += transformed;
    }
    // The existing matcher requires >=100 points in the local target, not
    // merely in the entire map. Keep the last working target if the new one
    // cannot support that minimum at the current predicted base pose.
    const Eigen::Vector3d center = (*map_to_odom_ * raw * base_from_imu_.inverse()).translation();
    size_t local_points = 0;
    for (const auto &p : *pending.cloud) {
      if ((Eigen::Vector3d(p.x, p.y, p.z) - center).cwiseAbs().maxCoeff() <= localization_radius_ &&
          ++local_points >= 100) break;
    }
    if (local_points < 100) {
      RCLCPP_WARN(get_logger(), "[MAPPING_UPDATE] filtered target has insufficient local support; keeping current matcher target");
      return;
    }
    registration_map_ = std::move(pending.cloud);
    online_target_ = {};
  }

  void optimize_and_save(std_srvs::srv::Trigger::Response &r) {
    if (mode_ != "mapping") { r.message = "requires mapping mode"; return; }
    if (incremental_mapper_) { save_incremental_map(r); return; }
    struct SaveGuard {
      std::atomic<bool> &saving;
      explicit SaveGuard(std::atomic<bool> &flag) : saving(flag) { saving.store(true); }
      ~SaveGuard() { saving.store(false); }
    } guard(mapping_saving_);
    Timer save{stats_, "save.total"};
    std::unique_lock<std::mutex> lock(state_mutex_);
    if (output_dir_.empty() || keyframes_.size() < 3) { r.message = "output_dir required and at least three keyframes needed"; return; }
    if (!ensure_sensor_transforms()) { r.message = "waiting for static sensor TF before map optimization"; return; }
    const GridSnapshot snapshot{latest_grid_, live_grid_receive_sequence_, last_paired_stamp_};
    const auto generation = correction_generation_;
    auto frames = keyframes_;  // pose copies, shared immutable clouds
    const auto candidates = keyframe_candidates_;
    const auto selected = keyframes_selected_;
    const auto rejected = keyframe_candidates_rejected_;
    lock.unlock();
    const bool grid_ready = snapshot.grid && snapshot.grid->header.frame_id == map_frame_ &&
        snapshot.grid->info.width > 0 && snapshot.grid->info.height > 0 &&
        std::isfinite(snapshot.grid->info.resolution) && snapshot.grid->info.resolution > 0 &&
        snapshot.grid->data.size() == static_cast<size_t>(snapshot.grid->info.width) * snapshot.grid->info.height &&
        std::any_of(snapshot.grid->data.begin(), snapshot.grid->data.end(), [](int8_t value) { return value >= 0; });
    if (!pcd_only_ && require_grid_export_ && !grid_ready) {
      r.message = "waiting for observed slam/occupancy_grid in map frame " + map_frame_;
      return;
    }
    const int64_t optimize_begin_ros_ns = now().nanoseconds();
    const int64_t optimize_begin_monotonic_ns = monotonic_now_ns();
    if (diagnostics_enabled()) {
      std::ostringstream event;
      event << "{\"event\":\"optimize_and_save_begin\",\"trigger\":\"optimize_and_save_map_service\""
            << ",\"ros_time_ns\":" << optimize_begin_ros_ns
            << ",\"monotonic_time_ns\":" << optimize_begin_monotonic_ns
            << ",\"keyframe_count\":" << frames.size()
            << ",\"keyframe_candidates\":" << candidates
            << ",\"keyframes_selected\":" << selected
            << ",\"keyframes_rejected\":" << rejected
            << ",\"keyframe_distance_threshold_m\":" << keyframe_distance_
            << ",\"keyframe_angle_threshold_rad\":" << keyframe_angle_
            << ",\"selection_uses_distance_or_angle\":true"
            << ",\"static_min_hit_frames\":" << static_min_hit_frames_
            << ",\"old_clear_min_free_frames\":" << old_clear_min_free_frames_
            << ",\"online_loop_optimization_before_this_service\":false}";
      publish_diagnostic(event.str());
    }
    std::vector<Edge> edges;
    for (size_t i=1;i<frames.size();++i)
      edges.push_back({i-1, i, frames[i-1].raw.inverse()*frames[i].raw, 1.0});
    Timer detection{stats_, "save.loop", frames.size()};
    int loops = 0;
    size_t loop_candidates_outside_distance = 0;
    size_t loop_candidate_attempts = 0;
    size_t loop_candidates_rejected = 0;
    for (size_t i=0;i+size_t(loop_min_separation_)<frames.size();++i) {
      TargetCache loop_target;
      for (size_t j=i+loop_min_separation_;j<frames.size();++j) {
        const Pose map_base_i = frames[i].optimized * base_from_imu_.inverse();
        const Pose map_base_j = frames[j].optimized * base_from_imu_.inverse();
        const double candidate_distance_m =
            (map_base_i.translation()-map_base_j.translation()).head<2>().norm();
        if (candidate_distance_m > loop_distance_) {
          ++loop_candidates_outside_distance;
          continue;
        }
        ++loop_candidate_attempts;
        if (!loop_target.cloud) {
          auto submap = std::make_shared<Cloud>();
          for (size_t k=(i>5?i-5:0);k<std::min(frames.size(),i+6);++k) {
            Cloud transformed; pcl::transformPointCloud(*frames[k].body, transformed, frames[k].optimized.matrix().cast<float>());
            *submap += transformed;
          }
          loop_target.cloud = downsample(submap, float(loop_closure_voxel_size_));
        }
        NdtDiagnostics loop_diagnostics;
        auto alignment = align_on_worker(
            frames[j].body, loop_target.cloud, frames[j].optimized,
            base_from_imu_, diagnostics_enabled());
        auto matched = std::move(alignment.pose);
        if (diagnostics_enabled()) loop_diagnostics = std::move(alignment.diagnostics);
        if (diagnostics_enabled()) {
          publish_ndt_diagnostic("save_loop_candidate", loop_diagnostics,
                                 frames[j].stamp, static_cast<int>(j),
                                 static_cast<int>(i));
        }
        double correction_translation_m = std::numeric_limits<double>::quiet_NaN();
        double correction_rotation_rad = std::numeric_limits<double>::quiet_NaN();
        std::string rejection_reason = matched ? "accepted_by_ndt_pending_loop_bounds" :
            loop_diagnostics.rejection_reason;
        Pose correction = Pose::Identity();
        bool accepted_loop = false;
        if (matched) {
          const Pose old_base = frames[j].optimized * base_from_imu_.inverse();
          const Pose matched_base = *matched * base_from_imu_.inverse();
          correction = old_base.inverse() * matched_base;
          correction_translation_m = correction.translation().norm();
          correction_rotation_rad = Eigen::AngleAxisd(correction.rotation()).angle();
          if (correction_translation_m > loop_distance_) rejection_reason = "loop_translation_above_existing_limit";
          else if (correction_rotation_rad > 0.8) rejection_reason = "loop_rotation_above_existing_limit";
          else accepted_loop = true;
        }
        if (diagnostics_enabled()) {
          std::ostringstream event;
          event << std::setprecision(12)
                << "{\"event\":\"loop_candidate_result\",\"reference_keyframe_id\":" << i
                << ",\"candidate_keyframe_id\":" << j
                << ",\"reference_stamp_ns\":" << frames[i].stamp
                << ",\"candidate_stamp_ns\":" << frames[j].stamp
                << ",\"candidate_distance_m\":" << candidate_distance_m
                << ",\"loop_distance_limit_m\":" << loop_distance_
                << ",\"loop_min_separation_frames\":" << loop_min_separation_
                << ",\"ndt_alignment_accepted\":" << (matched ? "true" : "false")
                << ",\"loop_edge_accepted\":" << (accepted_loop ? "true" : "false")
                << ",\"correction_translation_m\":";
          json_number(event, correction_translation_m);
          event << ",\"correction_rotation_rad\":";
          json_number(event, correction_rotation_rad);
          event << ",\"loop_translation_limit_m_existing\":" << loop_distance_
                << ",\"loop_rotation_limit_rad_existing\":0.8"
                << ",\"rejection_reason\":\"" << json_escape(rejection_reason) << "\"}";
          publish_diagnostic(event.str());
        }
        if (!accepted_loop) {
          ++loop_candidates_rejected;
          continue;
        }
        edges.push_back({i, j, frames[i].optimized.inverse()* *matched, 2.0});
        ++loops; j += 5;
      }
    }
    if (diagnostics_enabled()) {
      std::ostringstream event;
      event << "{\"event\":\"loop_detection_summary\",\"trigger\":\"save_service_only\""
            << ",\"candidate_pairs_outside_distance\":" << loop_candidates_outside_distance
            << ",\"ndt_candidates_attempted\":" << loop_candidate_attempts
            << ",\"loop_candidates_rejected\":" << loop_candidates_rejected
            << ",\"accepted_loop_edges\":" << loops
            << ",\"existing_ndt_fitness_limit\":" << max_fitness_
            << ",\"overlap_ratio_is_diagnostic_only\":false}";
      publish_diagnostic(event.str());
    }
    detection.work = loop_candidate_attempts;
    detection.out = loops;
    detection.finish();
    std::vector<std::array<double,3>> t(frames.size());
    std::vector<std::array<double,4>> q(frames.size());
    for (size_t i=0;i<frames.size();++i) {
      auto p=frames[i].optimized.translation(); Eigen::Quaterniond rot(frames[i].optimized.rotation());
      t[i]={p.x(),p.y(),p.z()}; q[i]={rot.w(),rot.x(),rot.y(),rot.z()};
    }
    std::vector<Pose> poses_before_optimization;
    poses_before_optimization.reserve(frames.size());
    for (size_t i = 0; i < frames.size(); ++i) {
      poses_before_optimization.push_back(frames[i].optimized);
      if (diagnostics_enabled()) {
        std::ostringstream event;
        event << "{\"event\":\"keyframe_pose_graph\",\"graph_stage\":\"before_ceres\",\"keyframe_id\":" << i
              << ",\"stamp_ns\":" << frames[i].stamp
              << ",\"selection_reason\":\"" << json_escape(frames[i].selection_reason)
              << "\",\"raw_odom_pose_xyz_qxyzw\":" << pose_json(frames[i].raw)
              << ",\"map_pose_before_optimization_xyz_qxyzw\":" << pose_json(frames[i].optimized) << '}';
        publish_diagnostic(event.str());
      }
    }
    ceres::Problem problem;
    for (size_t i=0;i<q.size();++i) {
      problem.AddParameterBlock(t[i].data(), 3);
#if CERES_VERSION_MAJOR > 2 || (CERES_VERSION_MAJOR == 2 && CERES_VERSION_MINOR >= 1)
      problem.AddParameterBlock(q[i].data(), 4, new ceres::QuaternionManifold());
#else
      problem.AddParameterBlock(q[i].data(), 4, new ceres::QuaternionParameterization());
#endif
    }
    problem.SetParameterBlockConstant(t[0].data()); problem.SetParameterBlockConstant(q[0].data());
    for (const auto &e: edges) {
      auto *cost=new ceres::AutoDiffCostFunction<EdgeCost,6,3,4,3,4>(new EdgeCost(e.relative,e.weight));
      problem.AddResidualBlock(cost, new ceres::CauchyLoss(1.0), t[e.i].data(),q[e.i].data(),t[e.j].data(),q[e.j].data());
    }
    for (size_t i=0;i<frames.size();++i) {
      if (!frames[i].map_match || i == 0) continue;
      auto *cost=new ceres::AutoDiffCostFunction<PriorCost,6,3,4>(new PriorCost(*frames[i].map_match, 2.0));
      problem.AddResidualBlock(cost, new ceres::CauchyLoss(1.0), t[i].data(), q[i].data());
    }
    ceres::Solver::Options options; options.max_num_iterations=100; options.linear_solver_type=ceres::SPARSE_NORMAL_CHOLESKY;
    ceres::Solver::Summary summary;
    const auto ceres_started = std::chrono::steady_clock::now();
    ceres::Solve(options,&problem,&summary);
    const double ceres_elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - ceres_started).count();
    stats_.record("save.ceres", ceres_elapsed_ms, frames.size());
    if (!summary.IsSolutionUsable()) { r.message="graph optimization failed: "+summary.BriefReport(); return; }
    for (size_t i=0;i<frames.size();++i) {
      Pose p=Pose::Identity(); p.translation()=Eigen::Vector3d(t[i][0],t[i][1],t[i][2]);
      p.linear()=Eigen::Quaterniond(q[i][0],q[i][1],q[i][2],q[i][3]).normalized().toRotationMatrix();
      frames[i].optimized=p;
      if (diagnostics_enabled()) {
        const Pose delta = poses_before_optimization[i].inverse() * p;
        std::ostringstream event;
        event << std::setprecision(12)
              << "{\"event\":\"keyframe_pose_graph\",\"graph_stage\":\"after_ceres\",\"keyframe_id\":" << i
              << ",\"stamp_ns\":" << frames[i].stamp
              << ",\"raw_odom_pose_xyz_qxyzw\":" << pose_json(frames[i].raw)
              << ",\"map_pose_before_optimization_xyz_qxyzw\":" << pose_json(poses_before_optimization[i])
              << ",\"optimized_map_pose_xyz_qxyzw\":" << pose_json(p)
              << ",\"translation_change_m\":" << delta.translation().norm()
              << ",\"rotation_change_rad\":" << Eigen::AngleAxisd(delta.rotation()).angle() << '}';
        publish_diagnostic(event.str());
      }
    }
    if (diagnostics_enabled()) {
      std::ostringstream event;
      event << std::setprecision(12)
            << "{\"event\":\"pose_graph_optimization_summary\",\"trigger\":\"optimize_and_save_map_service\""
            << ",\"keyframe_count\":" << frames.size()
            << ",\"edge_count\":" << edges.size()
            << ",\"accepted_loop_edges\":" << loops
            << ",\"iterations\":" << summary.iterations.size()
            << ",\"initial_cost\":" << summary.initial_cost
            << ",\"final_cost\":" << summary.final_cost
            << ",\"ceres_elapsed_ms\":" << ceres_elapsed_ms
            << ",\"brief_report\":\"" << json_escape(summary.BriefReport()) << "\"}";
      publish_diagnostic(event.str());
    }
    {
      std::lock_guard<std::mutex> commit(state_mutex_);
      ++mapping_preview_epoch_;
      pending_mapping_registration_.reset();
      for (size_t i = 0; i < frames.size(); ++i) keyframes_[i].optimized = frames[i].optimized;
      // Never overwrite a more recent initialpose or accepted NDT correction.
      if (generation == correction_generation_) {
        map_to_odom_ = frames.back().optimized * frames.back().raw.inverse();
        ++correction_generation_;
        for (size_t i = frames.size(); i < keyframes_.size(); ++i)
          keyframes_[i].optimized = *map_to_odom_ * keyframes_[i].raw;
        if (stamp_ns(last_paired_stamp_) > 0) publish_map_to_odom(*map_to_odom_, last_paired_stamp_);
      }
    }
    fs::path session_dir;
    std::ofstream voxel_evidence;
    const bool save_diagnostics_enabled = diagnostics_enabled();
    if (save_diagnostics_enabled) {
      try {
        fs::create_directories(output_dir_);
        const auto wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        session_dir = fs::path(output_dir_) / ("map_" + std::to_string(wall_ns));
        if (!fs::create_directory(session_dir)) session_dir.clear();
        else voxel_evidence.open(session_dir / "static_voxel_evidence.csv");
        if (!voxel_evidence) {
          std::ostringstream event;
          event << "{\"event\":\"static_voxel_audit_io_error\",\"reason\":\"cannot_open_static_voxel_evidence.csv\"}";
          publish_diagnostic(event.str());
        }
      } catch (const std::exception &error) {
        publish_diagnostic(std::string("{\"event\":\"static_voxel_audit_io_error\",\"reason\":\"") +
            json_escape(error.what()) + "\"}");
        session_dir.clear();
      }
    }
    const auto static_build_start = std::chrono::steady_clock::now();
    const auto static_map = build_static_map(frames, voxel_evidence.is_open() ? &voxel_evidence : nullptr);
    const double static_build_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - static_build_start).count();
    if (voxel_evidence.is_open()) {
      voxel_evidence.close();
      if (!voxel_evidence) {
        publish_diagnostic("{\"event\":\"static_voxel_audit_io_error\",\"reason\":\"write_failed\"}");
      }
    }
    if (save_diagnostics_enabled) {
      std::ostringstream event;
      event << std::setprecision(12)
            << "{\"event\":\"static_voxel_filter_summary\",\"keyframe_count\":" << frames.size()
            << ",\"keyframe_distance_threshold_m\":" << keyframe_distance_
            << ",\"keyframe_angle_threshold_rad\":" << keyframe_angle_
            << ",\"keyframe_selection_is_distance_or_angle\":true"
            << ",\"static_min_hit_frames\":" << static_min_hit_frames_
            << ",\"old_clear_min_free_frames\":" << old_clear_min_free_frames_
            << ",\"voxel_size_m\":" << evidence_voxel_size_
            << ",\"evidence_voxel_size_m\":" << evidence_voxel_size_
            << ",\"output_map_voxel_size_m\":" << output_map_voxel_size_
            << ",\"raycast_source_voxel_size_m\":" << raycast_source_voxel_size_
            << ",\"voxels_evaluated\":" << static_map.voxels_evaluated
            << ",\"endpoint_point_observations\":" << static_map.endpoint_point_observations
            << ",\"hit_keyframe_observations\":" << static_map.total_hit_frame_observations
            << ",\"free_keyframe_observations\":" << static_map.total_free_frame_observations
            << ",\"voxels_with_exactly_one_hit_frame\":" << static_map.voxels_with_1_hit
            << ",\"voxels_with_exactly_two_hit_frames\":" << static_map.voxels_with_2_hits
            << ",\"voxels_with_at_least_three_hit_frames\":" << static_map.voxels_with_3_or_more_hits
            << ",\"retained_old_voxels\":" << static_map.retained_old
            << ",\"retained_new_voxels\":" << static_map.retained_new
            << ",\"retained_existing_voxels_with_new_hits\":" << static_map.retained_existing_old_with_new_hits
            << ",\"removed_old_voxels\":" << static_map.removed_old
            << ",\"new_voxels_excluded\":" << static_map.excluded_new
            << ",\"new_voxels_below_minimum_hit_frames\":" << static_map.new_voxels_below_hit_threshold
            << ",\"new_voxels_free_space_dominated\":" << static_map.new_voxels_free_dominated
            << ",\"old_voxels_cleared_near_reobservations\":" << static_map.old_voxels_cleared_near_reobserved
            << ",\"final_pcd_voxel_count\":" << static_map.cloud->size()
            << ",\"new_voxels_confirmed_by_evidence\":" << static_map.new_voxels_confirmed_by_evidence
            << ",\"static_map_build_ms\":" << static_build_ms
            << ",\"per_voxel_evidence_path\":\""
            << json_escape(session_dir.empty() ? std::string() : (session_dir / "static_voxel_evidence.csv").string())
            << "\",\"filter_implementation\":\"two_pass_static_geometry\"}";
      publish_diagnostic(event.str());
    }
    if (static_map.cloud->empty()) { r.message = "no confirmed static points to save"; return; }
    try {
      fs::create_directories(output_dir_);
      if (session_dir.empty()) {
        auto stamp = std::chrono::system_clock::now().time_since_epoch();
        session_dir = fs::path(output_dir_)/("map_"+std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(stamp).count()));
        if (!fs::create_directory(session_dir)) throw std::runtime_error("map session directory already exists");
      }
      const auto pcd=session_dir/"optimized_map.pcd";
      Timer write{stats_, "save.pcd", static_map.cloud->size()};
      if (pcl::io::savePCDFileBinary(pcd.string(),*static_map.cloud)!=0) throw std::runtime_error("PCD write failed");
      if (stats_.enabled) {
        std::error_code error;
        const auto bytes = fs::file_size(pcd, error);
        if (!error) write.out = bytes;
        else RCLCPP_WARN(get_logger(), "Cannot measure PCD size: %s", error.message().c_str());
      }
      write.finish();
      const std::string saved_map_id = session_dir.filename().string();
      const auto write_map_identity = [&](std::ostream &metadata) {
        metadata << "frame map\nruntime_map_frame " << map_frame_
                 << "\npoint_cloud_frame imu_link\nruntime_imu_frame " << imu_frame_
                 << "\nkeyframe_pose_frame imu_link\nmap_id " << saved_map_id << "\n";
        metadata << "evidence_voxel_size_m " << evidence_voxel_size_
                 << "\noutput_map_voxel_size_m " << output_map_voxel_size_
                 << "\nprior_geometry_voxel_size_m " << prior_geometry_voxel_size_
                 << "\nkeyframe_voxel_size_m " << keyframe_voxel_size_ << "\n";
        if (map_convention_) metadata << "map_convention " << *map_convention_ << "\n";
        if (coordinate_datum_) metadata << "coordinate_datum " << *coordinate_datum_ << "\n";
        if (map_id_) metadata << "parent_map_id " << *map_id_ << "\n";
      };
      if (pcd_only_) {
        std::ofstream metadata(session_dir/"metadata.txt");
        if (!metadata) throw std::runtime_error("metadata file open failed");
        write_map_identity(metadata);
        metadata << "source_odom_frame " << odom_frame_
                 << "\nparent_map " << (map_path_.empty() ? "none" : map_path_)
                 << "\nkeyframes " << frames.size() << "\nloop_edges " << loops
                 << "\nstatic_voxels " << static_map.cloud->size()
                 << "\nkeyframe_distance_m " << keyframe_distance_
                 << "\nstatic_min_hit_frames " << static_min_hit_frames_
                 << "\nloop_optimization_trigger optimize_and_save_map_service_only\n";
        metadata.close();
        if (!metadata) throw std::runtime_error("metadata write failed");
        publish_saved_map_diagnostic(snapshot, session_dir, static_map, loops, false);
        r.success = true;
        r.message = "saved PCD only (" + std::to_string(static_map.cloud->size()) +
            " points, " + std::to_string(static_map.removed_old) + " old voxels cleared, " +
            std::to_string(static_map.added_new) + " new voxels confirmed, " +
            std::to_string(static_map.excluded_new) + " transient/unconfirmed voxels excluded) to " + pcd.string();
        publish_status("map_saved");
        return;
      }
      if (grid_ready) {
        RCLCPP_WARN(get_logger(), "Saving live grid snapshot, not a grid rebuilt from optimized PCD. Verify alignment before navigation or regenerate with pcd_to_grid.");
        save_occupancy_grid(*snapshot.grid, session_dir);
      }
      std::ofstream poses(session_dir/"optimized_poses.txt");
      if (!poses) throw std::runtime_error("pose file open failed");
      poses << "# stamp_ns x y z qx qy qz qw\n";
      for (const auto &kf:frames) { Eigen::Quaterniond rot(kf.optimized.rotation()); auto p=kf.optimized.translation();
        poses << kf.stamp << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << rot.x() << ' ' << rot.y() << ' ' << rot.z() << ' ' << rot.w() << '\n'; }
      poses.close(); if (!poses) throw std::runtime_error("pose file write failed");
      std::ofstream metadata(session_dir/"metadata.txt");
      if (!metadata) throw std::runtime_error("metadata file open failed");
      write_map_identity(metadata);
      metadata << "source_odom_frame " << odom_frame_
               << "\nparent_map " << (map_path_.empty() ? "none" : map_path_)
               << "\noccupancy_grid " << (grid_ready ? "map.yaml" : "none")
               << "\noccupancy_grid_source live_slam_occupancy_grid"
               << "\noccupancy_grid_reprojected_after_graph_optimization false"
               << "\npcd_geometry_source ceres_optimized_historical_keyframes"
               << "\nfinal_grid_geometry_rebuild planned_not_implemented_in_diagnostic_phase"
               << "\nloop_optimization_trigger optimize_and_save_map_service_only"
               << "\nkeyframes " << frames.size() << "\nloop_edges " << loops
               << "\nstatic_voxels " << static_map.cloud->size()
               << "\nstatic_min_hit_frames " << static_min_hit_frames_
               << "\nold_clear_min_free_frames " << old_clear_min_free_frames_
               << "\nray_max_length " << ray_max_length_
               << "\nremoved_old_voxels " << static_map.removed_old
               << "\nadded_new_voxels " << static_map.added_new
               << "\nexcluded_new_voxels " << static_map.excluded_new
               << "\nnew_voxels_below_minimum_hit_frames " << static_map.new_voxels_below_hit_threshold
               << "\nnew_voxels_free_space_dominated " << static_map.new_voxels_free_dominated
               << "\nold_voxels_cleared_near_reobserved " << static_map.old_voxels_cleared_near_reobserved << "\n";
      metadata.close(); if (!metadata) throw std::runtime_error("metadata write failed");
      publish_saved_map_diagnostic(snapshot, session_dir, static_map, loops, grid_ready);
      r.success=true; r.message="saved static map"+std::string(grid_ready ? " and 2D occupancy grid" : " (no 2D grid available)")+" ("+std::to_string(static_map.removed_old)+" old voxels cleared, "+
          std::to_string(static_map.added_new)+" new voxels confirmed, "+
          std::to_string(static_map.excluded_new)+" transient/unconfirmed voxels excluded) to "+pcd.string();
      publish_status("map_saved");
    } catch (const std::exception &e) { r.message=e.what(); }
  }
  static void save_occupancy_grid(const nav_msgs::msg::OccupancyGrid &grid, const fs::path &directory) {
    std::ofstream pgm(directory / "map.pgm", std::ios::binary);
    if (!pgm) throw std::runtime_error("cannot create map.pgm");
    pgm << "P5\n" << grid.info.width << ' ' << grid.info.height << "\n255\n";
    for (int y = static_cast<int>(grid.info.height) - 1; y >= 0; --y) {
      for (uint32_t x = 0; x < grid.info.width; ++x) {
        const int8_t occupancy = grid.data[static_cast<size_t>(y) * grid.info.width + x];
        const unsigned char pixel = occupancy < 0 ? 205 : static_cast<unsigned char>(
            254 - std::lround(std::clamp<int>(occupancy, 0, 100) * 254.0 / 100.0));
        pgm.put(static_cast<char>(pixel));
      }
    }
    pgm.close();
    if (!pgm) throw std::runtime_error("map.pgm write failed");
    std::ofstream yaml(directory / "map.yaml");
    if (!yaml) throw std::runtime_error("cannot create map.yaml");
    yaml << "image: map.pgm\nmode: trinary\nresolution: " << std::setprecision(10)
         << grid.info.resolution << "\norigin: [" << grid.info.origin.position.x << ", "
         << grid.info.origin.position.y << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    yaml.close();
    if (!yaml) throw std::runtime_error("map.yaml write failed");
  }
  std::string mode_,map_path_,output_dir_,map_frame_,odom_frame_,base_frame_,imu_frame_,lidar_frame_,odom_topic_,cloud_topic_;
  bool require_grid_export_ = false;
  bool pcd_only_ = false;
  double keyframe_distance_,keyframe_angle_,loop_distance_,ndt_resolution_,max_fitness_,localization_radius_;
  double ndt_step_size_ = 0.1, ndt_translation_epsilon_m_ = 0.01;
  double ndt_rotation_epsilon_deg_ = 0.1;
  int ndt_max_iterations_ = 35;
  double request_timeout_s_ = 15.0, data_wait_timeout_s_ = 3.0;
  int max_frame_attempts_ = 3, max_full_search_runs_ = 1, max_ndt_calls_ = 80;
  MatchQualityThresholds quality_limits_;
  double max_pair_age_s_ = 2.0, max_future_stamp_s_ = 0.10;
  bool allow_high_confidence_early_exit_ = false;
  double high_max_xy_correction_m_ = 0.5, high_max_yaw_correction_deg_ = 5.0;
  double ambiguity_translation_m_ = 0.5, ambiguity_rotation_deg_ = 5.0;
  double ambiguity_relative_fitness_gap_ = 0.05, ambiguity_overlap_gap_ = 0.02;
  double ambiguity_inlier_rmse_gap_m_ = 0.02;
  // request_mutex_: a failed/active relocation cannot be cleared by tracking.
  bool relocation_blocked_ = false;
  // state_mutex_: pair stamp belongs to matcher, observation/commit and
  // effective TF time are independent; both use the request -> state lock order.
  std::optional<int64_t> last_localization_pair_stamp_;
  lio_timing::CorrectionTiming correction_timing_;
  double tf_max_odom_age_s_ = 0.30, tf_max_correction_age_s_ = 0.0;
  double correction_warn_age_s_ = 2.0;
  std::string correction_status_;
  double max_alignment_translation_,max_alignment_angle_;
  double search_xy_ = 2.0, search_step_ = 1.0, search_yaw_deg_ = 15.0, search_yaw_step_deg_ = 15.0;
  double local_search_xy_ = 0.5, local_search_step_ = 0.5;
  double local_search_yaw_deg_ = 5.0, local_search_yaw_step_deg_ = 5.0;
  struct MappingClick {
    size_t id;
    int64_t stamp, deadline;
    Pose base;
    const char *waiting;
  };
  std::optional<MappingClick> mapping_click_;
  bool search_pending_ = false;
  std::optional<NdtResult> search_pending_result_;
  double ray_max_length_, ray_step_ratio_, ray_endpoint_margin_ratio_, ndt_overlap_distance_;
  double registration_source_voxel_size_;
  double registration_target_voxel_size_;
  double incremental_map_voxel_size_;
  double prior_geometry_voxel_size_;
  double keyframe_voxel_size_;
  double loop_closure_voxel_size_;
  double evidence_voxel_size_;
  double raycast_source_voxel_size_;
  double output_map_voxel_size_;

  bool static_map_use_dda_ = true;
  double mapping_preview_period_s_ = 3.0;
  int mapping_preview_max_points_ = 50000;
  std::atomic<bool> mapping_preview_stopping_{false}, mapping_saving_{false};
  std::atomic<uint64_t> mapping_preview_epoch_{0};
  std::condition_variable mapping_preview_cv_;
  std::thread mapping_preview_thread_;
  struct RegistrationSnapshot { uint64_t epoch; size_t frame_count; Cloud::Ptr cloud; };
  std::optional<RegistrationSnapshot> pending_mapping_registration_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr mapping_cloud_pub_;
  int static_min_hit_frames_,old_clear_min_free_frames_;
  Eigen::Vector3d sensor_origin_in_imu_ = Eigen::Vector3d::Zero();
  Pose base_from_imu_ = Pose::Identity();
  bool have_sensor_transforms_ = false;
  int loop_min_separation_;
  std::map<int64_t,nav_msgs::msg::Odometry> odoms_;
  std::map<int64_t,Pose> odom_history_;
  std::map<int64_t,sensor_msgs::msg::PointCloud2> clouds_;
  using Timer = BackendStatistics::Timer;
  BackendStatistics stats_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
  size_t pending_peak_ = 0, evicted_ = 0;
  std::mutex state_mutex_;
  std::mutex request_mutex_;
  std::mutex pair_mutex_;
  std::mutex odom_state_mutex_;
  std::mutex work_mutex_;
  std::condition_variable work_cv_;
  std::deque<WorkerCommand> work_queue_;
  std::thread worker_thread_;
  std::atomic<bool> worker_stopping_{false};
  size_t worker_dropped_frames_ = 0;
  std::atomic<uint64_t> relocation_generation_{0};
  std::atomic<uint64_t> map_generation_{0};
  std::optional<ActiveRequest> active_request_;
  MatcherContext matcher_context_;
  uint64_t correction_generation_ = 0;
  rclcpp::CallbackGroup::SharedPtr save_group_;
  incremental_map::MapConfig incremental_config_;
  incremental_map::EvidenceConfig incremental_evidence_;
  std::unique_ptr<incremental_map::IncrementalMapper> incremental_mapper_;
  fs::path incremental_cache_root_;
  std::optional<Eigen::Vector3d> incremental_crop_center_; // worker-owned
  incremental_map::TargetSnapshotState incremental_target_state_; // worker-owned
  incremental_map::TargetSnapshotState incremental_reported_target_; // state_mutex_, last evaluated target
  std::optional<Pose> last_incremental_keyframe_;
  int64_t last_incremental_pair_stamp_ = 0, last_incremental_keyframe_stamp_ = 0;
  double incremental_preview_period_s_ = 1.0, incremental_keyframe_period_s_ = 2.0;
  double incremental_target_refresh_period_s_ = 1.0;
  double incremental_ndt_period_s_=0.5;
  incremental_map::DriftConfig incremental_drift_cfg_;
  incremental_map::DriftBudget incremental_drift_; // state_mutex_
  std::string incremental_last_promotion_="none";
  double incremental_lio_max_position_std_m_=0.25,incremental_lio_max_angle_std_rad_=0.15;
  double incremental_lio_min_geometry_ratio_=0.01;
  std::mutex incremental_mutex_,incremental_quality_mutex_;
  std::condition_variable incremental_cv_,incremental_quality_cv_;
  std::optional<WorkItem> incremental_pending_;
  std::map<int64_t,bool> incremental_quality_;
  std::thread incremental_thread_;
  std::optional<Pose> incremental_risk_raw_;
  int64_t incremental_anchor_stamp_=0,incremental_published_stamp_=0,incremental_last_ndt_start_ns_=0;
  size_t incremental_promoted_=0;
  std::string incremental_lio_state_="waiting_initialpose";
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr incremental_quality_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr tentative_cloud_pub_;
  std::string incremental_write_state_ = "waiting_initialpose";
  bool incremental_cache_fault_ = false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr incremental_status_pub_;
  std::vector<Keyframe> keyframes_;
  uint64_t keyframe_candidates_ = 0;
  uint64_t keyframe_candidates_rejected_ = 0;
  uint64_t keyframes_selected_ = 0;
  Cloud::Ptr target_, prior_geometry_;
  Cloud::Ptr registration_map_;
  std::optional<Pose> latest_raw_,map_to_odom_,candidate_map_to_odom_;
  std::optional<Pose> initialpose_clicked_base_;
  std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> pending_initialpose_;
  std::optional<std::string> map_convention_,map_id_,coordinate_datum_;
  builtin_interfaces::msg::Time latest_raw_stamp_;
  builtin_interfaces::msg::Time last_paired_stamp_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::QoS cloud_qos_{rclcpp::SensorDataQoS()};
  rclcpp::TimerBase::SharedPtr cloud_watchdog_;
  bool cloud_seen_ = false;
  int cloud_resubscribe_attempts_ = 0;
  size_t odom_count_ = 0;
  std::optional<std::chrono::steady_clock::time_point> first_odom_wall_;
  std::chrono::steady_clock::time_point last_odom_wall_{};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_grid_;
  uint64_t live_grid_receive_sequence_ = 0;
  int64_t live_grid_receive_ros_ns_ = 0;
  int64_t live_grid_receive_monotonic_ns_ = 0;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr correction_pub_;
  rclcpp::Publisher<nav2_msgs::msg::LocalizationCorrection>::SharedPtr localization_correction_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr correction_status_pub_;
  uint64_t localization_correction_epoch_{0};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr static_map_diagnostics_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr optimize_srv_,reload_srv_,clear_localization_srv_;
  // Last member: worker destructor runs before TF buffer / publishers owned by Backend.
  std::unique_ptr<lio_logging::DebugStream> debug_stream_;
  std::unique_ptr<OnlineDynamicDetector> online_dynamic_;
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {
    auto node = std::make_shared<Backend>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  }
  catch (const std::exception &e) { RCLCPP_FATAL(rclcpp::get_logger("lio_backend"),"%s",e.what()); rclcpp::shutdown(); return 1; }
  rclcpp::shutdown(); return 0;
}

