#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <iomanip>
#include <iterator>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/common/point_tests.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace {

Eigen::Isometry3d transform_from_msg(const geometry_msgs::msg::Transform &transform) {
  Eigen::Quaterniond q(transform.rotation.w, transform.rotation.x,
                       transform.rotation.y, transform.rotation.z);
  if (!std::isfinite(q.norm()) || q.norm() < 0.5) {
    throw std::runtime_error("invalid TF quaternion");
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = q.normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(
      transform.translation.x, transform.translation.y, transform.translation.z);
  if (!result.matrix().allFinite()) throw std::runtime_error("nonfinite TF transform");
  return result;
}

}  // namespace

class OccupancyGridNode : public rclcpp::Node {
 public:
  OccupancyGridNode() : Node("slam_occupancy_grid") {
    resolution_ = declare_parameter<double>("resolution", 0.1);
    const int width = declare_parameter<int>("width", 400);
    const int height = declare_parameter<int>("height", 400);
    origin_x_ = declare_parameter<double>("origin_x", -20.0);
    origin_y_ = declare_parameter<double>("origin_y", -20.0);
    z_min_ = declare_parameter<double>("z_min", 0.10);
    z_max_ = declare_parameter<double>("z_max", 2.0);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "livox_frame");
    const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "cloud_registered_body");
    const auto map_topic = declare_parameter<std::string>("map_topic", "slam/occupancy_grid");
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "slam/map_pose");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "Odometry");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    const auto ray_diagnostics_topic = declare_parameter<std::string>(
        "ray_diagnostics_topic", "slam/occupancy_grid_ray_diagnostics");
    declare_parameter<bool>("diagnostics_enabled", false);
    const auto diagnostics_topic = declare_parameter<std::string>(
        "diagnostics_topic", "slam/occupancy_grid_diagnostics");
    const int capacity = declare_parameter<int>("tf_queue_capacity", 30);
    tf_wait_timeout_ = std::chrono::milliseconds(declare_parameter<int>("tf_wait_timeout_ms", 750));
    max_cloud_age_s_ = declare_parameter<double>("max_cloud_age_s", 2.0);
    max_future_stamp_s_ = declare_parameter<double>("max_future_stamp_s", 0.10);
    clock_rollback_s_ = declare_parameter<double>("clock_rollback_s", 0.5);
    correction_reset_translation_m_ = declare_parameter<double>("correction_reset_translation_m", 0.25);
    correction_reset_rotation_deg_ = declare_parameter<double>("correction_reset_rotation_deg", 5.0);
    protect_occupied_ = declare_parameter<bool>("protect_occupied_from_free_rays", true);
    const auto positive = [](double v) { return std::isfinite(v) && v > 0.0; };
    if (!positive(resolution_) || resolution_ > std::numeric_limits<float>::max() ||
        resolution_ < std::numeric_limits<float>::min() || width <= 0 || height <= 0 ||
        static_cast<uint64_t>(width) * height > 4000000 || !std::isfinite(origin_x_) ||
        !std::isfinite(origin_y_) || !std::isfinite(z_min_) || !std::isfinite(z_max_) || z_min_ >= z_max_ ||
        map_frame_.empty() || base_frame_.empty() || lidar_frame_.empty() || odom_frame_.empty())
      throw std::runtime_error("invalid occupancy grid size, resolution, height range or frames");
    if (capacity <= 0 || capacity > 1000 || tf_wait_timeout_.count() <= 0 ||
        tf_wait_timeout_.count() > 60000 || !positive(max_cloud_age_s_) ||
        !std::isfinite(max_future_stamp_s_) || max_future_stamp_s_ < 0.0 ||
        !positive(clock_rollback_s_) || !positive(correction_reset_translation_m_) ||
        !positive(correction_reset_rotation_deg_) || correction_reset_rotation_deg_ >= 180.0)
      throw std::runtime_error("invalid TF queue, time or correction reset settings");
    width_ = static_cast<uint32_t>(width);
    height_ = static_cast<uint32_t>(height);
    queue_capacity_ = static_cast<size_t>(capacity);
    log_odds_.assign(static_cast<size_t>(width_) * height_, 0.0f);
    observed_.assign(log_odds_.size(), false);
    frame_evidence_.assign(log_odds_.size(), 0);
    auto map_qos = rclcpp::QoS(1).reliable().transient_local();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic, map_qos);
    pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(pose_topic, rclcpp::QoS(10));
    diagnostics_pub_ = create_publisher<std_msgs::msg::String>(diagnostics_topic, 10);
    ray_diagnostics_pub_ = create_publisher<std_msgs::msg::String>(ray_diagnostics_topic, 10);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_cloud(std::move(msg)); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          if (!refresh_clock_epoch()) return;
          const int64_t stamp = stamp_ns(msg->header.stamp);
          if (!stamp_fresh(stamp)) return;
          odometry_stamps_[stamp] = stamp;
          while (odometry_stamps_.size() > 500) odometry_stamps_.erase(odometry_stamps_.begin());
        });
    queue_timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { drain_queue(); });
    diagnostics_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_diagnostics(); });
    RCLCPP_INFO(get_logger(),
        "projecting point clouds using exact message-time TF into %s; queue=%zu, TF wait=%ld ms, publishing %s",
        map_frame_.c_str(), queue_capacity_, static_cast<long>(tf_wait_timeout_.count()), map_topic.c_str());
  }

 private:
  bool cell(double x, double y, int &cx, int &cy) const {
    const double gx = std::floor((x - origin_x_) / resolution_);
    const double gy = std::floor((y - origin_y_) / resolution_);
    if (!std::isfinite(gx) || !std::isfinite(gy) || gx < 0 || gy < 0 || gx >= width_ || gy >= height_) return false;
    cx = static_cast<int>(gx); cy = static_cast<int>(gy);
    return true;
  }
  size_t index(int x, int y) const {
    return static_cast<size_t>(y) * width_ + static_cast<size_t>(x);
  }
  struct FrameStats {
    uint64_t finite_points = 0;
    uint64_t nonfinite_points = 0;
    uint64_t below_height_points = 0;
    uint64_t above_height_points = 0;
    uint64_t height_accepted_points = 0;
    uint64_t endpoints_in_grid = 0;
    uint64_t endpoints_outside_grid = 0;
    uint64_t free_cell_updates = 0;
    uint64_t hit_cell_updates = 0;
    uint64_t protected_occupied_cells = 0;
    Eigen::Vector3d endpoint_min = Eigen::Vector3d::Constant(
        std::numeric_limits<double>::infinity());
    Eigen::Vector3d endpoint_max = Eigen::Vector3d::Constant(
        -std::numeric_limits<double>::infinity());
  };

  // Only collect evidence here. Within a frame hits dominate free rays;
  // the number or ordering of points cannot change the per-cell update.
  void update_ray(int x0, int y0, int x1, int y1) {
    int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy, x = x0, y = y0;
    for (;;) {
      const bool endpoint = x == x1 && y == y1;
      const size_t i = index(x, y);
      if (frame_evidence_[i] == 0) touched_cells_.push_back(i);
      frame_evidence_[i] = std::max<uint8_t>(frame_evidence_[i], endpoint ? 2 : 1);
      if (endpoint) break;
      const int e2 = 2 * err;
      if (e2 >= dy) { err += dy; x += sx; }
      if (e2 <= dx) { err += dx; y += sy; }
      if (x < 0 || y < 0 || x >= static_cast<int>(width_) || y >= static_cast<int>(height_)) break;
    }
  }
  void clear_frame_evidence() {
    for (size_t i : touched_cells_) frame_evidence_[i] = 0;
    touched_cells_.clear();
  }
  void apply_frame_evidence(FrameStats *stats) {
    for (size_t i : touched_cells_) {
      const bool hit = frame_evidence_[i] == 2;
      // A 3D beam may pass above an existing 2D obstacle. By default retain
      // occupied cells across frames in this static mapping grid; dynamic
      // obstacle clearing belongs to the local costmap.
      if (!hit && protect_occupied_ && observed_[i] && log_odds_[i] > 0.3f) {
        if (stats) ++stats->protected_occupied_cells;
        continue;
      }
      observed_[i] = true;
      // A new hit must not remain free because of accumulated free history.
      if (hit) log_odds_[i] = std::max(2.0f, std::min(5.0f, log_odds_[i] + 2.0f));
      else log_odds_[i] = std::max(-5.0f, log_odds_[i] - 0.35f);
      if (stats) {
        if (hit) ++stats->hit_cell_updates;
        else ++stats->free_cell_updates;
      }
    }
    clear_frame_evidence();
  }
  void reset_accumulated_grid() {
    std::fill(log_odds_.begin(), log_odds_.end(), 0.0f);
    std::fill(observed_.begin(), observed_.end(), false);
    clear_frame_evidence();
    map_epoch_correction_.reset();
    map_epoch_start_.reset();
    ++grid_epoch_;
  }
  bool stamp_fresh(int64_t stamp) const {
    const int64_t current = now().nanoseconds();
    if (stamp <= 0 || current <= 0) return false;
    const long double age = (static_cast<long double>(current) - stamp) * 1e-9L;
    return age <= max_cloud_age_s_ && age >= -max_future_stamp_s_;
  }
  bool refresh_clock_epoch() {
    const auto stamp = now();
    const int64_t current = stamp.nanoseconds();
    if (current <= 0) return false;
    if (last_clock_ns_ > 0 && (static_cast<long double>(last_clock_ns_) - current) * 1e-9L > clock_rollback_s_) {
      pending_.clear();
      odometry_stamps_.clear();
      last_processed_cloud_stamp_ns_ = 0;
      reset_accumulated_grid();
      ++clock_reset_count_;
      RCLCPP_WARN(get_logger(), "[GRID_CLOCK_RESET] epoch=%llu; old grid and pending scans discarded",
          static_cast<unsigned long long>(grid_epoch_));
      // Invalidate the latched old geometry; never publish a fabricated pose.
      publish_grid(static_cast<builtin_interfaces::msg::Time>(stamp));
    }
    last_clock_ns_ = current;
    return true;
  }
  struct PendingCloud {
    sensor_msgs::msg::PointCloud2::ConstSharedPtr message;
    std::chrono::steady_clock::time_point arrival;
    std::chrono::steady_clock::time_point first_tf_wait;
    int64_t arrival_ros_ns = 0;
    uint64_t tf_retry_count = 0;
    bool counted_tf_wait = false;
  };

  void on_cloud(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    ++received_count_;
    if (!refresh_clock_epoch()) { ++invalid_count_; return; }
    if (!msg || msg->header.frame_id.empty() || stamp_ns(msg->header.stamp) <= 0) {
      ++invalid_count_;
      if (diagnostics_enabled()) {
        std_msgs::msg::String diagnostic;
        std::ostringstream out;
        out << "{\"event\":\"occupancy_cloud_drop\",\"drop_reason\":\"invalid_cloud_header\""
            << ",\"cloud_stamp_ns\":"
            << (msg ? std::to_string(stamp_ns(msg->header.stamp)) : "null")
            << ",\"cloud_frame\":\""
            << (msg ? json_escape(msg->header.frame_id) : std::string())
            << "\",\"drop_ros_ns\":" << now().nanoseconds()
            << ",\"drop_monotonic_ns\":" << monotonic_now_ns() << '}';
        diagnostic.data = out.str();
        ray_diagnostics_pub_->publish(diagnostic);
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "discarding point cloud with an empty frame_id or zero/invalid stamp");
      return;
    }
    const int64_t stamp = stamp_ns(msg->header.stamp);
    if (last_processed_cloud_stamp_ns_ > 0 && stamp <= last_processed_cloud_stamp_ns_) {
      ++out_of_order_count_; return;
    }
    if (!stamp_fresh(stamp)) { ++stale_count_; return; }
    const auto arrival = std::chrono::steady_clock::now();
    const int64_t arrival_ros_ns = now().nanoseconds();
    if (pending_.find(stamp) == pending_.end()) {
      pending_.emplace(stamp, PendingCloud{std::move(msg), arrival, arrival,
                                           arrival_ros_ns, 0, false});
    } else {
      // Duplicate samples at the same timestamp cannot both be represented by
      // TF2's time key. Keep the latest message while retaining the first
      // arrival time so duplicate traffic cannot extend its lifetime forever.
      pending_[stamp].message = std::move(msg);
    }
    while (pending_.size() > queue_capacity_) {
      if (diagnostics_enabled()) {
        publish_drop_diagnostic(*pending_.begin()->second.message, "tf_queue_overflow",
                                pending_.begin()->second, "occupancy_tf_queue");
      }
      pending_.erase(pending_.begin());
      ++queue_overflow_count_;
    }
  }

  static int64_t stamp_ns(const builtin_interfaces::msg::Time &stamp) {
    return int64_t(stamp.sec) * 1000000000LL + stamp.nanosec;
  }

  static int64_t monotonic_now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  static double elapsed_ms(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count();
  }

  static std::string json_escape(const std::string &value) {
    std::ostringstream out;
    for (const unsigned char ch : value) {
      if (ch == '"' || ch == '\\') out << '\\' << static_cast<char>(ch);
      else if (ch == '\n') out << "\\n";
      else if (ch == '\r') out << "\\r";
      else if (ch == '\t') out << "\\t";
      else if (ch >= 0x20) out << static_cast<char>(ch);
    }
    return out.str();
  }

  bool diagnostics_enabled() const {
    return get_parameter("diagnostics_enabled").as_bool();
  }

  void publish_drop_diagnostic(const sensor_msgs::msg::PointCloud2 &msg,
                               const char *reason, const PendingCloud &pending,
                               const std::string &detail) {
    if (!diagnostics_enabled()) return;
    std_msgs::msg::String diagnostic;
    std::ostringstream out;
    out << "{\"event\":\"occupancy_cloud_drop\",\"drop_reason\":\"" << reason
        << "\",\"detail\":\"" << json_escape(detail)
        << "\",\"cloud_stamp_ns\":" << stamp_ns(msg.header.stamp)
        << ",\"cloud_frame\":\"" << json_escape(msg.header.frame_id)
        << "\",\"message_receive_ros_ns\":" << pending.arrival_ros_ns
        << ",\"message_receive_monotonic_ns\":"
        << std::chrono::duration_cast<std::chrono::nanoseconds>(
               pending.arrival.time_since_epoch()).count()
        << ",\"tf_retry_count\":" << pending.tf_retry_count
        << ",\"queue_depth_at_drop\":" << pending_.size()
        << ",\"drop_ros_ns\":" << now().nanoseconds()
        << ",\"drop_monotonic_ns\":" << monotonic_now_ns() << '}';
    diagnostic.data = out.str();
    ray_diagnostics_pub_->publish(diagnostic);
  }

  bool transforms_ready(const sensor_msgs::msg::PointCloud2 &msg) {
    const rclcpp::Time stamp(msg.header.stamp);
    const auto tf_stamp = tf2_ros::fromRclcpp(stamp);
    std::string error;
    // Use BufferCore's exact-time, no-timeout overload. The rclcpp overload
    // takes a timeout and warns/requires a dedicated TF thread even when that
    // timeout is zero; this node deliberately shares its single executor.
    return tf_buffer_->canTransform(map_frame_, odom_frame_, tf_stamp, &error) &&
           tf_buffer_->canTransform(map_frame_, msg.header.frame_id, tf_stamp, &error) &&
           tf_buffer_->canTransform(map_frame_, base_frame_, tf_stamp, &error) &&
           tf_buffer_->canTransform(map_frame_, lidar_frame_, tf_stamp, &error);
  }

  void drain_queue() {
    if (!refresh_clock_epoch()) return;
    // Order within the queue is insufficient: enforce a global processed stamp
    // watermark too. No callback waits synchronously for TF.
    while (!pending_.empty()) {
      auto it = pending_.begin();
      const auto now = std::chrono::steady_clock::now();
      if (last_processed_cloud_stamp_ns_ > 0 && it->first <= last_processed_cloud_stamp_ns_) {
        publish_drop_diagnostic(*it->second.message, "out_of_order_or_duplicate", it->second, "processed_stamp_watermark");
        pending_.erase(it); ++out_of_order_count_; continue;
      }
      if (!stamp_fresh(it->first)) {
        publish_drop_diagnostic(*it->second.message, "stale_or_future_stamp", it->second, "message_time_freshness");
        pending_.erase(it); ++stale_count_; continue;
      }
      const auto age = now - it->second.arrival;
      if (age > tf_wait_timeout_) {
        if (diagnostics_enabled()) {
          publish_drop_diagnostic(*it->second.message, "tf_wait_timeout", it->second,
                                  "exact_stamp_tf_unavailable_until_deadline");
        }
        pending_.erase(it);
        ++tf_timeout_count_;
        continue;
      }
      try {
        if (!transforms_ready(*it->second.message)) {
          ++it->second.tf_retry_count;
          if (!it->second.counted_tf_wait) {
            it->second.counted_tf_wait = true;
            it->second.first_tf_wait = now;
            ++tf_wait_count_;
          }
          break;
        }
        process_cloud(*it->second.message, it->second);
        last_processed_cloud_stamp_ns_ = it->first;
        pending_.erase(it);
        ++processed_count_;
      } catch (const tf2::TransformException &error) {
        // The buffer may change between canTransform and lookupTransform.
        // Retain the sample and retry until its bounded deadline.
        ++it->second.tf_retry_count;
        if (!it->second.counted_tf_wait) {
          it->second.counted_tf_wait = true;
          it->second.first_tf_wait = now;
          ++tf_wait_count_;
        }
        if (diagnostics_enabled() && it->second.tf_retry_count == 1) {
          publish_drop_diagnostic(*it->second.message, "tf_lookup_exception_first_failure",
                                  it->second, error.what());
        }
        break;
      } catch (const std::exception &error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "discarding invalid cloud or transform: %s", error.what());
        if (diagnostics_enabled()) {
          publish_drop_diagnostic(*it->second.message, "invalid_cloud_or_transform",
                                  it->second, error.what());
        }
        pending_.erase(it);
        ++invalid_count_;
      }
    }
  }

  void process_cloud(const sensor_msgs::msg::PointCloud2 &msg, const PendingCloud &pending) {
    const auto processingStart = std::chrono::steady_clock::now();
    const bool collectDiagnostics = diagnostics_enabled();
    const rclcpp::Time stamp(msg.header.stamp);
    const auto tf_stamp = tf2_ros::fromRclcpp(stamp);
      auto lookupStart = std::chrono::steady_clock::now();
      const auto map_from_cloud_msg = tf_buffer_->lookupTransform(
          map_frame_, msg.header.frame_id, tf_stamp);
      const double cloudTfMs = elapsed_ms(lookupStart);
      lookupStart = std::chrono::steady_clock::now();
      const auto map_from_base_msg = tf_buffer_->lookupTransform(
          map_frame_, base_frame_, tf_stamp);
      const double baseTfMs = elapsed_ms(lookupStart);
      lookupStart = std::chrono::steady_clock::now();
      const auto map_from_lidar_msg = tf_buffer_->lookupTransform(
          map_frame_, lidar_frame_, tf_stamp);
      const double lidarTfMs = elapsed_ms(lookupStart);
      const Eigen::Isometry3d map_from_cloud = transform_from_msg(map_from_cloud_msg.transform);
      const Eigen::Isometry3d map_from_base = transform_from_msg(map_from_base_msg.transform);
      const Eigen::Isometry3d map_from_lidar = transform_from_msg(map_from_lidar_msg.transform);
      FrameStats stats;
      // Read the parameter per scan so the diagnostic recorder can enable it
      // for a capture session and restore it without restarting the node.
      FrameStats *stats_ptr = collectDiagnostics ? &stats : nullptr;
      // Use the same exact observation stamp for the correction epoch check.
      // Never use the latest TF as a substitute for historical geometry.
      std::optional<geometry_msgs::msg::TransformStamped> map_from_odom_msg =
          tf_buffer_->lookupTransform(map_frame_, odom_frame_, tf_stamp);
      const Eigen::Isometry3d map_from_odom = transform_from_msg(map_from_odom_msg->transform);
      const bool new_epoch = !map_epoch_correction_;
      if (!new_epoch) {
        const Eigen::Isometry3d delta = map_from_odom * map_epoch_correction_->inverse();
        const double translation = (map_from_base.translation() -
            delta.inverse() * map_from_base.translation()).norm();
        const double rotation_deg = Eigen::AngleAxisd(delta.rotation()).angle() * 180.0 / std::acos(-1.0);
        if (translation > correction_reset_translation_m_ || rotation_deg > correction_reset_rotation_deg_) {
          reset_accumulated_grid();
          ++correction_reset_count_;
          RCLCPP_WARN(get_logger(), "[GRID_CORRECTION_RESET] epoch=%llu translation_m=%.3f rotation_deg=%.3f; historical grid discarded, not reprojected",
              static_cast<unsigned long long>(grid_epoch_), translation, rotation_deg);
        }
      }
      if (!map_epoch_correction_) map_epoch_correction_ = map_from_odom;
      clear_frame_evidence();
      std::optional<geometry_msgs::msg::TransformStamped> odom_from_base_msg;
      double extraTfMs = 0.0;
      if (collectDiagnostics) {
        const auto extraStart = std::chrono::steady_clock::now();
        try { odom_from_base_msg = tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf_stamp); }
        catch (const tf2::TransformException &) {}
        extraTfMs = elapsed_ms(extraStart);
      }

      pcl::PointCloud<pcl::PointXYZI> cloud;
      pcl::fromROSMsg(msg, cloud);
      const Eigen::Vector3d sensor_origin_map = map_from_lidar.translation();
      int sx, sy;
      if (!cell(sensor_origin_map.x(), sensor_origin_map.y(), sx, sy)) {
        const auto gridUpdateStart = std::chrono::steady_clock::now();
        publish(msg.header.stamp, map_from_base);
        if (stats_ptr) publish_ray_diagnostics(msg, pending, map_from_cloud_msg,
            map_from_base_msg, map_from_lidar_msg, map_from_odom_msg,
            odom_from_base_msg, sensor_origin_map, false, stats,
            cloudTfMs, baseTfMs, lidarTfMs, extraTfMs, elapsed_ms(gridUpdateStart), processingStart,
            "sensor_origin_outside_grid");
        return;
      }
      const Eigen::Isometry3d base_from_map = map_from_base.inverse();
      const auto gridUpdateStart = std::chrono::steady_clock::now();
      for (const auto &p : cloud.points) {
        if (!pcl::isFinite(p)) {
          if (stats_ptr) ++stats.nonfinite_points;
          continue;
        }
        if (stats_ptr) ++stats.finite_points;
        const Eigen::Vector3d point_map = map_from_cloud * Eigen::Vector3d(p.x, p.y, p.z);
        const Eigen::Vector3d point_base = base_from_map * point_map;
        if (!point_map.allFinite() || !point_base.allFinite()) continue;
        if (point_base.z() < z_min_) {
          if (stats_ptr) ++stats.below_height_points;
          continue;
        }
        if (point_base.z() > z_max_) {
          if (stats_ptr) ++stats.above_height_points;
          continue;
        }
        if (stats_ptr) {
          ++stats.height_accepted_points;
          stats.endpoint_min = stats.endpoint_min.cwiseMin(point_map);
          stats.endpoint_max = stats.endpoint_max.cwiseMax(point_map);
        }
        int ex, ey;
        if (cell(point_map.x(), point_map.y(), ex, ey)) {
          if (stats_ptr) ++stats.endpoints_in_grid;
          update_ray(sx, sy, ex, ey);
        } else if (stats_ptr) {
          ++stats.endpoints_outside_grid;
        }
      }
      apply_frame_evidence(stats_ptr);
      publish(msg.header.stamp, map_from_base);
      if (stats_ptr) publish_ray_diagnostics(msg, pending, map_from_cloud_msg,
          map_from_base_msg, map_from_lidar_msg, map_from_odom_msg,
          odom_from_base_msg, sensor_origin_map, true, stats,
          cloudTfMs, baseTfMs, lidarTfMs, extraTfMs, elapsed_ms(gridUpdateStart),
          processingStart, "processed");
  }

  static void append_tf(std::ostringstream &out, const char *name,
                        const geometry_msgs::msg::TransformStamped &tf,
                        int64_t query_stamp_ns) {
    out << ",\"" << name << "\":{\"target_frame\":\"" << json_escape(tf.header.frame_id)
        << "\",\"source_frame\":\"" << json_escape(tf.child_frame_id)
        << "\",\"query_stamp_ns\":" << query_stamp_ns
        << ",\"returned_stamp_ns\":" << stamp_ns(tf.header.stamp)
        << ",\"returned_stamp_covers_interpolation_samples\":false,\"translation_xyz\":["
        << tf.transform.translation.x << ',' << tf.transform.translation.y << ','
        << tf.transform.translation.z << "],\"rotation_xyzw\":["
        << tf.transform.rotation.x << ',' << tf.transform.rotation.y << ','
        << tf.transform.rotation.z << ',' << tf.transform.rotation.w << "]}";
  }

  void publish_ray_diagnostics(
      const sensor_msgs::msg::PointCloud2 &msg,
      const PendingCloud &pending,
      const geometry_msgs::msg::TransformStamped &map_from_cloud,
      const geometry_msgs::msg::TransformStamped &map_from_base,
      const geometry_msgs::msg::TransformStamped &map_from_lidar,
      const std::optional<geometry_msgs::msg::TransformStamped> &map_from_odom,
      const std::optional<geometry_msgs::msg::TransformStamped> &odom_from_base,
      const Eigen::Vector3d &sensor_origin_map, bool sensor_origin_in_grid,
      const FrameStats &stats,
      double cloud_tf_ms, double base_tf_ms, double lidar_tf_ms, double extra_tf_ms,
      double grid_update_ms,
      std::chrono::steady_clock::time_point processing_start,
      const char *processing_result) {
    std_msgs::msg::String diagnostic;
    std::ostringstream out;
    out << std::setprecision(12);
    const int64_t cloud_stamp_ns = stamp_ns(msg.header.stamp);
    int64_t associated_odom_stamp_ns = 0;
    int64_t nearest_odom_delta_ns = std::numeric_limits<int64_t>::max();
    auto odom_it = odometry_stamps_.lower_bound(cloud_stamp_ns);
    if (odom_it != odometry_stamps_.end()) {
      associated_odom_stamp_ns = odom_it->first;
      nearest_odom_delta_ns = std::llabs(odom_it->first - cloud_stamp_ns);
    }
    if (odom_it != odometry_stamps_.begin()) {
      const auto prior = std::prev(odom_it);
      const int64_t delta = std::llabs(prior->first - cloud_stamp_ns);
      if (delta < nearest_odom_delta_ns) {
        associated_odom_stamp_ns = prior->first;
        nearest_odom_delta_ns = delta;
      }
    }
    const bool time_rollback = last_processed_cloud_stamp_ns_ > 0 &&
        cloud_stamp_ns < last_processed_cloud_stamp_ns_;
    out << "{\"event\":\"occupancy_grid_frame\",\"processing_result\":\""
        << processing_result << "\",\"cloud_stamp_ns\":" << cloud_stamp_ns
        << ",\"cloud_frame\":\"" << json_escape(msg.header.frame_id)
        << "\",\"message_receive_ros_ns\":" << pending.arrival_ros_ns
        << ",\"message_receive_monotonic_ns\":"
        << std::chrono::duration_cast<std::chrono::nanoseconds>(
               pending.arrival.time_since_epoch()).count()
        << ",\"processing_ros_ns\":" << now().nanoseconds()
        << ",\"processing_monotonic_ns\":" << monotonic_now_ns()
        << ",\"associated_odom_stamp_ns\":";
    if (associated_odom_stamp_ns == 0) out << "null";
    else out << associated_odom_stamp_ns;
    out << ",\"cloud_minus_nearest_odom_ns\":";
    if (associated_odom_stamp_ns == 0) out << "null";
    else out << cloud_stamp_ns - associated_odom_stamp_ns;
    out << ",\"odom_match_exact\":"
        << (associated_odom_stamp_ns == cloud_stamp_ns ? "true" : "false")
        << ",\"tf_query_target_frame\":\"" << json_escape(map_frame_)
        << "\",\"tf_query_source_frame\":\"" << json_escape(msg.header.frame_id)
        << "\",\"tf_query_stamp_ns\":" << cloud_stamp_ns
        << ",\"tf_latest_query_used\":false"
        << ",\"tf_time_rollback\":" << (time_rollback ? "true" : "false")
        << ",\"queue_wait_ms\":"
        << std::chrono::duration<double, std::milli>(processing_start - pending.arrival).count()
        << ",\"tf_wait_ms\":";
    if (pending.counted_tf_wait)
      out << std::chrono::duration<double, std::milli>(processing_start - pending.first_tf_wait).count();
    else out << 0.0;
    out << ",\"tf_retry_count\":" << pending.tf_retry_count
        << ",\"tf_lookup_map_from_cloud_ms\":" << cloud_tf_ms
        << ",\"tf_lookup_map_from_base_ms\":" << base_tf_ms
        << ",\"tf_lookup_map_from_lidar_ms\":" << lidar_tf_ms
        << ",\"diagnostic_extra_tf_lookup_ms\":" << extra_tf_ms
        << ",\"grid_update_duration_ms\":" << grid_update_ms
        << ",\"input_point_count\":" << static_cast<uint64_t>(msg.width) * msg.height
        << ",\"processing_result_detail\":\"" << processing_result << "\""
        << ",\"endpoint_source\":\"PointCloud2 xyz transformed at message stamp\""
        << ",\"sensor_origin_source\":\"exact-time TF map<-lidar_frame\""
        << ",\"sensor_origin_map_xyz\":[" << sensor_origin_map.x() << ','
        << sensor_origin_map.y() << ',' << sensor_origin_map.z() << ']'
        << ",\"sensor_origin_in_grid\":" << (sensor_origin_in_grid ? "true" : "false")
        << ",\"point_filter_applied\":" << (sensor_origin_in_grid ? "true" : "false")
        << ",\"ray_tracing_applied\":" << (sensor_origin_in_grid ? "true" : "false")
        << ",\"height_filter_frame\":\"" << json_escape(base_frame_)
        << "\",\"height_filter_z_min_m\":" << z_min_
        << ",\"height_filter_z_max_m\":" << z_max_
        << ",\"finite_points\":" << stats.finite_points
        << ",\"nonfinite_points\":" << stats.nonfinite_points
        << ",\"below_height_points\":" << stats.below_height_points
        << ",\"above_height_points\":" << stats.above_height_points
        << ",\"height_accepted_points\":" << stats.height_accepted_points
        << ",\"points_with_rays_applied\":" << stats.endpoints_in_grid
        << ",\"endpoints_outside_grid\":" << stats.endpoints_outside_grid
        << ",\"grid_free_cell_update_operations\":" << stats.free_cell_updates
        << ",\"grid_hit_cell_update_operations\":" << stats.hit_cell_updates
        << ",\"grid_update_sequence\":" << grid_update_sequence_
        << ",\"grid_epoch\":" << grid_epoch_
        << ",\"protected_occupied_cells\":" << stats.protected_occupied_cells
        << ",\"grid_update_semantics\":\"per_frame_hit_priority_unique_cell_evidence_snapshot\""
        << ",\"grid_frame\":\"" << json_escape(map_frame_)
        << "\",\"grid_resolution_m\":" << resolution_
        << ",\"grid_width_cells\":" << width_
        << ",\"grid_height_cells\":" << height_
        << ",\"grid_origin_xyz\":[" << origin_x_ << ',' << origin_y_ << ",0]"
        << ",\"grid_origin_orientation_xyzw\":[0,0,0,1]"
        << ",\"map_message_stamp_ns\":" << cloud_stamp_ns
        << ",\"map_pose_stamp_ns\":" << cloud_stamp_ns
        << ",\"point_processing_and_publish_ms\":" << elapsed_ms(processing_start);
    if (stats.height_accepted_points > 0) {
      out << ",\"height_accepted_endpoint_min_map_xyz\":["
          << stats.endpoint_min.x() << ',' << stats.endpoint_min.y() << ','
          << stats.endpoint_min.z() << ']'
          << ",\"height_accepted_endpoint_max_map_xyz\":["
          << stats.endpoint_max.x() << ',' << stats.endpoint_max.y() << ','
          << stats.endpoint_max.z() << ']';
    }
    if (map_from_odom) append_tf(out, "tf_map_from_odom", *map_from_odom, cloud_stamp_ns);
    else out << ",\"tf_map_from_odom\":null";
    if (odom_from_base) append_tf(out, "tf_odom_from_base", *odom_from_base, cloud_stamp_ns);
    else out << ",\"tf_odom_from_base\":null";
    append_tf(out, "tf_map_from_cloud", map_from_cloud, cloud_stamp_ns);
    append_tf(out, "tf_map_from_base", map_from_base, cloud_stamp_ns);
    append_tf(out, "tf_map_from_lidar", map_from_lidar, cloud_stamp_ns);
    out << '}';
    diagnostic.data = out.str();
    ray_diagnostics_pub_->publish(diagnostic);
  }

  void publish_diagnostics() {
    std_msgs::msg::String status;
    std::ostringstream out;
    out << "received=" << received_count_ << " processed=" << processed_count_
        << " tf_waits=" << tf_wait_count_ << " tf_timeout_drops=" << tf_timeout_count_
        << " queue_overflow_drops=" << queue_overflow_count_ << " invalid_drops=" << invalid_count_
        << " out_of_order_drops=" << out_of_order_count_ << " stale_drops=" << stale_count_
        << " grid_epoch=" << grid_epoch_ << " correction_resets=" << correction_reset_count_
        << " clock_resets=" << clock_reset_count_ << " queue_depth=" << pending_.size();
    status.data = out.str();
    diagnostics_pub_->publish(status);
  }
  void publish_grid(const builtin_interfaces::msg::Time &stamp) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = stamp;
    grid.header.frame_id = map_frame_;
    if (!map_epoch_start_) map_epoch_start_ = stamp;
    grid.info.map_load_time = *map_epoch_start_;
    grid.info.resolution = static_cast<float>(resolution_);
    grid.info.width = width_;
    grid.info.height = height_;
    grid.info.origin.position.x = origin_x_;
    grid.info.origin.position.y = origin_y_;
    grid.info.origin.orientation.w = 1.0;
    ++grid_update_sequence_;
    grid.data.resize(log_odds_.size());
    for (size_t i = 0; i < log_odds_.size(); ++i) {
      if (!observed_[i]) grid.data[i] = -1;
      else if (log_odds_[i] > 0.3f) grid.data[i] = 100;
      else if (log_odds_[i] < -0.3f) grid.data[i] = 0;
      else grid.data[i] = 50;
    }
    map_pub_->publish(grid);
  }
  void publish(const builtin_interfaces::msg::Time &stamp, const Eigen::Isometry3d &map_from_base) {
    publish_grid(stamp);
    nav_msgs::msg::Odometry pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = map_frame_;
    pose.child_frame_id = base_frame_;
    Eigen::Quaterniond q(map_from_base.linear());
    pose.pose.pose.position.x = map_from_base.translation().x();
    pose.pose.pose.position.y = map_from_base.translation().y();
    pose.pose.pose.position.z = map_from_base.translation().z();
    pose.pose.pose.orientation.x = q.x();
    pose.pose.pose.orientation.y = q.y();
    pose.pose.pose.orientation.z = q.z();
    pose.pose.pose.orientation.w = q.w();
    pose_pub_->publish(pose);
  }

  double resolution_, origin_x_, origin_y_, z_min_, z_max_;
  uint32_t width_, height_;
  std::string map_frame_, odom_frame_, base_frame_, lidar_frame_;
  std::vector<float> log_odds_;
  std::vector<bool> observed_;
  std::vector<uint8_t> frame_evidence_;
  std::vector<size_t> touched_cells_;
  bool protect_occupied_ = true;
  double max_cloud_age_s_ = 2.0, max_future_stamp_s_ = 0.10, clock_rollback_s_ = 0.5;
  double correction_reset_translation_m_ = 0.25, correction_reset_rotation_deg_ = 5.0;
  int64_t last_clock_ns_ = 0;
  std::optional<Eigen::Isometry3d> map_epoch_correction_;
  std::optional<builtin_interfaces::msg::Time> map_epoch_start_;
  uint64_t grid_epoch_ = 0, correction_reset_count_ = 0, clock_reset_count_ = 0;
  uint64_t out_of_order_count_ = 0, stale_count_ = 0;
  size_t queue_capacity_ = 30;
  std::chrono::milliseconds tf_wait_timeout_{750};
  std::map<int64_t, PendingCloud> pending_;
  std::map<int64_t, int64_t> odometry_stamps_;
  int64_t last_processed_cloud_stamp_ns_ = 0;
  uint64_t grid_update_sequence_ = 0;
  uint64_t received_count_ = 0, processed_count_ = 0, tf_wait_count_ = 0;
  uint64_t tf_timeout_count_ = 0, queue_overflow_count_ = 0, invalid_count_ = 0;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ray_diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr queue_timer_, diagnostics_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OccupancyGridNode>());
  rclcpp::shutdown();
  return 0;
}