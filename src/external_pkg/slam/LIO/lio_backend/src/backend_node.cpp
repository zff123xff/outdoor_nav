#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>
#include <pcl_conversions/pcl_conversions.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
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
  Cloud::Ptr body;
  std::optional<Pose> map_match;
};

struct VoxelKey {
  int x, y, z;
  bool operator==(const VoxelKey &other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelHash {
  size_t operator()(const VoxelKey &v) const {
    size_t seed = std::hash<int>{}(v.x);
    seed ^= std::hash<int>{}(v.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= std::hash<int>{}(v.z) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;
  }
};

struct VoxelEvidence {
  bool old_static = false;
  Eigen::Vector3d old_sum = Eigen::Vector3d::Zero();
  double old_intensity_sum = 0;
  size_t old_count = 0;
  Eigen::Vector3d new_sum = Eigen::Vector3d::Zero();
  double intensity_sum = 0;
  size_t new_count = 0;
  size_t hit_frames = 0;
  size_t free_frames = 0;
};

struct StaticMapResult {
  Cloud::Ptr cloud = std::make_shared<Cloud>();
  size_t removed_old = 0;
  size_t added_new = 0;
  size_t excluded_new = 0;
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
 public:
  Backend() : Node("lio_backend") {
    mode_ = declare_parameter<std::string>("mode", "mapping");
    map_path_ = declare_parameter<std::string>("map_path", "");
    output_dir_ = declare_parameter<std::string>("output_dir", "");
    require_grid_export_ = declare_parameter<bool>("require_grid_export", false);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "camera_init");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "Odometry");
    cloud_topic_ = declare_parameter<std::string>("body_cloud_topic", "cloud_registered_body");
    keyframe_distance_ = declare_parameter<double>("keyframe_distance", 1.0);
    keyframe_angle_ = declare_parameter<double>("keyframe_angle", 0.25);
    loop_distance_ = declare_parameter<double>("loop_distance", 5.0);
    loop_min_separation_ = declare_parameter<int>("loop_min_separation", 30);
    ndt_resolution_ = declare_parameter<double>("ndt_resolution", 1.0);
    max_fitness_ = declare_parameter<double>("max_fitness", 1.5);
    max_alignment_translation_ = declare_parameter<double>("max_alignment_translation", 2.0);
    max_alignment_angle_ = declare_parameter<double>("max_alignment_angle", 0.6);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.3);
    static_min_hit_frames_ = declare_parameter<int>("static_min_hit_frames", 3);
    old_clear_min_free_frames_ = declare_parameter<int>("old_clear_min_free_frames", 5);
    ray_max_length_ = declare_parameter<double>("ray_max_length", 30.0);
    const auto sensor_origin = declare_parameter<std::vector<double>>(
        "sensor_origin_in_body", std::vector<double>{0.0, 0.0, 0.0});
    if (sensor_origin.size() != 3 || !std::all_of(sensor_origin.begin(), sensor_origin.end(),
        [](double value) { return std::isfinite(value); }))
      throw std::runtime_error("sensor_origin_in_body must be three finite coordinates");
    sensor_origin_in_body_ = Eigen::Vector3d(sensor_origin[0], sensor_origin[1], sensor_origin[2]);
    localization_radius_ = declare_parameter<double>("localization_radius", 20.0);
    if ((mode_ != "mapping" && mode_ != "localization") || keyframe_distance_ <= 0 ||
        keyframe_angle_ <= 0 || loop_distance_ <= 0 || loop_min_separation_ < 2 ||
        ndt_resolution_ <= 0 || max_fitness_ <= 0 || voxel_size_ <= 0 || localization_radius_ <= 0 ||
        max_alignment_translation_ <= 0 || max_alignment_angle_ <= 0 ||
        static_min_hit_frames_ < 2 || old_clear_min_free_frames_ < 2 || ray_max_length_ <= voxel_size_)
      throw std::runtime_error("invalid backend configuration");
    auto qos = rclcpp::SensorDataQoS();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic_, qos,
        [this](nav_msgs::msg::Odometry::SharedPtr m) { on_odom(*m); });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(cloud_topic_, qos,
        [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { on_cloud(*m); });
    grid_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "slam/occupancy_grid", rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) { latest_grid_ = std::move(m); });
    initial_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr m) { on_initial(*m); });
    localized_pub_ = create_publisher<nav_msgs::msg::Odometry>("localized_odom", 10);
    correction_pub_ = create_publisher<geometry_msgs::msg::TransformStamped>("map_to_odom", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("backend_status", rclcpp::QoS(1).transient_local());
    optimize_srv_ = create_service<std_srvs::srv::Trigger>("optimize_and_save_map",
        [this](std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response) { optimize_and_save(*response); });
    reload_srv_ = create_service<std_srvs::srv::Trigger>("reload_map",
        [this](std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response) { reload_map(*response); });
    if (!map_path_.empty() && !load_map())
      throw std::runtime_error("map_path was provided but map could not be loaded");
    publish_status(target_ ? "waiting_initialpose" : (mode_ == "mapping" ? "mapping_new" : "waiting_map"));
  }

 private:
  static int64_t stamp_ns(const builtin_interfaces::msg::Time &t) {
    return int64_t(t.sec) * 1000000000LL + t.nanosec;
  }
  void publish_status(const std::string &value) {
    std_msgs::msg::String m; m.data = value; status_pub_->publish(m);
  }
  void trim_pending() {
    while (odoms_.size() > 40) odoms_.erase(odoms_.begin());
    while (clouds_.size() > 40) clouds_.erase(clouds_.begin());
  }
  void on_odom(const nav_msgs::msg::Odometry &m) {
    if (m.header.frame_id != odom_frame_) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Unexpected odom frame: %s", m.header.frame_id.c_str()); return; }
    try { latest_raw_ = pose_from_msg(m.pose.pose); }
    catch (const std::exception &e) { RCLCPP_WARN(get_logger(), "Odom rejected: %s", e.what()); return; }
    odoms_[stamp_ns(m.header.stamp)] = m;
    const auto key = stamp_ns(m.header.stamp);
    if (clouds_.count(key)) consume(key);
    trim_pending();
  }
  void on_cloud(const sensor_msgs::msg::PointCloud2 &m) {
    clouds_[stamp_ns(m.header.stamp)] = m;
    const auto key = stamp_ns(m.header.stamp);
    if (odoms_.count(key)) consume(key);
    trim_pending();
  }
  void consume(int64_t key) {
    auto odom = odoms_.at(key); auto cloud_msg = clouds_.at(key);
    odoms_.erase(key); clouds_.erase(key);
    if (cloud_msg.header.frame_id != odom.child_frame_id) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Cloud/odom body frames differ: %s/%s", cloud_msg.header.frame_id.c_str(), odom.child_frame_id.c_str());
      return;
    }
    try {
      Pose raw = pose_from_msg(odom.pose.pose);
      auto body = std::make_shared<Cloud>(); pcl::fromROSMsg(cloud_msg, *body);
      if (body->size() < 30) return;
      body = downsample(body, float(voxel_size_));
      std::optional<Pose> map_match;
      if (target_) {
        if (!map_to_odom_) { publish_status("waiting_initialpose"); return; }
        Pose prior = *map_to_odom_ * raw;
        pcl::CropBox<pcl::PointXYZI> crop;
        crop.setInputCloud(registration_map_);
        const auto center = prior.translation().cast<float>();
        const float radius = float(localization_radius_);
        crop.setMin(Eigen::Vector4f(center.x()-radius,center.y()-radius,center.z()-radius,1));
        crop.setMax(Eigen::Vector4f(center.x()+radius,center.y()+radius,center.z()+radius,1));
        auto local_map = std::make_shared<Cloud>(); crop.filter(*local_map);
        map_match = align(body, local_map, prior);
        if (!map_match) { publish_status("localization_rejected"); return; }
        *map_to_odom_ = *map_match * raw.inverse();
        odom.header.frame_id = map_frame_;
        pose_to_msg(*map_match, odom.pose.pose);
        localized_pub_->publish(odom);
        geometry_msgs::msg::TransformStamped correction;
        correction.header = odom.header;
        correction.child_frame_id = odom_frame_;
        auto delta = *map_to_odom_;
        correction.transform.translation.x = delta.translation().x();
        correction.transform.translation.y = delta.translation().y();
        correction.transform.translation.z = delta.translation().z();
        Eigen::Quaterniond rotation(delta.rotation());
        correction.transform.rotation.x = rotation.x();
        correction.transform.rotation.y = rotation.y();
        correction.transform.rotation.z = rotation.z();
        correction.transform.rotation.w = rotation.w();
        correction_pub_->publish(correction);
        publish_status("localized");
      }
      if (mode_ == "mapping") {
        if (!keyframes_.empty()) {
          Pose d = keyframes_.back().raw.inverse() * raw;
          if (d.translation().norm() < keyframe_distance_ &&
              Eigen::AngleAxisd(d.rotation()).angle() < keyframe_angle_) return;
        }
        keyframes_.push_back({key, raw, map_match.value_or(raw), body, map_match});
        if (registration_map_) {
          Cloud transformed;
          pcl::transformPointCloud(*body, transformed, keyframes_.back().optimized.matrix().cast<float>());
          *registration_map_ += transformed;
          // Keep the incremental target bounded by occupied voxel density.
          if (keyframes_.size() % 10 == 0)
            registration_map_ = downsample(registration_map_, float(voxel_size_));
        }
      }
    } catch (const std::exception &e) { RCLCPP_WARN(get_logger(), "Frame rejected: %s", e.what()); }
  }
  std::optional<Pose> align(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target, const Pose &guess) {
    if (source->size() < 30 || target->size() < 100) return std::nullopt;
    pcl::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI> ndt;
    ndt.setResolution(ndt_resolution_); ndt.setStepSize(0.1); ndt.setTransformationEpsilon(0.01);
    ndt.setMaximumIterations(35); ndt.setInputSource(source); ndt.setInputTarget(target);
    Cloud aligned; ndt.align(aligned, guess.matrix().cast<float>());
    if (!ndt.hasConverged() || !std::isfinite(ndt.getFitnessScore()) || ndt.getFitnessScore() > max_fitness_) return std::nullopt;
    Pose result = Pose::Identity(); result.matrix() = ndt.getFinalTransformation().cast<double>();
    Pose delta = guess.inverse() * result;
    if (delta.translation().norm() > max_alignment_translation_ ||
        Eigen::AngleAxisd(delta.rotation()).angle() > max_alignment_angle_) return std::nullopt;
    return result;
  }
  void on_initial(const geometry_msgs::msg::PoseWithCovarianceStamped &m) {
    if (!target_) return;
    if (m.header.frame_id != map_frame_) return;
    if (!latest_raw_) { publish_status("waiting_odom"); return; }
    try { map_to_odom_ = pose_from_msg(m.pose.pose) * latest_raw_->inverse(); publish_status("initialpose_received"); }
    catch (const std::exception &e) { RCLCPP_WARN(get_logger(), "Initial pose rejected: %s", e.what()); }
  }
  bool load_map() {
    target_.reset(); registration_map_.reset(); map_to_odom_.reset();
    if (map_path_.empty()) return false;
    const auto metadata_path = fs::path(map_path_).parent_path() / "metadata.txt";
    if (fs::exists(metadata_path)) {
      std::ifstream metadata(metadata_path);
      std::string line;
      bool found_frame = false;
      while (std::getline(metadata, line)) {
        std::istringstream row(line);
        std::string key, value;
        row >> key >> value;
        if (key == "frame") { found_frame = true; if (value != map_frame_) return false; }
      }
      if (!found_frame) return false;
    }
    auto map = std::make_shared<Cloud>();
    if (pcl::io::loadPCDFile(map_path_, *map) != 0 || map->size() < 100) return false;
    target_ = downsample(map, float(voxel_size_));
    if (target_->size() < 100) { target_.reset(); return false; }
    registration_map_ = std::make_shared<Cloud>(*target_);
    publish_status("waiting_initialpose");
    return true;
  }
  void reload_map(std_srvs::srv::Trigger::Response &r) {
    if (mode_ != "localization") { r.message = "reload_map requires localization mode"; return; }
    map_path_ = get_parameter("map_path").as_string();
    r.success = load_map(); r.message = r.success ? "map loaded; send initialpose" : "map load failed";
    if (!r.success) publish_status("waiting_map");
  }
  VoxelKey voxel(const Eigen::Vector3d &p) const {
    return {int(std::floor(p.x() / voxel_size_)), int(std::floor(p.y() / voxel_size_)),
            int(std::floor(p.z() / voxel_size_))};
  }
  StaticMapResult build_static_map() const {
    std::unordered_map<VoxelKey, VoxelEvidence, VoxelHash> voxels;
    if (target_) {
      voxels.reserve(target_->size() + keyframes_.size() * 1000);
      for (const auto &point : *target_) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
        auto &v = voxels[voxel(Eigen::Vector3d(point.x, point.y, point.z))];
        v.old_static = true;
        v.old_sum += Eigen::Vector3d(point.x, point.y, point.z);
        v.old_intensity_sum += point.intensity;
        ++v.old_count;
      }
    }
    const double ray_step = voxel_size_ * 0.5;
    const double endpoint_margin = voxel_size_ * 1.5;
    for (const auto &kf : keyframes_) {
      std::unordered_set<VoxelKey, VoxelHash> hits;
      std::unordered_set<VoxelKey, VoxelHash> frees;
      const Eigen::Vector3d origin = kf.optimized * sensor_origin_in_body_;
      for (const auto &point : *kf.body) {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
        const Eigen::Vector3d world = kf.optimized * Eigen::Vector3d(point.x, point.y, point.z);
        const auto key = voxel(world);
        hits.insert(key);
        auto &v = voxels[key];
        v.new_sum += world;
        v.intensity_sum += point.intensity;
        ++v.new_count;
        const Eigen::Vector3d ray = world - origin;
        const double range = ray.norm();
        if (range <= endpoint_margin || range > ray_max_length_) continue;
        const Eigen::Vector3d direction = ray / range;
        for (double distance = ray_step; distance + endpoint_margin < range; distance += ray_step) {
          const auto crossed = voxel(origin + distance * direction);
          // Unknown empty voxels do not need storage for static-PCD export.
          if (voxels.find(crossed) != voxels.end()) frees.insert(crossed);
        }
      }
      for (const auto &key : hits) ++voxels[key].hit_frames;
      for (const auto &key : frees) {
        if (hits.find(key) == hits.end()) ++voxels[key].free_frames;
      }
    }
    StaticMapResult result;
    result.cloud->reserve(voxels.size());
    for (const auto &[key, v] : voxels) {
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
      const bool old_cleared = v.old_static &&
          v.free_frames >= size_t(old_clear_min_free_frames_) &&
          v.free_frames > 2 * v.hit_frames && !nearby_reobserved;
      const bool new_confirmed = v.new_count > 0 &&
          v.hit_frames >= size_t(static_min_hit_frames_) &&
          v.hit_frames >= 2 * v.free_frames;
      if (old_cleared) ++result.removed_old;
      pcl::PointXYZI point;
      if (v.old_static && !old_cleared) {
        const Eigen::Vector3d center = v.old_sum / double(v.old_count);
        point.x = float(center.x()); point.y = float(center.y()); point.z = float(center.z());
        point.intensity = float(v.old_intensity_sum / double(v.old_count));
      } else if (new_confirmed) {
        const Eigen::Vector3d center = v.new_sum / double(v.new_count);
        point.x = float(center.x()); point.y = float(center.y()); point.z = float(center.z());
        point.intensity = float(v.intensity_sum / double(v.new_count));
        ++result.added_new;
      } else {
        if (v.new_count > 0) ++result.excluded_new;
        continue;
      }
      result.cloud->push_back(point);
    }
    return result;
  }
  void optimize_and_save(std_srvs::srv::Trigger::Response &r) {
    if (mode_ != "mapping") { r.message = "requires mapping mode"; return; }
    if (output_dir_.empty() || keyframes_.size() < 3) { r.message = "output_dir required and at least three keyframes needed"; return; }
    const bool grid_ready = latest_grid_ && latest_grid_->header.frame_id == map_frame_ &&
        latest_grid_->info.width > 0 && latest_grid_->info.height > 0 &&
        std::isfinite(latest_grid_->info.resolution) && latest_grid_->info.resolution > 0 &&
        latest_grid_->data.size() == static_cast<size_t>(latest_grid_->info.width) * latest_grid_->info.height &&
        std::any_of(latest_grid_->data.begin(), latest_grid_->data.end(), [](int8_t value) { return value >= 0; });
    if (require_grid_export_ && !grid_ready) {
      r.message = "waiting for observed slam/occupancy_grid in map frame " + map_frame_;
      return;
    }
    std::vector<Edge> edges;
    for (size_t i=1;i<keyframes_.size();++i)
      edges.push_back({i-1, i, keyframes_[i-1].raw.inverse()*keyframes_[i].raw, 1.0});
    int loops = 0;
    for (size_t i=0;i+size_t(loop_min_separation_)<keyframes_.size();++i) {
      for (size_t j=i+loop_min_separation_;j<keyframes_.size();++j) {
        if ((keyframes_[i].optimized.translation()-keyframes_[j].optimized.translation()).head<2>().norm() > loop_distance_) continue;
        auto submap = std::make_shared<Cloud>();
        for (size_t k=(i>5?i-5:0);k<std::min(keyframes_.size(),i+6);++k) {
          Cloud transformed; pcl::transformPointCloud(*keyframes_[k].body, transformed, keyframes_[k].optimized.matrix().cast<float>());
          *submap += transformed;
        }
        submap = downsample(submap, float(voxel_size_));
        auto matched = align(keyframes_[j].body, submap, keyframes_[j].optimized);
        if (!matched) continue;
        Pose correction = keyframes_[j].optimized.inverse() * *matched;
        if (correction.translation().norm() > loop_distance_ || Eigen::AngleAxisd(correction.rotation()).angle() > 0.8) continue;
        edges.push_back({i, j, keyframes_[i].optimized.inverse()* *matched, 2.0});
        ++loops; j += 5;
      }
    }
    std::vector<std::array<double,3>> t(keyframes_.size());
    std::vector<std::array<double,4>> q(keyframes_.size());
    for (size_t i=0;i<keyframes_.size();++i) {
      auto p=keyframes_[i].optimized.translation(); Eigen::Quaterniond rot(keyframes_[i].optimized.rotation());
      t[i]={p.x(),p.y(),p.z()}; q[i]={rot.w(),rot.x(),rot.y(),rot.z()};
    }
    ceres::Problem problem;
    for (size_t i=0;i<q.size();++i) {
      problem.AddParameterBlock(t[i].data(), 3);
      problem.AddParameterBlock(q[i].data(), 4, new ceres::QuaternionParameterization());
    }
    problem.SetParameterBlockConstant(t[0].data()); problem.SetParameterBlockConstant(q[0].data());
    for (const auto &e: edges) {
      auto *cost=new ceres::AutoDiffCostFunction<EdgeCost,6,3,4,3,4>(new EdgeCost(e.relative,e.weight));
      problem.AddResidualBlock(cost, new ceres::CauchyLoss(1.0), t[e.i].data(),q[e.i].data(),t[e.j].data(),q[e.j].data());
    }
    for (size_t i=0;i<keyframes_.size();++i) {
      if (!keyframes_[i].map_match || i == 0) continue;
      auto *cost=new ceres::AutoDiffCostFunction<PriorCost,6,3,4>(new PriorCost(*keyframes_[i].map_match, 2.0));
      problem.AddResidualBlock(cost, new ceres::CauchyLoss(1.0), t[i].data(), q[i].data());
    }
    ceres::Solver::Options options; options.max_num_iterations=100; options.linear_solver_type=ceres::SPARSE_NORMAL_CHOLESKY;
    ceres::Solver::Summary summary; ceres::Solve(options,&problem,&summary);
    if (!summary.IsSolutionUsable()) { r.message="graph optimization failed: "+summary.BriefReport(); return; }
    for (size_t i=0;i<keyframes_.size();++i) {
      Pose p=Pose::Identity(); p.translation()=Eigen::Vector3d(t[i][0],t[i][1],t[i][2]);
      p.linear()=Eigen::Quaterniond(q[i][0],q[i][1],q[i][2],q[i][3]).normalized().toRotationMatrix();
      keyframes_[i].optimized=p;
    }
    const auto static_map = build_static_map();
    if (static_map.cloud->empty()) { r.message = "no confirmed static points to save"; return; }
    try {
      fs::create_directories(output_dir_);
      auto stamp = std::chrono::system_clock::now().time_since_epoch();
      const auto session_dir = fs::path(output_dir_)/("map_"+std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(stamp).count()));
      if (!fs::create_directory(session_dir)) throw std::runtime_error("map session directory already exists");
      const auto pcd=session_dir/"optimized_map.pcd";
      if (pcl::io::savePCDFileBinary(pcd.string(),*static_map.cloud)!=0) throw std::runtime_error("PCD write failed");
      if (grid_ready) save_occupancy_grid(*latest_grid_, session_dir);
      std::ofstream poses(session_dir/"optimized_poses.txt");
      if (!poses) throw std::runtime_error("pose file open failed");
      poses << "# stamp_ns x y z qx qy qz qw\n";
      for (const auto &kf:keyframes_) { Eigen::Quaterniond rot(kf.optimized.rotation()); auto p=kf.optimized.translation();
        poses << kf.stamp << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << rot.x() << ' ' << rot.y() << ' ' << rot.z() << ' ' << rot.w() << '\n'; }
      poses.close(); if (!poses) throw std::runtime_error("pose file write failed");
      std::ofstream metadata(session_dir/"metadata.txt");
      metadata << "frame " << map_frame_ << "\nsource_odom_frame " << odom_frame_
               << "\nparent_map " << (map_path_.empty() ? "none" : map_path_)
               << "\noccupancy_grid " << (grid_ready ? "map.yaml" : "none")
               << "\noccupancy_grid_source live_slam_occupancy_grid"
               << "\nkeyframes " << keyframes_.size() << "\nloop_edges " << loops
               << "\nstatic_voxels " << static_map.cloud->size()
               << "\nstatic_min_hit_frames " << static_min_hit_frames_
               << "\nold_clear_min_free_frames " << old_clear_min_free_frames_
               << "\nray_max_length " << ray_max_length_
               << "\nremoved_old_voxels " << static_map.removed_old
               << "\nadded_new_voxels " << static_map.added_new
               << "\nexcluded_new_voxels " << static_map.excluded_new << "\n";
      metadata.close(); if (!metadata) throw std::runtime_error("metadata write failed");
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
  std::string mode_,map_path_,output_dir_,map_frame_,odom_frame_,odom_topic_,cloud_topic_;
  bool require_grid_export_ = false;
  double keyframe_distance_,keyframe_angle_,loop_distance_,ndt_resolution_,max_fitness_,voxel_size_,localization_radius_;
  double max_alignment_translation_,max_alignment_angle_;
  double ray_max_length_;
  int static_min_hit_frames_,old_clear_min_free_frames_;
  Eigen::Vector3d sensor_origin_in_body_ = Eigen::Vector3d::Zero();
  int loop_min_separation_;
  std::map<int64_t,nav_msgs::msg::Odometry> odoms_;
  std::map<int64_t,sensor_msgs::msg::PointCloud2> clouds_;
  std::vector<Keyframe> keyframes_;
  Cloud::Ptr target_;
  Cloud::Ptr registration_map_;
  std::optional<Pose> latest_raw_,map_to_odom_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest_grid_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr localized_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr correction_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr optimize_srv_,reload_srv_;
};

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try { rclcpp::spin(std::make_shared<Backend>()); }
  catch (const std::exception &e) { RCLCPP_FATAL(rclcpp::get_logger("lio_backend"),"%s",e.what()); rclcpp::shutdown(); return 1; }
  rclcpp::shutdown(); return 0;
}
