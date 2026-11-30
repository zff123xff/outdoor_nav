#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/point_tests.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class OccupancyGridNode : public rclcpp::Node {
 public:
  OccupancyGridNode() : Node("slam_occupancy_grid") {
    resolution_ = declare_parameter<double>("resolution", 0.1);
    width_ = static_cast<uint32_t>(declare_parameter<int>("width", 400));
    height_ = static_cast<uint32_t>(declare_parameter<int>("height", 400));
    origin_x_ = declare_parameter<double>("origin_x", -20.0);
    origin_y_ = declare_parameter<double>("origin_y", -20.0);
    z_min_ = declare_parameter<double>("z_min", 0.10);
    z_max_ = declare_parameter<double>("z_max", 2.0);
    require_correction_ = declare_parameter<bool>("require_correction", false);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    const auto cloud_topic = declare_parameter<std::string>("cloud_topic", "cloud_registered");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "Odometry");
    const auto correction_topic = declare_parameter<std::string>("correction_topic", "map_to_odom");
    const auto map_topic = declare_parameter<std::string>("map_topic", "slam/occupancy_grid");
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "slam/map_pose");
    if (resolution_ <= 0.0 || width_ == 0 || height_ == 0 || width_ * static_cast<uint64_t>(height_) > 4000000)
      throw std::runtime_error("invalid occupancy grid size/resolution");
    log_odds_.assign(static_cast<size_t>(width_) * height_, 0.0f);
    observed_.assign(log_odds_.size(), false);
    auto map_qos = rclcpp::QoS(1).reliable().transient_local();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic, map_qos);
    pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(pose_topic, rclcpp::QoS(10));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic, rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { odom_ = *msg; have_odom_ = true; });
    correction_sub_ = create_subscription<geometry_msgs::msg::TransformStamped>(correction_topic, rclcpp::QoS(10),
      [this](geometry_msgs::msg::TransformStamped::ConstSharedPtr msg) {
        correction_.translation() = Eigen::Vector3d(msg->transform.translation.x, msg->transform.translation.y, msg->transform.translation.z);
        correction_.linear() = Eigen::Quaterniond(msg->transform.rotation.w, msg->transform.rotation.x,
          msg->transform.rotation.y, msg->transform.rotation.z).normalized().toRotationMatrix();
        have_correction_ = true;
      });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(cloud_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { on_cloud(*msg); });
    correction_.setIdentity();
    RCLCPP_INFO(get_logger(), "publishing live 2D occupancy grid on %s", map_topic.c_str());
  }

 private:
  bool cell(double x, double y, int &cx, int &cy) const {
    cx = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    cy = static_cast<int>(std::floor((y - origin_y_) / resolution_));
    return cx >= 0 && cy >= 0 && cx < static_cast<int>(width_) && cy < static_cast<int>(height_);
  }
  size_t index(int x, int y) const { return static_cast<size_t>(y) * width_ + static_cast<size_t>(x); }
  void update_ray(int x0, int y0, int x1, int y1) {
    int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy, x = x0, y = y0;
    for (;;) {
      const bool endpoint = x == x1 && y == y1;
      const size_t i = index(x, y);
      observed_[i] = true;
      log_odds_[i] = std::clamp(log_odds_[i] + (endpoint ? 2.0f : -0.35f), -5.0f, 5.0f);
      if (endpoint) break;
      const int e2 = 2 * err;
      if (e2 >= dy) { err += dy; x += sx; }
      if (e2 <= dx) { err += dx; y += sy; }
      if (x < 0 || y < 0 || x >= static_cast<int>(width_) || y >= static_cast<int>(height_)) break;
    }
  }
  void on_cloud(const sensor_msgs::msg::PointCloud2 &msg) {
    if (!have_odom_) return;
    if (require_correction_ && !have_correction_) return;
    pcl::PointCloud<pcl::PointXYZI> cloud;
    try { pcl::fromROSMsg(msg, cloud); } catch (...) { return; }
    Eigen::Quaterniond oq(odom_.pose.pose.orientation.w, odom_.pose.pose.orientation.x,
                          odom_.pose.pose.orientation.y, odom_.pose.pose.orientation.z);
    if (oq.norm() < 0.5 || !oq.coeffs().allFinite()) return;
    Eigen::Isometry3d body = Eigen::Isometry3d::Identity();
    body.linear() = oq.normalized().toRotationMatrix();
    body.translation() = Eigen::Vector3d(odom_.pose.pose.position.x, odom_.pose.pose.position.y, odom_.pose.pose.position.z);
    const Eigen::Isometry3d map_body = (have_correction_ ? correction_ : Eigen::Isometry3d::Identity()) * body;
    map_body_cache_ = map_body;
    int sx, sy;
    if (!cell(map_body.translation().x(), map_body.translation().y(), sx, sy)) return;
    for (const auto &p : cloud.points) {
      if (!pcl::isFinite(p)) continue;
      Eigen::Vector3d point(p.x, p.y, p.z);
      if (msg.header.frame_id == odom_.child_frame_id) point = body * point;
      if (have_correction_) point = correction_ * point;
      const Eigen::Vector3d relative = point - map_body.translation();
      const double height = relative.z();
      if (height < z_min_ || height > z_max_) continue;
      int ex, ey;
      if (cell(point.x(), point.y(), ex, ey)) update_ray(sx, sy, ex, ey);
    }
    publish(msg.header.stamp);
  }
  void publish(const builtin_interfaces::msg::Time &stamp) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = stamp; grid.header.frame_id = map_frame_;
    grid.info.map_load_time = stamp; grid.info.resolution = static_cast<float>(resolution_);
    grid.info.width = width_; grid.info.height = height_;
    grid.info.origin.position.x = origin_x_; grid.info.origin.position.y = origin_y_;
    grid.info.origin.orientation.w = 1.0;
    grid.data.resize(log_odds_.size());
    for (size_t i = 0; i < log_odds_.size(); ++i) {
      if (!observed_[i]) grid.data[i] = -1;
      else if (log_odds_[i] > 0.3f) grid.data[i] = 100;
      else if (log_odds_[i] < -0.3f) grid.data[i] = 0;
      else grid.data[i] = 50;
    }
    map_pub_->publish(grid);
    nav_msgs::msg::Odometry pose = odom_;
    pose.header = grid.header; pose.child_frame_id = "base_link";
    pose.pose.pose.position.x = map_body_cache_.translation().x();
    pose.pose.pose.position.y = map_body_cache_.translation().y();
    pose.pose.pose.position.z = map_body_cache_.translation().z();
    Eigen::Quaterniond q(map_body_cache_.linear());
    pose.pose.pose.orientation.x = q.x(); pose.pose.pose.orientation.y = q.y();
    pose.pose.pose.orientation.z = q.z(); pose.pose.pose.orientation.w = q.w();
    pose_pub_->publish(pose);
  }

  double resolution_, origin_x_, origin_y_, z_min_, z_max_;
  uint32_t width_, height_;
  std::string map_frame_;
  bool have_odom_ = false, have_correction_ = false, require_correction_ = false;
  nav_msgs::msg::Odometry odom_;
  Eigen::Isometry3d correction_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d map_body_cache_ = Eigen::Isometry3d::Identity();
  std::vector<float> log_odds_;
  std::vector<bool> observed_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr correction_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pose_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OccupancyGridNode>());
  rclcpp::shutdown();
  return 0;
}
