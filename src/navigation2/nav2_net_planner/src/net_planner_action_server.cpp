// Copyright 2026
// Standalone ComputePathToPose action server: topology path using map->base_link TF.

#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_net_planner/path_dense_utils.hpp"
#include "nav2_net_planner/topo_map.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_util/node_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "std_msgs/msg/string.hpp"
#include <fmt/format.h>
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<ComputePathToPose>;

namespace nav2_net_planner
{

class NetPlannerActionServer : public rclcpp::Node
{
public:
  explicit NetPlannerActionServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp::Node("net_planner_action_server", options)
  {
    topo_map_path_ = declare_parameter<std::string>("topo_map_path", "");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    robot_base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_link");
    max_snap_distance_ = declare_parameter<double>("max_snap_distance", 15.0);
    transform_tolerance_ = declare_parameter<double>("transform_tolerance", 0.5);
    dense_path_step_ = declare_parameter<double>("dense_path_step", 0.1);
    max_dense_path_length_ = declare_parameter<double>("max_dense_path_length", 0.0);
    publish_planner_path_ = declare_parameter<bool>("publish_planner_path", true);
    planner_path_topic_ = declare_parameter<std::string>("planner_path_topic", "topology_plan");

    if (topo_map_path_.empty() || !topo_.loadTopoMap(topo_map_path_)) {
      RCLCPP_ERROR(get_logger(), "Failed to load topology: %s", topo_map_path_.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Loaded topology %s (%zu nodes)", topo_map_path_.c_str(), topo_.nodes.size());
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    action_server_ = rclcpp_action::create_server<ComputePathToPose>(
      this, "compute_path_to_pose",
      std::bind(&NetPlannerActionServer::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&NetPlannerActionServer::handleCancel, this, std::placeholders::_1),
      std::bind(&NetPlannerActionServer::handleAccepted, this, std::placeholders::_1));

    if (publish_planner_path_) {
      plan_pub_ = create_publisher<nav_msgs::msg::Path>(
        planner_path_topic_, rclcpp::QoS(1).transient_local());
      RCLCPP_INFO(
        get_logger(), "Publishing planner path for RViz on %s",
        plan_pub_->get_topic_name());
    }

    log_pub_ = create_publisher<std_msgs::msg::String>("log/event", 10);
  }

private:
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const ComputePathToPose::Goal> goal)
  {
    (void)goal;
    if (topo_.nodes.empty()) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<ServerGoalHandle> handle)
  {
    (void)handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<ServerGoalHandle> handle)
  {
    std::thread{std::bind(&NetPlannerActionServer::execute, this, handle)}.detach();
  }

  bool getRobotPose(geometry_msgs::msg::PoseStamped & out) const
  {
    geometry_msgs::msg::PoseStamped in;
    in.header.frame_id = robot_base_frame_;
    in.header.stamp.sec = 0;
    in.header.stamp.nanosec = 0u;
    in.pose.orientation.w = 1.0;
    try {
      tf_buffer_->transform(in, out, global_frame_, tf2::durationFromSec(transform_tolerance_));
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "TF %s->%s failed: %s", robot_base_frame_.c_str(), global_frame_.c_str(), e.what());
      return false;
    }
  }

  static nav_msgs::msg::Path buildPath(
    const TopoMap & topo,
    const std::vector<int> & node_ids,
    const std::string & frame_id,
    const rclcpp::Time & stamp,
    const geometry_msgs::msg::PoseStamped & goal,
    const std::unordered_map<int, TopoMap::Node> * node_overlay = nullptr)
  {
    nav_msgs::msg::Path path;
    path.header.frame_id = frame_id;
    path.header.stamp = stamp;

    std::unordered_map<int, TopoMap::Node> id2n;
    for (const auto & n : topo.nodes) {
      id2n[n.id] = n;
    }
    if (node_overlay) {
      for (const auto & kv : *node_overlay) {
        id2n[kv.first] = kv.second;
      }
    }

    for (size_t i = 0; i < node_ids.size(); ++i) {
      const auto it = id2n.find(node_ids[i]);
      if (it == id2n.end()) {
        continue;
      }
      const TopoMap::Node & nd = it->second;
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path.header;
      ps.pose.position.x = static_cast<double>(nd.x);
      ps.pose.position.y = static_cast<double>(nd.y);
      ps.pose.position.z = static_cast<double>(nd.z);

      double yaw = 0.0;
      if (i + 1 < node_ids.size()) {
        const auto itn = id2n.find(node_ids[i + 1]);
        if (itn != id2n.end()) {
          const double dx = static_cast<double>(itn->second.x - nd.x);
          const double dy = static_cast<double>(itn->second.y - nd.y);
          yaw = std::atan2(dy, dx);
        }
      } else {
        const double dx = goal.pose.position.x - static_cast<double>(nd.x);
        const double dy = goal.pose.position.y - static_cast<double>(nd.y);
        yaw = (dx * dx + dy * dy > 1e-6) ? std::atan2(dy, dx) : tf2::getYaw(goal.pose.orientation);
      }
      tf2::Quaternion q;
      q.setRPY(0, 0, yaw);
      ps.pose.orientation = tf2::toMsg(q);
      path.poses.push_back(ps);
    }
    return path;
  }

  static nav_msgs::msg::Path maybeDensify(
    const nav_msgs::msg::Path & sparse, double dense_path_step, double max_dense_path_length)
  {
    if (dense_path_step <= 0.0 || sparse.poses.size() < 2) {
      return sparse;
    }
    return densifyPolyline(sparse, dense_path_step, max_dense_path_length);
  }

  void execute(const std::shared_ptr<ServerGoalHandle> handle)
  {
    const auto goal = handle->get_goal();
    auto result = std::make_shared<ComputePathToPose::Result>();
    const auto t0 = get_clock()->now();

    (void)t0;

    geometry_msgs::msg::PoseStamped start = goal->start;
    if (!goal->use_start) {
      if (!getRobotPose(start)) {
        RCLCPP_WARN(
          get_logger(), "compute_path_to_pose: abort — TF %s→%s failed (cannot get robot pose)",
          robot_base_frame_.c_str(), global_frame_.c_str());
        result->path.header.frame_id = global_frame_;
        result->path.header.stamp = get_clock()->now();
        handle->abort(result);
        return;
      }
    }

    const auto & g = goal->goal;
    std::unordered_map<int, TopoMap::Node> extra_nodes;
    std::unordered_map<int, std::vector<std::pair<int, float>>> extra_adj;

    int start_id = 0;
    TopoMap::Node start_geom{};
    std::unordered_map<int, std::vector<std::pair<int, float>>> start_adj;
    if (!topo_.snapPointForPlanning(
        start.pose.position.x, start.pose.position.y, start.pose.position.z,
        max_snap_distance_, TopoMap::kSnapVirtualStartId, true, start_id, start_geom, start_adj))
    {
      RCLCPP_WARN(
        get_logger(),
        "compute_path_to_pose: abort — start not on graph within max_snap_distance %.2f m (node or edge)",
        max_snap_distance_);
      handle->abort(result);
      return;
    }
    for (const auto & kv : start_adj) {
      auto & dst = extra_adj[kv.first];
      dst.insert(dst.end(), kv.second.begin(), kv.second.end());
    }
    if (start_id == TopoMap::kSnapVirtualStartId) {
      extra_nodes[start_id] = start_geom;
    }

    int goal_id = 0;
    TopoMap::Node goal_geom{};
    std::unordered_map<int, std::vector<std::pair<int, float>>> goal_adj;
    if (!topo_.snapPointForPlanning(
        g.pose.position.x, g.pose.position.y, g.pose.position.z,
        max_snap_distance_, TopoMap::kSnapVirtualGoalId, false, goal_id, goal_geom, goal_adj))
    {
      RCLCPP_WARN(
        get_logger(),
        "compute_path_to_pose: abort — goal not on graph within max_snap_distance %.2f m (node or edge)",
        max_snap_distance_);
      handle->abort(result);
      return;
    }
    for (const auto & kv : goal_adj) {
      auto & dst = extra_adj[kv.first];
      dst.insert(dst.end(), kv.second.begin(), kv.second.end());
    }
    if (goal_id == TopoMap::kSnapVirtualGoalId) {
      extra_nodes[goal_id] = goal_geom;
    }

    const std::unordered_map<int, TopoMap::Node> * extra_nodes_ptr =
      extra_nodes.empty() ? nullptr : &extra_nodes;
    const std::unordered_map<int, std::vector<std::pair<int, float>>> * extra_adj_ptr =
      extra_adj.empty() ? nullptr : &extra_adj;
    const std::unordered_map<int, TopoMap::Node> * overlay =
      extra_nodes.empty() ? nullptr : &extra_nodes;

    std::vector<int> ids;
    if (start_id == goal_id) {
      ids = {start_id};
    } else {
      ids = topo_.astarExtended(start_id, goal_id, extra_nodes_ptr, extra_adj_ptr);
    }

    if (ids.empty()) {
      RCLCPP_WARN(
        get_logger(), "compute_path_to_pose: abort — no path from id %d to id %d", start_id, goal_id);
      handle->abort(result);
      return;
    }

    nav_msgs::msg::Path sparse =
      buildPath(topo_, ids, global_frame_, get_clock()->now(), g, overlay);
    result->path = maybeDensify(sparse, dense_path_step_, max_dense_path_length_);
    result->path.header.stamp = get_clock()->now();
    if (plan_pub_ && !result->path.poses.empty()) {
      plan_pub_->publish(result->path);
    }
    result->planning_time = static_cast<builtin_interfaces::msg::Duration>(get_clock()->now() - t0);
    handle->succeed(result);
  }

  TopoMap topo_;
  std::string topo_map_path_;
  std::string global_frame_;
  std::string robot_base_frame_;
  double max_snap_distance_;
  double transform_tolerance_;
  double dense_path_step_;
  double max_dense_path_length_;
  bool publish_planner_path_{true};
  std::string planner_path_topic_{"topology_plan"};
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr log_pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Server<ComputePathToPose>::SharedPtr action_server_;
};

}  // namespace nav2_net_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<nav2_net_planner::NetPlannerActionServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
