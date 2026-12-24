// Copyright 2026 outdoor_nav contributors. Apache-2.0
#pragma once

#include "nav2_omni_astar_planner/omni_astar.hpp"
#include "nav2_core/global_planner.hpp"
#include <string>

namespace nav2_omni_astar_planner
{
// Owns the existing ROS parameter contract, costmap snapshot, swept live-map
// validation and Path conversion. Derived plugins select the search algorithm.
class SE2Planner : public nav2_core::GlobalPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override;
  void activate() override;
  void deactivate() override;
  void cleanup() override;
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

protected:
  explicit SE2Planner(const char * log_tag, bool catch_search_errors = false);
  virtual omni::Result solve(
    const omni::Grid & grid, omni::Pose start, omni::Pose goal,
    double a, double b, const omni::Options & options) = 0;

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  omni::Options options_;
  bool allow_unknown_{true};
  const char * log_tag_;
  bool catch_search_errors_;
};
}  // namespace nav2_omni_astar_planner
