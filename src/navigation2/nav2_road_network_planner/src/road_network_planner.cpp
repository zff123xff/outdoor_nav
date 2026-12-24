// Copyright 2026 outdoor_nav contributors. Apache-2.0
#include "nav2_road_network_planner/road_network.hpp"
#include "nav2_omni_astar_planner/se2_planner.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_road_network_planner
{
namespace omni = nav2_omni_astar_planner::omni;

class RoadNetworkPlanner : public nav2_omni_astar_planner::SE2Planner
{
public:
  RoadNetworkPlanner() : SE2Planner("ROAD_NETWORK", true) {}

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    SE2Planner::configure(parent,name,tf,map);
    auto node=parent.lock();
    nav2_util::declare_parameter_if_not_declared(
      node,name + ".graph_file",rclcpp::ParameterValue(graph_file_));
    node->get_parameter(name + ".graph_file",graph_file_);
    road::load(graph_file_);
  }

protected:
  omni::Result solve(
    const omni::Grid & grid, omni::Pose start, omni::Pose goal,
    double a, double b, const omni::Options & options) override
  {
    return road::plan(road::load(graph_file_),grid,start,goal,a,b,options);
  }

private:
  std::string graph_file_;
};
}  // namespace nav2_road_network_planner
PLUGINLIB_EXPORT_CLASS(nav2_road_network_planner::RoadNetworkPlanner, nav2_core::GlobalPlanner)
