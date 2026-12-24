// Copyright 2026 outdoor_nav contributors. Apache-2.0
#include "nav2_navfn_planner/omni_astar.hpp"
#include "nav2_navfn_planner/road_network.hpp"
#include <mutex>
#include <stdexcept>
#include "nav2_core/global_planner.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_navfn_planner
{
class OmniAStarPlanner : public nav2_core::GlobalPlanner
{
public:
  explicit OmniAStarPlanner(bool road_mode = false) : road_mode_(road_mode) {}
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer>,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    node_ = parent;
    map_ = map;
    auto node = node_.lock();
    if (!node || !map_) {throw std::runtime_error("OmniAStar missing node or costmap");}
    auto param = [&](const std::string & key, auto & value) {
        nav2_util::declare_parameter_if_not_declared(
          node, name + "." + key, rclcpp::ParameterValue(value));
        node->get_parameter(name + "." + key, value);
      };
    param("min_translation_resolution", options_.min_translation_resolution);
    param("min_rotation_resolution", options_.min_rotation_resolution);
    param("coarse_resolution_ratio", options_.coarse_resolution_ratio);
    param("transition_coefficient", options_.transition_coefficient);
    param("analytic_max_length", options_.analytic_max_length);
    param("cost_penalty", options_.cost_weight);
    param("rotate_penalty", options_.rotate_weight);
    param("lateral_penalty", options_.lateral_weight);
    param("reverse_penalty", options_.reverse_weight);
    param("tolerance", options_.tolerance);
    param("max_planning_time", options_.max_seconds);
    param("max_iterations", options_.max_expansions);
    param("require_goal_heading", options_.require_goal_heading);
    param("allow_unknown", allow_unknown_);
    if (!options_.valid()) {throw std::invalid_argument("Invalid OmniAStar parameters");}
    if (road_mode_) {
      param("graph_file", graph_file_);
      road::load(graph_file_);
    }
  }
  void activate() override {}
  void deactivate() override {}
  void cleanup() override {map_.reset();}

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override
  {
    nav_msgs::msg::Path path;
    auto node = node_.lock();
    if (!node || !map_) {return path;}
    const auto began = omni::Clock::now();
    path.header.frame_id = map_->getGlobalFrameID();
    path.header.stamp = node->now();
    if (start.header.frame_id != path.header.frame_id ||
      goal.header.frame_id != path.header.frame_id) {return path;}
    auto * map = map_->getCostmap();
    const auto toPose = [](const geometry_msgs::msg::Pose & p) {
        const auto & q = p.orientation;
        const double n = q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z;
        const double yaw = std::isfinite(n) && n > 1e-12 ?
          std::atan2(2.*(q.w*q.z+q.x*q.y),n-2.*(q.y*q.y+q.z*q.z)) :
          std::numeric_limits<double>::quiet_NaN();
        return omni::Pose{p.position.x,p.position.y,yaw};
      };
    const auto dimensions = [&] {
        double a=0., b=0.;
        const auto fp=map_->getRobotFootprint();
        if (fp.size()<3) {return std::make_pair(0.,0.);}
        for (const auto & p:fp) {
          if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return std::make_pair(0.,0.);}
          a=std::max(a,std::abs(p.x)); b=std::max(b,std::abs(p.y));
        }
        return std::make_pair(a,b);
      };
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
    const auto width=map->getSizeInCellsX(), height=map->getSizeInCellsY();
    if (!width || !height || width>static_cast<unsigned>(std::numeric_limits<int>::max()/2) ||
      height>static_cast<unsigned>(std::numeric_limits<int>::max()/2)) {return path;}
    const auto dims=dimensions();
    if (!(dims.first>0. && dims.second>0.)) {return path;}
    std::vector<unsigned char> snapshot(map->getCharMap(),
      map->getCharMap()+static_cast<std::size_t>(width)*height);
    sweep::Grid grid{snapshot.data(),static_cast<int>(width),static_cast<int>(height),
      map->getOriginX(),map->getOriginY(),map->getResolution(),allow_unknown_};
    lock.unlock();
    omni::Result result;
    try {
      if (road_mode_) {
        result=road::plan(road::load(graph_file_),grid,toPose(start.pose),toPose(goal.pose),
          dims.first,dims.second,options_);
      } else {
        result=omni::plan(grid,toPose(start.pose),toPose(goal.pose),dims.first,dims.second,options_);
      }
    } catch (const std::exception & e) {
      if (!road_mode_) {throw;}
      RCLCPP_ERROR(node->get_logger(),"[ROAD_NETWORK] %s",e.what());
      return path;
    }
    lock.lock();
    if (width!=map->getSizeInCellsX() || height!=map->getSizeInCellsY() ||
      grid.ox!=map->getOriginX() || grid.oy!=map->getOriginY() ||
      grid.res!=map->getResolution() || dims!=dimensions())
    {
      RCLCPP_WARN(node->get_logger(),"[%s] geometry changed during search",road_mode_ ? "ROAD_NETWORK" : "OMNI_ASTAR");
      return path;
    }
    grid.data=map->getCharMap();
    if (!result.path.empty() && !omni::validPath(grid,result.path,dims.first,dims.second)) {
      result.path.clear();result.reason="live_map_collision";
    }
    lock.unlock();
    for (const auto & p:result.path) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header=path.header;
      pose.pose.position.x=p.x;pose.pose.position.y=p.y;
      pose.pose.orientation=nav2_util::geometry_utils::orientationAroundZAxis(p.yaw);
      path.poses.push_back(pose);
    }
    RCLCPP_INFO(node->get_logger(),
      "[%s] result=%s expanded=%d coarse=%d fine=%d poses=%zu cost=%.3f elapsed_ms=%.2f",
      road_mode_ ? "ROAD_NETWORK" : "OMNI_ASTAR",result.reason,result.expanded,result.coarse_expanded,result.fine_expanded,path.poses.size(),result.cost,
      std::chrono::duration<double,std::milli>(omni::Clock::now()-began).count());
    return path;
  }

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  omni::Options options_;
  bool allow_unknown_{true};
  bool road_mode_{false};
  std::string graph_file_;
};

class RoadNetworkPlanner : public OmniAStarPlanner
{
public:
  RoadNetworkPlanner() : OmniAStarPlanner(true) {}
};
}  // namespace nav2_navfn_planner
PLUGINLIB_EXPORT_CLASS(nav2_navfn_planner::OmniAStarPlanner, nav2_core::GlobalPlanner)
PLUGINLIB_EXPORT_CLASS(nav2_navfn_planner::RoadNetworkPlanner, nav2_core::GlobalPlanner)
