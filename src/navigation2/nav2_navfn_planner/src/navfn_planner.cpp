// Copyright (c) 2018 Intel Corporation
// Copyright (c) 2018 Simbe Robotics
// Copyright (c) 2019 Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Navigation Strategy based on:
// Brock, O. and Oussama K. (1999). High-Speed Navigation Using
// the Global Dynamic Window Approach. IEEE.
// https://cs.stanford.edu/group/manips/publications/pdfs/Brock_1999_ICRA.pdf

// #define BENCHMARK_TESTING

#include "nav2_navfn_planner/navfn_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/duration.hpp"
#include "nav2_navfn_planner/navfn.hpp"
#include "nav2_util/rectangle_sweep.hpp"
#include "nav2_navfn_planner/temporary_block.hpp"
#include <stdexcept>
#include "nav2_util/costmap.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_costmap_2d/cost_values.hpp"

using namespace std::chrono_literals;
using namespace std::chrono;  // NOLINT
using nav2_util::declare_parameter_if_not_declared;
using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace nav2_navfn_planner
{
namespace sweep = nav2_util::sweep;

namespace
{
double poseYaw(const geometry_msgs::msg::Quaternion & q)
{
  const double n = q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
  if (!std::isfinite(n) || n < 1e-12) {return std::numeric_limits<double>::quiet_NaN();}
  return std::atan2(2.*(q.w*q.z + q.x*q.y), n - 2.*(q.y*q.y + q.z*q.z));
}

// Convert the exact footprint-check heading sequence into the published Path.
// The first physical pose and requested terminal orientation are retained.
bool orientGuide(
  const geometry_msgs::msg::Pose & start, double resolution, nav_msgs::msg::Path & path)
{
  if (path.poses.empty()) {return false;}
  std::vector<sweep::Pose> points;
  points.reserve(path.poses.size()+1);
  points.push_back({start.position.x,start.position.y,poseYaw(start.orientation)});
  for (const auto & p : path.poses) {
    points.push_back({p.pose.position.x,p.pose.position.y,poseYaw(p.pose.orientation)});
  }
  const auto oriented = sweep::tangentPath(points,resolution);
  if (oriented.empty()) {return false;}
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  poses.reserve(oriented.size());
  for (size_t i = 0; i < oriented.size(); ++i) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = oriented[i].x;
    pose.pose.position.y = oriented[i].y;
    pose.pose.position.z = i < 2 ? start.position.z :
      path.poses[std::min(i-2,path.poses.size()-1)].pose.position.z;
    pose.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(oriented[i].yaw);
    if (!poses.empty()) {
      const auto & prev = poses.back().pose;
      // Avoid redundant identical poses, but never remove same-XY turns.
      if (prev.position.x == pose.pose.position.x && prev.position.y == pose.pose.position.y &&
        prev.position.z == pose.pose.position.z &&
        prev.orientation == pose.pose.orientation) {continue;}
    }
    poses.push_back(pose);
  }
  path.poses = std::move(poses);
  return !path.poses.empty();
}
}  // namespace

NavfnPlanner::NavfnPlanner()
: tf_(nullptr), costmap_(nullptr)
{
}

NavfnPlanner::~NavfnPlanner()
{
  RCLCPP_INFO(
    logger_, "Destroying plugin %s of type NavfnPlanner",
    name_.c_str());
}

void
NavfnPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  tf_ = tf;
  name_ = name;
  footprint_source_ = costmap_ros;
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  node_ = parent;
  auto node = parent.lock();
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  RCLCPP_INFO(
    logger_, "Configuring plugin %s of type NavfnPlanner",
    name_.c_str());

  // Initialize parameters
  // Declare this plugin's parameters
  declare_parameter_if_not_declared(node, name + ".tolerance", rclcpp::ParameterValue(0.5));
  node->get_parameter(name + ".tolerance", tolerance_);
  declare_parameter_if_not_declared(node, name + ".use_astar", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".use_astar", use_astar_);
  declare_parameter_if_not_declared(node, name + ".allow_unknown", rclcpp::ParameterValue(true));
  node->get_parameter(name + ".allow_unknown", allow_unknown_);
  declare_parameter_if_not_declared(
    node, name + ".use_final_approach_orientation", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".use_final_approach_orientation", use_final_approach_orientation_);

  declare_parameter_if_not_declared(node, name + ".check_footprint", rclcpp::ParameterValue(false));
  declare_parameter_if_not_declared(node, name + ".footprint_retries", rclcpp::ParameterValue(2));
  node->get_parameter(name + ".check_footprint", check_footprint_);
  node->get_parameter(name + ".footprint_retries", footprint_retries_);
  declare_parameter_if_not_declared(node, name + ".footprint_block_radius", rclcpp::ParameterValue(0.30));
  node->get_parameter(name + ".footprint_block_radius", footprint_block_radius_);
  if (!std::isfinite(footprint_block_radius_) || footprint_block_radius_ < 0.) {
    throw std::invalid_argument("footprint_block_radius must be finite and nonnegative");
  }
  declare_parameter_if_not_declared(node, name + ".footprint_repeat_distance", rclcpp::ParameterValue(0.30));
  node->get_parameter(name + ".footprint_repeat_distance", footprint_repeat_distance_);
  if (!std::isfinite(footprint_repeat_distance_) || footprint_repeat_distance_ < 0.) {
    throw std::invalid_argument("footprint_repeat_distance must be finite and nonnegative");
  }
  if (footprint_retries_ < 0 || footprint_retries_ > 5) {
    throw std::invalid_argument("footprint_retries must be in [0,5]");
  }

  // Create a planner based on the new costmap size
  planner_ = std::make_unique<NavFn>(
    costmap_->getSizeInCellsX(),
    costmap_->getSizeInCellsY());
}

void
NavfnPlanner::activate()
{
  RCLCPP_INFO(
    logger_, "Activating plugin %s of type NavfnPlanner",
    name_.c_str());
  // Add callback for dynamic parameters
  auto node = node_.lock();
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&NavfnPlanner::dynamicParametersCallback, this, _1));
}

void
NavfnPlanner::deactivate()
{
  RCLCPP_INFO(
    logger_, "Deactivating plugin %s of type NavfnPlanner",
    name_.c_str());
  dyn_params_handler_.reset();
}

void
NavfnPlanner::cleanup()
{
  RCLCPP_INFO(
    logger_, "Cleaning up plugin %s of type NavfnPlanner",
    name_.c_str());
  planner_.reset();
}

nav_msgs::msg::Path NavfnPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
#ifdef BENCHMARK_TESTING
  steady_clock::time_point a = steady_clock::now();
#endif

  nav_msgs::msg::Path path;

  // Corner case of the start(x,y) = goal(x,y)
  if (start.pose.position.x == goal.pose.position.x &&
    start.pose.position.y == goal.pose.position.y)
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
    unsigned int mx, my;
    if (!std::isfinite(start.pose.position.x) || !std::isfinite(start.pose.position.y) ||
      !costmap_->worldToMap(start.pose.position.x, start.pose.position.y, mx, my))
    {
      RCLCPP_WARN(logger_, "[NAVFN_INVALID_START] unique pose outside costmap");
      return path;
    }
    if (costmap_->getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE) {
      RCLCPP_WARN(logger_, "Failed to create a unique pose path because of obstacles");
      return path;
    }
    path.header.stamp = clock_->now();
    path.header.frame_id = global_frame_;
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.z = 0.0;

    pose.pose = start.pose;
    // if we have a different start and goal orientation, set the unique path pose to the goal
    // orientation, unless use_final_approach_orientation=true where we need it to be the start
    // orientation to avoid movement from the local planner
    if (start.pose.orientation != goal.pose.orientation && !use_final_approach_orientation_) {
      pose.pose.orientation = goal.pose.orientation;
    }
    path.poses.push_back(pose);
    geometry_msgs::msg::Point conflict;
    if (check_footprint_ && !checkFootprint(start.pose, path, conflict)) {path.poses.clear();}
    return path;
  }

  std::vector<geometry_msgs::msg::Point> conflicts;
  for (int attempt = 0; attempt <= footprint_retries_; ++attempt) {
    if (!makePlan(start.pose, goal.pose, tolerance_, path, conflicts)) {
      path.poses.clear();
      RCLCPP_WARN(logger_, "%s: failed to create plan with tolerance %.2f.", name_.c_str(), tolerance_);
      break;
    }
    geometry_msgs::msg::Point conflict;
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> guard(*costmap_->getMutex());
    if (!orientGuide(start.pose, costmap_->getResolution(), path)) {
      path.poses.clear();
      RCLCPP_WARN(logger_, "[NAVFN_INVALID_GUIDE] cannot construct finite pose sequence");
      break;
    }
    if (!check_footprint_ || checkFootprint(start.pose, path, conflict)) {break;}
    path.poses.clear();
    if (!std::isfinite(conflict.x) || attempt == footprint_retries_) {break;}
    conflicts.push_back(conflict);
  }

#ifdef BENCHMARK_TESTING
  steady_clock::time_point b = steady_clock::now();
  duration<double> time_span = duration_cast<duration<double>>(b - a);
  std::cout << "It took " << time_span.count() * 1000 << std::endl;
#endif

  return path;
}

bool NavfnPlanner::checkFootprint(
  const geometry_msgs::msg::Pose & start, const nav_msgs::msg::Path & path,
  geometry_msgs::msg::Point & conflict)
{
  // Caller holds the global master mutex for the complete validation.
  conflict.x = std::numeric_limits<double>::quiet_NaN();
  const auto source = footprint_source_.lock();
  if (!source || path.poses.empty()) {return false;}
  double a = 0., b = 0.;
  const auto footprint = source->getRobotFootprint();
  if (footprint.size() < 3) {return false;}
  for (const auto & p : footprint) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return false;}
    a = std::max(a, std::abs(p.x));
    b = std::max(b, std::abs(p.y));
  }
  std::vector<sweep::Pose> points;
  points.reserve(path.poses.size()+1);
  points.push_back({start.position.x, start.position.y, poseYaw(start.orientation)});
  for (const auto & p : path.poses) {
    points.push_back({p.pose.position.x, p.pose.position.y,poseYaw(p.pose.orientation)});
  }
  const sweep::Grid grid{costmap_->getCharMap(), int(costmap_->getSizeInCellsX()),
    int(costmap_->getSizeInCellsY()), costmap_->getOriginX(), costmap_->getOriginY(),
    costmap_->getResolution(), allow_unknown_};
  sweep::Hit hit;
  if (sweep::checkOriented(grid, points, a, b, hit)) {return true;}
  RCLCPP_WARN(logger_, "[NAVFN_FOOTPRINT_BLOCKED] reason=%s pose=(%.3f,%.3f,%.3f) cell=(%d,%d)",
    hit.reason, hit.pose.x, hit.pose.y, hit.pose.yaw, hit.x, hit.y);
  if (hit.x >= 0) {
    conflict.x = hit.pose.x;
    conflict.y = hit.pose.y;
  }
  return false;
}

bool
NavfnPlanner::isPlannerOutOfDate()
{
  if (!planner_.get() ||
    planner_->nx != static_cast<int>(costmap_->getSizeInCellsX()) ||
    planner_->ny != static_cast<int>(costmap_->getSizeInCellsY()))
  {
    return true;
  }
  return false;
}

bool
NavfnPlanner::makePlan(
  const geometry_msgs::msg::Pose & start,
  const geometry_msgs::msg::Pose & goal, double tolerance,
  nav_msgs::msg::Path & plan,
  const std::vector<geometry_msgs::msg::Point> & conflicts)
{
  // clear the plan, just in case
  plan.poses.clear();

  plan.header.stamp = clock_->now();
  plan.header.frame_id = global_frame_;

  double wx = start.position.x;
  double wy = start.position.y;

  RCLCPP_DEBUG(
    logger_, "Making plan from (%.2f,%.2f) to (%.2f,%.2f)",
    start.position.x, start.position.y, goal.position.x, goal.position.y);

  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
  const auto snapshot_nx = costmap_->getSizeInCellsX();
  const auto snapshot_ny = costmap_->getSizeInCellsY();
  const double snapshot_ox = costmap_->getOriginX();
  const double snapshot_oy = costmap_->getOriginY();
  const double snapshot_res = costmap_->getResolution();
  if (snapshot_nx < 3 || snapshot_ny < 3 ||
    static_cast<unsigned long long>(snapshot_nx) * snapshot_ny >
    static_cast<unsigned long long>(std::numeric_limits<int>::max()) ||
    snapshot_nx > static_cast<unsigned int>(std::numeric_limits<int>::max() / 4) ||
    snapshot_ny > static_cast<unsigned int>(std::numeric_limits<int>::max() / 4) ||
    !std::isfinite(snapshot_res) || snapshot_res <= 0.0 ||
    !std::isfinite(snapshot_ox) || !std::isfinite(snapshot_oy) ||
    !std::isfinite(tolerance) || tolerance < 0.0)
  {
    RCLCPP_ERROR(logger_, "[NAVFN_INVALID_MAP] invalid geometry or tolerance");
    return false;
  }

  unsigned int mx, my;
  if (!worldToMap(wx, wy, mx, my)) {
    RCLCPP_WARN(
      logger_,
      "Cannot create a plan: the robot's start position is off the global"
      " costmap. Planning will always fail, are you sure"
      " the robot has been properly localized?");
    return false;
  }

  if (mx == 0 || my == 0 || mx >= snapshot_nx - 1 || my >= snapshot_ny - 1) {
    RCLCPP_WARN(logger_, "[NAVFN_INVALID_START] start on the reserved NavFn map border");
    return false;
  }
  const auto original_start_cost = costmap_->getCost(mx, my);
  // Clear the start only in the planner's private cost array, never the shared costmap.
  if (isPlannerOutOfDate()) {
    planner_->setNavArr(snapshot_nx, snapshot_ny);
  }
  planner_->setCostmap(costmap_->getCharMap(), true, allow_unknown_);
  int map_start[2];
  map_start[0] = mx;
  map_start[1] = my;

  wx = goal.position.x;
  wy = goal.position.y;

  if (!worldToMap(wx, wy, mx, my)) {
    RCLCPP_WARN(
      logger_,
      "The goal sent to the planner is off the global costmap."
      " Planning will always fail to this goal.");
    return false;
  }

  int map_goal[2];
  map_goal[0] = mx;
  map_goal[1] = my;

  for (std::size_t i = 0; i < conflicts.size(); ++i) {
    const auto & p = conflicts[i];
    unsigned int cx, cy;
    if (!worldToMap(p.x, p.y, cx, cy)) {continue;}
    const bool repeat = temporary_block::repeated(conflicts, i, footprint_repeat_distance_);
    if (temporary_block::apply(
        planner_->costarr, snapshot_nx, snapshot_ny, cx, cy, map_start, map_goal,
        repeat ? footprint_block_radius_ / snapshot_res : 0., COST_OBS))
    {
      RCLCPP_INFO(
        logger_, "[NAVFN_TEMP_BLOCK] retry=%zu center=(%.3f,%.3f) radius=%.3f",
        conflicts.size(), p.x, p.y, footprint_block_radius_);
    }
  }
  planner_->costarr[map_start[1] * snapshot_nx + map_start[0]] = COST_NEUTRAL;

  const auto original_goal_cost = costmap_->getCost(mx, my);
  planner_->setStart(map_goal);
  planner_->setGoal(map_start);
  // Expensive propagation runs without blocking costmap updates. Geometry must
  // still match the copied array when we reacquire the lock for path extraction.
  lock.unlock();
  const auto propagation_begin = std::chrono::steady_clock::now();
  const bool propagation_result = use_astar_ ?
    planner_->calcNavFnAstar() : planner_->calcNavFnDijkstra(true);
  const double propagation_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - propagation_begin).count();
  lock.lock();
  if (snapshot_nx != costmap_->getSizeInCellsX() ||
    snapshot_ny != costmap_->getSizeInCellsY() || snapshot_ox != costmap_->getOriginX() ||
    snapshot_oy != costmap_->getOriginY() || snapshot_res != costmap_->getResolution())
  {
    RCLCPP_WARN(logger_, "[NAVFN_MAP_GEOMETRY_CHANGED] discard plan and retry on next request");
    return false;
  }
  // Dijkstra's bool denotes early termination, not goal reachability.
  RCLCPP_DEBUG(logger_,
    "[NAVFN_PROPAGATION] algorithm=%s return=%d target_potential=%.6g elapsed_ms=%.3f",
    use_astar_ ? "astar" : "dijkstra", static_cast<int>(propagation_result),
    planner_->potarr[map_goal[1] * planner_->nx + map_goal[0]], propagation_ms);

  const double resolution = snapshot_res;
  geometry_msgs::msg::Pose p, best_pose;

  bool found_legal = false;

  p = goal;
  double potential = getPointPotential(p.position);
  if (std::isfinite(potential) && potential < POT_HIGH) {
    // Goal is reachable by itself
    best_pose = p;
    found_legal = true;
  } else {
    // Goal is not reachable. Trying to find nearest to the goal
    // reachable point within its tolerance region
    double best_sdist = std::numeric_limits<double>::max();

    p.position.y = goal.position.y - tolerance;
    while (p.position.y <= goal.position.y + tolerance) {
      p.position.x = goal.position.x - tolerance;
      while (p.position.x <= goal.position.x + tolerance) {
        potential = getPointPotential(p.position);
        double sdist = squared_distance(p, goal);
        if (std::isfinite(potential) && potential < POT_HIGH && sdist < best_sdist) {
          best_sdist = sdist;
          best_pose = p;
          found_legal = true;
        }
        p.position.x += resolution;
      }
      p.position.y += resolution;
    }
  }

  if (found_legal) {
    // extract the plan
    if (getPlanFromPotential(best_pose, plan)) {
      smoothApproachToGoal(best_pose, plan);

      // If use_final_approach_orientation=true, interpolate the last pose orientation from the
      // previous pose to set the orientation to the 'final approach' orientation of the robot so
      // it does not rotate.
      // And deal with corner case of plan of length 1
      if (use_final_approach_orientation_) {
        size_t plan_size = plan.poses.size();
        if (plan_size == 1) {
          plan.poses.back().pose.orientation = start.orientation;
        } else if (plan_size > 1) {
          double dx, dy, theta;
          auto last_pose = plan.poses.back().pose.position;
          auto approach_pose = plan.poses[plan_size - 2].pose.position;
          // Deal with the case of NavFn producing a path with two equal last poses
          if (std::abs(last_pose.x - approach_pose.x) < 0.0001 &&
            std::abs(last_pose.y - approach_pose.y) < 0.0001 && plan_size > 2)
          {
            approach_pose = plan.poses[plan_size - 3].pose.position;
          }
          dx = last_pose.x - approach_pose.x;
          dy = last_pose.y - approach_pose.y;
          theta = atan2(dy, dx);
          plan.poses.back().pose.orientation =
            nav2_util::geometry_utils::orientationAroundZAxis(theta);
        }
      }
    } else {
      RCLCPP_ERROR(
        logger_,
        "[NAVFN_EXTRACT_FAILED] algorithm=%s propagation_return=%d "
        "start_world=(%.3f,%.3f) requested_goal=(%.3f,%.3f) selected_goal=(%.3f,%.3f) "
        "start_cell=(%d,%d) requested_goal_cell=(%d,%d) "
        "start_cost=%u goal_cost=%u selected_potential=%.6g map=(%u,%u) "
        "origin=(%.3f,%.3f) resolution=%.4f propagation_ms=%.3f",
        use_astar_ ? "astar" : "dijkstra", static_cast<int>(propagation_result),
        start.position.x, start.position.y, goal.position.x, goal.position.y,
        best_pose.position.x, best_pose.position.y, map_start[0], map_start[1],
        map_goal[0], map_goal[1], static_cast<unsigned int>(original_start_cost),
        static_cast<unsigned int>(original_goal_cost), getPointPotential(best_pose.position),
        snapshot_nx, snapshot_ny, snapshot_ox, snapshot_oy, snapshot_res, propagation_ms);
    }
  }

  return !plan.poses.empty();
}

void
NavfnPlanner::smoothApproachToGoal(
  const geometry_msgs::msg::Pose & goal,
  nav_msgs::msg::Path & plan)
{
  // Replace the last pose of the computed path if it's actually further away
  // to the second to last pose than the goal pose.
  if (plan.poses.size() >= 2) {
    auto second_to_last_pose = plan.poses.end()[-2];
    auto last_pose = plan.poses.back();
    if (
      squared_distance(last_pose.pose, second_to_last_pose.pose) >
      squared_distance(goal, second_to_last_pose.pose))
    {
      plan.poses.back().pose = goal;
      return;
    }
  }
  geometry_msgs::msg::PoseStamped goal_copy;
  goal_copy.pose = goal;
  plan.poses.push_back(goal_copy);
}

bool
NavfnPlanner::getPlanFromPotential(
  const geometry_msgs::msg::Pose & goal,
  nav_msgs::msg::Path & plan)
{
  // clear the plan, just in case
  plan.poses.clear();

  // Goal should be in global frame
  double wx = goal.position.x;
  double wy = goal.position.y;

  // the potential has already been computed, so we won't update our copy of the costmap
  unsigned int mx, my;
  if (!worldToMap(wx, wy, mx, my)) {
    RCLCPP_WARN(
      logger_,
      "The goal sent to the navfn planner is off the global costmap."
      " Planning will always fail to this goal.");
    return false;
  }

  int map_goal[2];
  map_goal[0] = mx;
  map_goal[1] = my;

  planner_->setStart(map_goal);

  const int max_cycles = std::max(planner_->nx, planner_->ny) * 4;

  int path_len = planner_->calcPath(max_cycles);
  if (path_len == 0) {
    return false;
  }

  auto cost = planner_->getLastPathCost();
  RCLCPP_DEBUG(
    logger_,
    "Path found, %d steps, %f cost\n", path_len, cost);

  // extract the plan
  float * x = planner_->getPathX();
  float * y = planner_->getPathY();
  int len = planner_->getPathLen();

  for (int i = len - 1; i >= 0; --i) {
    // convert the plan to world coordinates
    double world_x, world_y;
    mapToWorld(x[i], y[i], world_x, world_y);

    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = world_x;
    pose.pose.position.y = world_y;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = 0.0;
    pose.pose.orientation.w = 1.0;
    plan.poses.push_back(pose);
  }

  return !plan.poses.empty();
}

double
NavfnPlanner::getPointPotential(const geometry_msgs::msg::Point & world_point)
{
  unsigned int mx, my;
  if (!worldToMap(world_point.x, world_point.y, mx, my)) {
    return std::numeric_limits<double>::max();
  }

  if (mx >= static_cast<unsigned int>(planner_->nx) ||
    my >= static_cast<unsigned int>(planner_->ny))
  {
    return std::numeric_limits<double>::max();
  }
  const unsigned int index = my * planner_->nx + mx;
  return planner_->potarr[index];
}

// bool
// NavfnPlanner::validPointPotential(const geometry_msgs::msg::Point & world_point)
// {
//   return validPointPotential(world_point, tolerance_);
// }

// bool
// NavfnPlanner::validPointPotential(
//   const geometry_msgs::msg::Point & world_point, double tolerance)
// {
//   const double resolution = costmap_->getResolution();

//   geometry_msgs::msg::Point p = world_point;
//   double potential = getPointPotential(p);
//   if (potential < POT_HIGH) {
//     // world_point is reachable by itself
//     return true;
//   } else {
//     // world_point, is not reachable. Trying to find any
//     // reachable point within its tolerance region
//     p.y = world_point.y - tolerance;
//     while (p.y <= world_point.y + tolerance) {
//       p.x = world_point.x - tolerance;
//       while (p.x <= world_point.x + tolerance) {
//         potential = getPointPotential(p);
//         if (potential < POT_HIGH) {
//           return true;
//         }
//         p.x += resolution;
//       }
//       p.y += resolution;
//     }
//   }

//   return false;
// }

bool
NavfnPlanner::worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my)
{
  const double resolution = costmap_->getResolution();
  if (!std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(resolution) ||
    resolution <= 0.0 || wx < costmap_->getOriginX() || wy < costmap_->getOriginY())
  {
    return false;
  }
  // Preserve NavFn's round-based convention, validate before integer conversion.
  const double cell_x = std::round((wx - costmap_->getOriginX()) / resolution);
  const double cell_y = std::round((wy - costmap_->getOriginY()) / resolution);
  if (std::isfinite(cell_x) && std::isfinite(cell_y) && cell_x >= 0.0 && cell_y >= 0.0 &&
    cell_x < costmap_->getSizeInCellsX() && cell_y < costmap_->getSizeInCellsY())
  {
    mx = static_cast<unsigned int>(cell_x);
    my = static_cast<unsigned int>(cell_y);
    return true;
  }
  RCLCPP_DEBUG(logger_, "worldToMap failed: cell=(%.3f,%.3f)", cell_x, cell_y);

  return false;
}

void
NavfnPlanner::mapToWorld(double mx, double my, double & wx, double & wy)
{
  wx = costmap_->getOriginX() + mx * costmap_->getResolution();
  wy = costmap_->getOriginY() + my * costmap_->getResolution();
}

void
NavfnPlanner::clearRobotCell(unsigned int mx, unsigned int my)
{
  // TODO(orduno): check usage of this function, might instead be a request to
  //               world_model / map server
  costmap_->setCost(mx, my, nav2_costmap_2d::FREE_SPACE);
}

rcl_interfaces::msg::SetParametersResult
NavfnPlanner::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == name_ + ".tolerance") {
        tolerance_ = parameter.as_double();
      }
    } else if (type == ParameterType::PARAMETER_BOOL) {
      if (name == name_ + ".use_astar") {
        use_astar_ = parameter.as_bool();
      } else if (name == name_ + ".allow_unknown") {
        allow_unknown_ = parameter.as_bool();
      } else if (name == name_ + ".use_final_approach_orientation") {
        use_final_approach_orientation_ = parameter.as_bool();
      }
    }
  }
  result.successful = true;
  return result;
}

}  // namespace nav2_navfn_planner

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_navfn_planner::NavfnPlanner, nav2_core::GlobalPlanner)
