// Copyright (c) 2020 Shrijit Singh
// Copyright (c) 2020 Samsung Research America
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

#include <algorithm>
#include <new>
#include <exception>
#include <chrono>
#include <string>
#include <limits>
#include <memory>
#include <vector>
#include <utility>

#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "nav2_regulated_pure_pursuit_controller/planar_frame_utils.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"

using std::hypot;
using std::min;
using std::max;
using std::abs;
using nav2_util::declare_parameter_if_not_declared;
using namespace nav2_costmap_2d;  // NOLINT
using rcl_interfaces::msg::ParameterType;

namespace nav2_regulated_pure_pursuit_controller
{

namespace
{
double planarDistance(
  const geometry_msgs::msg::PoseStamped & a,
  const geometry_msgs::msg::PoseStamped & b)
{
  return std::hypot(a.pose.position.x - b.pose.position.x,
                    a.pose.position.y - b.pose.position.y);
}

geometry_msgs::msg::TransformStamped identityTransform(
  const std::string & frame, const builtin_interfaces::msg::Time & stamp)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = frame;
  transform.child_frame_id = frame;
  transform.header.stamp = stamp;
  transform.transform.rotation.w = 1.0;
  return transform;
}

void setPlanMetadata(
  nav_msgs::msg::Path & path, const std::string & frame,
  const builtin_interfaces::msg::Time & stamp,
  const geometry_msgs::msg::Quaternion * terminal_orientation = nullptr)
{
  path.header.frame_id = frame;
  path.header.stamp = stamp;
  for (size_t i = 0; i < path.poses.size(); ++i) {
    auto & pose = path.poses[i];
    pose.header.frame_id = frame;
    pose.header.stamp = stamp;
    if (i + 1 < path.poses.size()) {
      const double dx = path.poses[i + 1].pose.position.x - pose.pose.position.x;
      const double dy = path.poses[i + 1].pose.position.y - pose.pose.position.y;
      if (std::hypot(dx, dy) > 1e-9) {
        tf2::Quaternion orientation;
        orientation.setRPY(0.0, 0.0, std::atan2(dy, dx));
        pose.pose.orientation = tf2::toMsg(orientation);
      }
    }
  }
  if (!path.poses.empty()) {
    if (terminal_orientation) {
      path.poses.back().pose.orientation = *terminal_orientation;
    } else if (path.poses.size() > 1) {
      path.poses.back().pose.orientation = path.poses[path.poses.size() - 2].pose.orientation;
    }
    path.poses.back().header.frame_id = frame;
    path.poses.back().header.stamp = stamp;
  }
}

bool finitePath(const nav_msgs::msg::Path & path)
{
  return std::all_of(path.poses.begin(), path.poses.end(),
    [](const auto & pose) {return planar_frame_utils::finitePose(pose);});
}

const char * motionModeLabel(const std::string & mode)
{
  if (mode == "backup") {return "后退";}
  if (mode == "rotate_path") {return "掉头（对齐路径）";}
  if (mode == "rotate_goal") {return "掉头（对齐目标朝向）";}
  if (mode == "tracking") {return "跟踪";}
  return "待命";
}
}  // namespace

void RegulatedPurePursuitController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  node_ = parent;
  if (!node) {
    throw nav2_core::PlannerException("Unable to lock node!");
  }

  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();

  planner_ = std::make_unique<theta_star::ThetaStar>();
  planner_->costmap_ = costmap_ros->getCostmap();

  tf_ = tf;
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  double transform_tolerance = 0.1;
  double control_frequency = 20.0;
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".w_traversal_cost", rclcpp::ParameterValue(planner_->w_traversal_cost_));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".w_euc_cost", rclcpp::ParameterValue(planner_->w_euc_cost_));
  node->get_parameter(plugin_name_ + ".w_traversal_cost", planner_->w_traversal_cost_);
  node->get_parameter(plugin_name_ + ".w_euc_cost", planner_->w_euc_cost_);
  if (!std::isfinite(planner_->w_traversal_cost_) || planner_->w_traversal_cost_ < 0.0 ||
    !std::isfinite(planner_->w_euc_cost_) || planner_->w_euc_cost_ <= 0.0)
  {
    throw std::invalid_argument("Theta* weights require finite w_traversal_cost >= 0 and w_euc_cost > 0");
  }
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".prefer_supplied_path", rclcpp::ParameterValue(true));
  node->get_parameter(plugin_name_ + ".prefer_supplied_path", prefer_supplied_path_);
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".block_inscribed_cost", rclcpp::ParameterValue(true));
  node->get_parameter(plugin_name_ + ".block_inscribed_cost", block_inscribed_cost_);
  planner_->block_inscribed_cost_ = block_inscribed_cost_;
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".local_path_smoothing_iterations", rclcpp::ParameterValue(2));
  node->get_parameter(
    plugin_name_ + ".local_path_smoothing_iterations", local_path_smoothing_iterations_);
  if (local_path_smoothing_iterations_ < 0 || local_path_smoothing_iterations_ > 5) {
    throw std::invalid_argument("local_path_smoothing_iterations must be between 0 and 5");
  }
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".local_plan_horizon_m", rclcpp::ParameterValue(0.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".footprint_replan_budget_ms", rclcpp::ParameterValue(0.0));
  node->get_parameter(plugin_name_ + ".local_plan_horizon_m", local_plan_horizon_m_);
  node->get_parameter(plugin_name_ + ".footprint_replan_budget_ms", footprint_replan_budget_ms_);
  if (!std::isfinite(local_plan_horizon_m_) || local_plan_horizon_m_ < 0.0 ||
    !std::isfinite(footprint_replan_budget_ms_) || footprint_replan_budget_ms_ < 0.0 ||
    footprint_replan_budget_ms_ > 50.0)
  {
    throw std::invalid_argument("Invalid local horizon or footprint retry budget (0..50 ms)");
  }
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".enable_path_hysteresis", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".switch_penalty", rclcpp::ParameterValue(planner_->w_euc_cost_ * .5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".min_switch_interval", rclcpp::ParameterValue(2.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".switch_only_on_obstacle", rclcpp::ParameterValue(false));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".log_path_switch", rclcpp::ParameterValue(false));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".log_path_trace", rclcpp::ParameterValue(false));
  node->get_parameter(plugin_name_ + ".enable_path_hysteresis", path_hysteresis_.enabled);
  node->get_parameter(plugin_name_ + ".switch_penalty", path_hysteresis_.switch_penalty);
  node->get_parameter(plugin_name_ + ".min_switch_interval", path_hysteresis_.min_switch_interval);
  node->get_parameter(
    plugin_name_ + ".switch_only_on_obstacle", path_hysteresis_.switch_only_on_obstacle);
  node->get_parameter(plugin_name_ + ".log_path_switch", log_path_switch_);
  node->get_parameter(plugin_name_ + ".log_path_trace", log_path_trace_);
  if (!std::isfinite(path_hysteresis_.switch_penalty) || path_hysteresis_.switch_penalty < 0.0 ||
    !std::isfinite(path_hysteresis_.min_switch_interval) || path_hysteresis_.min_switch_interval < 0.0)
  {
    throw std::invalid_argument("Path switch penalty and interval must be finite and nonnegative");
  }
  path_hysteresis_.reset();
  goal_dist_tol_ = 0.25;  // reasonable default before first update

  declare_parameter_if_not_declared(
    node, plugin_name_ + ".desired_linear_vel", rclcpp::ParameterValue(0.5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".lookahead_dist", rclcpp::ParameterValue(0.6));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".min_lookahead_dist", rclcpp::ParameterValue(0.3));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_lookahead_dist", rclcpp::ParameterValue(0.9));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".lookahead_time", rclcpp::ParameterValue(1.5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".rotate_to_heading_angular_vel", rclcpp::ParameterValue(1.8));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(0.1));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_velocity_scaled_lookahead_dist",
    rclcpp::ParameterValue(false));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".min_approach_linear_velocity", rclcpp::ParameterValue(0.05));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".approach_velocity_scaling_dist",
    rclcpp::ParameterValue(0.6));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_allowed_time_to_collision_up_to_carrot",
    rclcpp::ParameterValue(1.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_collision_detection",
    rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_regulated_linear_velocity_scaling", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_cost_regulated_linear_velocity_scaling",
    rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".cost_scaling_dist", rclcpp::ParameterValue(0.6));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".cost_scaling_gain", rclcpp::ParameterValue(1.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".inflation_cost_scaling_factor", rclcpp::ParameterValue(3.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".regulated_linear_scaling_min_radius", rclcpp::ParameterValue(0.90));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".regulated_linear_scaling_min_speed", rclcpp::ParameterValue(0.25));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_rotate_to_heading", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_backup_recovery", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".backup_recovery_trigger_cost", rclcpp::ParameterValue(200.0));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".backup_recovery_distance", rclcpp::ParameterValue(0.5));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".backup_recovery_speed", rclcpp::ParameterValue(0.1));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".stateful", rclcpp::ParameterValue(true));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".rotate_to_heading_min_angle", rclcpp::ParameterValue(0.785));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".rotate_to_heading_hysteresis", rclcpp::ParameterValue(0.2617993877991494));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".rotate_to_heading_direction_lock_angle",
    rclcpp::ParameterValue(0.17453292519943295));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_angular_accel", rclcpp::ParameterValue(3.2));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".allow_reversing", rclcpp::ParameterValue(false));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".max_robot_pose_search_dist",
    rclcpp::ParameterValue(getCostmapMaxExtent()));
  declare_parameter_if_not_declared(
    node, plugin_name_ + ".use_interpolation",
    rclcpp::ParameterValue(true));

  node->get_parameter(plugin_name_ + ".desired_linear_vel", desired_linear_vel_);
  base_desired_linear_vel_ = desired_linear_vel_;
  node->get_parameter(plugin_name_ + ".lookahead_dist", lookahead_dist_);
  node->get_parameter(plugin_name_ + ".min_lookahead_dist", min_lookahead_dist_);
  node->get_parameter(plugin_name_ + ".max_lookahead_dist", max_lookahead_dist_);
  node->get_parameter(plugin_name_ + ".lookahead_time", lookahead_time_);
  node->get_parameter(
    plugin_name_ + ".rotate_to_heading_angular_vel",
    rotate_to_heading_angular_vel_);
  node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance);
  node->get_parameter(
    plugin_name_ + ".use_velocity_scaled_lookahead_dist",
    use_velocity_scaled_lookahead_dist_);
  node->get_parameter(
    plugin_name_ + ".min_approach_linear_velocity",
    min_approach_linear_velocity_);
  node->get_parameter(
    plugin_name_ + ".approach_velocity_scaling_dist",
    approach_velocity_scaling_dist_);
  if (approach_velocity_scaling_dist_ > costmap_->getSizeInMetersX() / 2.0) {
    RCLCPP_WARN(
      logger_, "approach_velocity_scaling_dist is larger than forward costmap extent, "
      "leading to permanent slowdown");
  }
  node->get_parameter(
    plugin_name_ + ".max_allowed_time_to_collision_up_to_carrot",
    max_allowed_time_to_collision_up_to_carrot_);
  node->get_parameter(
    plugin_name_ + ".use_collision_detection",
    use_collision_detection_);
  node->get_parameter(
    plugin_name_ + ".use_regulated_linear_velocity_scaling",
    use_regulated_linear_velocity_scaling_);
  node->get_parameter(
    plugin_name_ + ".use_cost_regulated_linear_velocity_scaling",
    use_cost_regulated_linear_velocity_scaling_);
  node->get_parameter(plugin_name_ + ".cost_scaling_dist", cost_scaling_dist_);
  node->get_parameter(plugin_name_ + ".cost_scaling_gain", cost_scaling_gain_);
  node->get_parameter(
    plugin_name_ + ".inflation_cost_scaling_factor",
    inflation_cost_scaling_factor_);
  node->get_parameter(
    plugin_name_ + ".regulated_linear_scaling_min_radius",
    regulated_linear_scaling_min_radius_);
  node->get_parameter(
    plugin_name_ + ".regulated_linear_scaling_min_speed",
    regulated_linear_scaling_min_speed_);
  node->get_parameter(plugin_name_ + ".use_rotate_to_heading", use_rotate_to_heading_);
  declare_parameter_if_not_declared(node, plugin_name_ + ".rotation_accel_gain", rclcpp::ParameterValue(2.0));
  declare_parameter_if_not_declared(node, plugin_name_ + ".rotation_damping_gain", rclcpp::ParameterValue(2.5));
  node->get_parameter(plugin_name_ + ".rotation_accel_gain", rotation_accel_gain_);
  node->get_parameter(plugin_name_ + ".rotation_damping_gain", rotation_damping_gain_);
  declare_parameter_if_not_declared(node, plugin_name_ + ".tracking_angular_vel_limit", rclcpp::ParameterValue(1.2));
  declare_parameter_if_not_declared(node, plugin_name_ + ".use_rotate_to_goal_heading", rclcpp::ParameterValue(true));
  node->get_parameter(plugin_name_ + ".tracking_angular_vel_limit", tracking_angular_vel_limit_);
  node->get_parameter(plugin_name_ + ".use_rotate_to_goal_heading", use_rotate_to_goal_heading_);
  if (!std::isfinite(rotation_accel_gain_) || rotation_accel_gain_ <= 0.0 ||
    !std::isfinite(rotation_damping_gain_) || rotation_damping_gain_ < 0.0 ||
    !std::isfinite(tracking_angular_vel_limit_) || tracking_angular_vel_limit_ <= 0.0)
  {
    throw std::invalid_argument("Invalid heading acceleration or damping gain");
  }
  node->get_parameter(plugin_name_ + ".use_backup_recovery", use_backup_recovery_);
  node->get_parameter(plugin_name_ + ".backup_recovery_trigger_cost", backup_recovery_trigger_cost_);
  node->get_parameter(plugin_name_ + ".backup_recovery_distance", backup_recovery_distance_);
  node->get_parameter(plugin_name_ + ".backup_recovery_speed", backup_recovery_speed_);
  if (!std::isfinite(backup_recovery_trigger_cost_) || backup_recovery_trigger_cost_ <= 0.0 ||
    backup_recovery_trigger_cost_ > LETHAL_OBSTACLE ||
    !std::isfinite(backup_recovery_distance_) || backup_recovery_distance_ <= 0.0 ||
    !std::isfinite(backup_recovery_speed_) || backup_recovery_speed_ <= 0.0)
  {
    throw std::invalid_argument("Invalid backup recovery cost, distance or speed");
  }
  node->get_parameter(plugin_name_ + ".stateful", stateful_);
  reached_xy_tolerance_ = false;
  rotating_to_path_ = false;
  rotation_direction_ = 0.0;
  backup_active_ = false;
  backup_exhausted_ = false;
  node->get_parameter(plugin_name_ + ".rotate_to_heading_min_angle", rotate_to_heading_min_angle_);
  node->get_parameter(plugin_name_ + ".rotate_to_heading_hysteresis", rotate_to_heading_hysteresis_);
  node->get_parameter(
    plugin_name_ + ".rotate_to_heading_direction_lock_angle", rotate_to_heading_direction_lock_angle_);
  if (!std::isfinite(rotate_to_heading_hysteresis_) || rotate_to_heading_hysteresis_ < 0.0 ||
    !std::isfinite(rotate_to_heading_direction_lock_angle_) ||
    rotate_to_heading_direction_lock_angle_ < 0.0 || rotate_to_heading_direction_lock_angle_ >= M_PI_2)
  {
    throw std::invalid_argument("Heading hysteresis must be nonnegative; direction lock angle must be in [0, pi/2)");
  }
  node->get_parameter(plugin_name_ + ".max_angular_accel", max_angular_accel_);
  node->get_parameter(plugin_name_ + ".allow_reversing", allow_reversing_);
  node->get_parameter("controller_frequency", control_frequency);
  node->get_parameter(
    plugin_name_ + ".max_robot_pose_search_dist",
    max_robot_pose_search_dist_);
  node->get_parameter(
    plugin_name_ + ".use_interpolation",
    use_interpolation_);

  transform_tolerance_ = tf2::durationFromSec(transform_tolerance);
  control_duration_ = 1.0 / control_frequency;

  if (inflation_cost_scaling_factor_ <= 0.0) {
    RCLCPP_WARN(
      logger_, "The value inflation_cost_scaling_factor is incorrectly set, "
      "it should be >0. Disabling cost regulated linear velocity scaling.");
    use_cost_regulated_linear_velocity_scaling_ = false;
  }

  /** Possible to drive in reverse direction if and only if
   "use_rotate_to_heading" parameter is set to false **/

  if (use_rotate_to_heading_ && allow_reversing_) {
    RCLCPP_WARN(
      logger_, "Disabling reversing. Both use_rotate_to_heading and allow_reversing "
      "parameter cannot be set to true. By default setting use_rotate_to_heading true");
    allow_reversing_ = false;
  }

  global_path_pub_ = node->create_publisher<nav_msgs::msg::Path>("received_global_plan", 1);
  local_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>("local_plan", 1);
  carrot_pub_ = node->create_publisher<geometry_msgs::msg::PointStamped>("lookahead_point", 1);
  carrot_arc_pub_ = node->create_publisher<nav_msgs::msg::Path>("lookahead_collision_arc", 1);

  // initialize collision checker and set costmap
  collision_checker_ = std::make_unique<nav2_costmap_2d::
      FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(costmap_);
  collision_checker_->setCostmap(costmap_);
}

void RegulatedPurePursuitController::cleanup()
{
  path_hysteresis_.reset();
  force_theta_replan_ = false;
  global_plan_progress_index_ = 0;
  global_base_s_ = 0.0;
  have_last_planning_goal_ = false;
  RCLCPP_INFO(
    logger_,
    "Cleaning up controller: %s of type"
    " regulated_pure_pursuit_controller::RegulatedPurePursuitController",
    plugin_name_.c_str());
  global_path_pub_.reset();
  local_plan_pub_.reset();
  carrot_pub_.reset();
  carrot_arc_pub_.reset();
}

void RegulatedPurePursuitController::activate()
{
  path_hysteresis_.reset();
  force_theta_replan_ = false;
  global_plan_progress_index_ = 0;
  global_base_s_ = 0.0;
  have_last_planning_goal_ = false;
  last_heading_mode_ = "idle";
  rotation_command_ = 0.0;
  reached_xy_tolerance_ = false;
  rotating_to_path_ = false;
  rotation_direction_ = 0.0;
  backup_active_ = false;
  backup_exhausted_ = false;
  RCLCPP_INFO(
    logger_,
    "Activating controller: %s of type "
    "regulated_pure_pursuit_controller::RegulatedPurePursuitController",
    plugin_name_.c_str());
  global_path_pub_->on_activate();
  local_plan_pub_->on_activate();
  carrot_pub_->on_activate();
  carrot_arc_pub_->on_activate();
  // Add callback for dynamic parameters
  auto node = node_.lock();
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &RegulatedPurePursuitController::dynamicParametersCallback,
      this, std::placeholders::_1));
}

void RegulatedPurePursuitController::deactivate()
{
  path_hysteresis_.reset();
  force_theta_replan_ = false;
  global_plan_progress_index_ = 0;
  global_base_s_ = 0.0;
  have_last_planning_goal_ = false;
  RCLCPP_INFO(
    logger_,
    "Deactivating controller: %s of type "
    "regulated_pure_pursuit_controller::RegulatedPurePursuitController",
    plugin_name_.c_str());
  global_path_pub_->on_deactivate();
  local_plan_pub_->on_deactivate();
  carrot_pub_->on_deactivate();
  carrot_arc_pub_->on_deactivate();
  dyn_params_handler_.reset();
}

std::unique_ptr<geometry_msgs::msg::PointStamped> RegulatedPurePursuitController::createCarrotMsg(
  const geometry_msgs::msg::PoseStamped & carrot_pose)
{
  auto carrot_msg = std::make_unique<geometry_msgs::msg::PointStamped>();
  carrot_msg->header = carrot_pose.header;
  carrot_msg->point.x = carrot_pose.pose.position.x;
  carrot_msg->point.y = carrot_pose.pose.position.y;
  carrot_msg->point.z = 0.01;  // publish right over map to stand out
  return carrot_msg;
}

double RegulatedPurePursuitController::getLookAheadDistance(
  const geometry_msgs::msg::Twist & speed)
{
  // If using velocity-scaled look ahead distances, find and clamp the dist
  // Else, use the static look ahead distance
  double lookahead_dist = lookahead_dist_;
  if (use_velocity_scaled_lookahead_dist_) {
    lookahead_dist = fabs(speed.linear.x) * lookahead_time_;
    lookahead_dist = std::clamp(lookahead_dist, min_lookahead_dist_, max_lookahead_dist_);
  }

  return lookahead_dist;
}

geometry_msgs::msg::TwistStamped RegulatedPurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & speed,
  nav2_core::GoalChecker * goal_checker)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);
  ++cycle_seq_;

  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  const std::string planning_frame = costmap_ros_->getGlobalFrameID();
  const std::string base_frame = costmap_ros_->getBaseFrameID();
  if (planning_frame.empty() || base_frame.empty() || pose.header.frame_id.empty() ||
    global_plan_.header.frame_id.empty() || global_plan_.poses.empty())
  {
    throw nav2_core::PlannerException("RPP requires non-empty robot pose and global path frames");
  }
  const rclcpp::Time control_time(pose.header.stamp, clock_->get_clock_type());
  geometry_msgs::msg::TransformStamped planning_from_robot;
  geometry_msgs::msg::TransformStamped planning_from_path;
  try {
    // The controller server provides a common stamp. Do not spend multiple
    // control periods waiting for an unavailable transform in the plugin.
    const auto timeout = rclcpp::Duration::from_seconds(std::min(
      tf2::durationToSec(transform_tolerance_), control_duration_ * 0.5));
    planning_from_robot = pose.header.frame_id == planning_frame ?
      identityTransform(planning_frame, pose.header.stamp) :
      tf_->lookupTransform(planning_frame, pose.header.frame_id, control_time, timeout);
    planning_from_path = global_plan_.header.frame_id == planning_frame ?
      identityTransform(planning_frame, pose.header.stamp) :
      tf_->lookupTransform(planning_frame, global_plan_.header.frame_id, control_time, timeout);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_ERROR_THROTTLE(logger_, *clock_, 2000,
      "RPP frame conversion failed at control stamp %.9f (%s <- %s / %s <- %s): %s",
      control_time.seconds(), planning_frame.c_str(), pose.header.frame_id.c_str(),
      planning_frame.c_str(), global_plan_.header.frame_id.c_str(), ex.what());
    throw nav2_core::PlannerException("RPP could not obtain control-cycle TF snapshot");
  }
  geometry_msgs::msg::PoseStamped planning_pose;
  nav_msgs::msg::Path planning_global_plan;
  if (!planar_frame_utils::transformRobotPose(
      pose, planning_from_robot, planning_frame, planning_pose) ||
    !planar_frame_utils::transformPathToPlane(
      global_plan_, planning_from_path, planning_frame, planning_pose.pose.position.z,
      control_time, planning_global_plan) || !finitePath(planning_global_plan))
  {
    throw nav2_core::PlannerException("RPP rejected invalid pose or global path frame conversion");
  }
  // TF lookup is deliberately complete before taking the costmap lock.
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
  // Roll back persistent decisions if any later check rejects this cycle.
  auto state = std::tie(
    global_plan_progress_index_, global_base_s_, global_geometry_rev_, path_hysteresis_,
    anchor_start_, anchor_end_, anchor_pose_, last_planning_goal_, have_last_planning_goal_,
    rotation_command_, rotation_direction_, rotating_to_path_, reached_xy_tolerance_,
    last_heading_mode_, backup_active_, backup_exhausted_, backup_start_x_, backup_start_y_,
    backup_target_distance_, backup_started_, candidate_source_);
  auto previous = std::apply([](const auto & ... values) {return std::make_tuple(values ...);}, state);
  auto old_plan = std::move(local_plan_);
  const char * allocation_stage = "goal checker";
  bool command_collision = false;
  bool replan_after_collision = false;
  try {

  // Update for the current goal checker's state
  geometry_msgs::msg::Pose pose_tolerance;
  geometry_msgs::msg::Twist vel_tolerance;
  if (!goal_checker->getTolerances(pose_tolerance, vel_tolerance)) {
    RCLCPP_WARN(logger_, "Unable to retrieve goal checker's tolerances!");
  } else {
    goal_dist_tol_ = pose_tolerance.position.x;
  }

  double backup_linear = 0.0, backup_angular = 0.0;
  allocation_stage = "backup check";
  if (computeBackupCommand(planning_pose, backup_linear, backup_angular)) {
    path_hysteresis_.reset();
    if (use_collision_detection_ && isCollisionImminent(
        planning_pose, backup_linear, backup_angular, backup_recovery_distance_))
    {
      command_collision = true;
      throw nav2_core::PlannerException("Backup recovery collision check blocked motion");
    }
    if (last_heading_mode_ != "backup") {
      RCLCPP_INFO(
        logger_, "控制模式: %s -> 后退 heading_mode: %s -> backup command_vx=%.4f",
        motionModeLabel(last_heading_mode_), last_heading_mode_.c_str(), backup_linear);
      last_heading_mode_ = "backup";
    }
    geometry_msgs::msg::TwistStamped command;
    command.header.frame_id = base_frame;
    command.header.stamp = pose.header.stamp;
    command.twist.linear.x = backup_linear;
    return command;
  }

  // get local plan
  allocation_stage = "local path selection";
  local_plan_ = getLocalPlan(planning_pose, planning_global_plan);
  if (local_plan_pub_) {local_plan_pub_->publish(local_plan_);}
  if (log_path_trace_ && planning_global_plan.poses.size() > 1 && local_plan_.poses.size() > 1) {
    RCLCPP_INFO(logger_, "[RPP_TRACE_PLAN] cycle=%llu source=%s guide_next=(%.3f,%.3f) "
      "local_frame=%s start=(%.3f,%.3f) "
      "next=(%.3f,%.3f) end=(%.3f,%.3f)",
      static_cast<unsigned long long>(cycle_seq_), candidate_source_.c_str(),
      planning_global_plan.poses[1].pose.position.x, planning_global_plan.poses[1].pose.position.y,
      local_plan_.header.frame_id.c_str(),
      local_plan_.poses.front().pose.position.x, local_plan_.poses.front().pose.position.y,
      local_plan_.poses[1].pose.position.x, local_plan_.poses[1].pose.position.y,
      local_plan_.poses.back().pose.position.x, local_plan_.poses.back().pose.position.y);
  }
  
  // Compute yaw-relative planar tracking coordinates.
  allocation_stage = "local path transform/publication";
  auto transformed_plan = transformGlobalPlan(planning_pose);

  // Find look ahead distance and point on path and publish
  allocation_stage = "lookahead";
  double lookahead_dist = getLookAheadDistance(speed);

  // Check for reverse driving
  if (allow_reversing_) {
    // Cusp check
    double dist_to_cusp = findVelocitySignChange(transformed_plan);

    // if the lookahead distance is further than the cusp, use the cusp distance instead
    if (dist_to_cusp < lookahead_dist) {
      lookahead_dist = dist_to_cusp;
    }
  }

  auto carrot_pose = getLookAheadPoint(lookahead_dist, transformed_plan);
  const double pose_yaw = tf2::getYaw(planning_pose.pose.orientation);
  const double carrot_planning_x = planning_pose.pose.position.x +
    std::cos(pose_yaw) * carrot_pose.pose.position.x -
    std::sin(pose_yaw) * carrot_pose.pose.position.y;
  const double carrot_planning_y = planning_pose.pose.position.y +
    std::sin(pose_yaw) * carrot_pose.pose.position.x +
    std::cos(pose_yaw) * carrot_pose.pose.position.y;
  auto display_carrot = createCarrotMsg(carrot_pose);
  display_carrot->header = planning_pose.header;
  display_carrot->point.x = carrot_planning_x;
  display_carrot->point.y = carrot_planning_y;
  display_carrot->point.z = planning_pose.pose.position.z;
  carrot_pub_->publish(std::move(display_carrot));

  double linear_vel, angular_vel;

  // Find distance^2 to look ahead point (carrot) in robot base frame
  // This is the chord length of the circle
  const double carrot_dist2 =
    (carrot_pose.pose.position.x * carrot_pose.pose.position.x) +
    (carrot_pose.pose.position.y * carrot_pose.pose.position.y);

  // Find curvature of circle (k = 1 / R)
  double curvature = 0.0;
  if (carrot_dist2 > 0.001) {
    curvature = 2.0 * carrot_pose.pose.position.y / carrot_dist2;
  }

  // Setting the velocity direction
  double sign = 1.0;
  if (allow_reversing_) {
    sign = carrot_pose.pose.position.x >= 0.0 ? 1.0 : -1.0;
  }

  linear_vel = desired_linear_vel_;

  // Make sure we're in compliance with basic constraints
  double angle_to_heading;
  // The carrot and the end of a local detour are not necessarily the mission
  // goal. Only the actual final goal may trigger final-heading alignment.
  allocation_stage = "final goal transform";
  geometry_msgs::msg::PoseStamped relative_goal;
  const auto & final_goal = planning_global_plan.poses.back();
  const double robot_yaw = tf2::getYaw(planning_pose.pose.orientation);
  const double dx_goal = final_goal.pose.position.x - planning_pose.pose.position.x;
  const double dy_goal = final_goal.pose.position.y - planning_pose.pose.position.y;

  relative_goal.header.stamp = pose.header.stamp;
  tf2::Quaternion goal_relative;
  goal_relative.setRPY(0.0, 0.0,
    tf2::getYaw(final_goal.pose.orientation) - robot_yaw);
  relative_goal.pose.orientation = tf2::toMsg(goal_relative);
  const double goal_distance = std::hypot(dx_goal, dy_goal);
  const double angle_to_goal = tf2::getYaw(relative_goal.pose.orientation);
  const double path_heading_error = std::atan2(
    carrot_pose.pose.position.y, carrot_pose.pose.position.x);
  const char * heading_mode;
  // Evaluate the exact same XY boundary as SimpleGoalChecker before rotation.
  relative_goal.pose.position.x = dx_goal;
  relative_goal.pose.position.y = dy_goal;
  if (shouldRotateToGoalHeading(relative_goal)) {
    heading_mode = "rotate_goal";
    rotating_to_path_ = false;
    if (last_heading_mode_ != heading_mode) {rotation_direction_ = 0.0; rotation_command_ = 0.0;}
    rotateToHeading(linear_vel, angular_vel, angle_to_goal, speed);
  } else if (shouldRotateToPath(carrot_pose, angle_to_heading)) {
    heading_mode = "rotate_path";
    if (last_heading_mode_ != heading_mode) {rotation_direction_ = 0.0; rotation_command_ = 0.0;}
    rotateToHeading(linear_vel, angular_vel, angle_to_heading, speed);
  } else {
    heading_mode = "tracking";
    rotation_command_ = 0.0;
    allocation_stage = "velocity constraints";
    applyConstraints(
      curvature, speed,
      costAtPose(planning_pose.pose.position.x, planning_pose.pose.position.y), transformed_plan,
      linear_vel, sign);

    // Apply curvature to angular velocity after constraining linear velocity
    if (std::abs(curvature) > 1e-6) {
      linear_vel = std::min(linear_vel, tracking_angular_vel_limit_ / std::abs(curvature));
    }
    angular_vel = linear_vel * curvature;
  }

  if (!std::isfinite(linear_vel) || !std::isfinite(angular_vel)) {
    throw nav2_core::PlannerException("RPP generated non-finite velocity");
  }

  // Collision checking on this velocity heading
  allocation_stage = "collision projection";
  const double & carrot_dist = hypot(carrot_pose.pose.position.x, carrot_pose.pose.position.y);
  if (use_collision_detection_ && isCollisionImminent(
      planning_pose, linear_vel, angular_vel, carrot_dist)) {
    command_collision = true;
    // Do not try to escape a collision at the current pose by changing the guide.
    // Only a blocked future command requests a different local route.
    replan_after_collision = !inCollision(
      planning_pose.pose.position.x, planning_pose.pose.position.y, pose_yaw);
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
      "[RPP_COMMAND_BLOCKED] mode=%s vx=%.4f wz=%.4f carrot=%.3f "
      "robot=(%.3f,%.3f,%.3f) frame=%s source=%s",
      heading_mode, linear_vel, angular_vel, carrot_dist,
      planning_pose.pose.position.x, planning_pose.pose.position.y, pose_yaw,
      planning_frame.c_str(), candidate_source_.c_str());
    throw nav2_core::PlannerException("RegulatedPurePursuitController detected collision ahead!");
  }

  if (std::abs(linear_vel) < 1e-4) {
    if (std::abs(angular_vel) < 1e-4) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "controller_zero_command mode=%s goal_distance=%.3f carrot_distance=%.3f "
        "path_error=%.3f goal_error=%.3f desired_vx=%.3f local_points=%zu",
        heading_mode, goal_distance, carrot_dist, path_heading_error, angle_to_goal,
        desired_linear_vel_, local_plan_.poses.size());
    } else {
      RCLCPP_INFO_THROTTLE(
        logger_, *clock_, 3000,
        "controller_rotation_only mode=%s command_wz=%.3f path_error=%.3f "
        "goal_error=%.3f goal_distance=%.3f",
        heading_mode, angular_vel, path_heading_error, angle_to_goal, goal_distance);
    }
  }

  if (log_path_trace_) {
    const auto & decision = path_hysteresis_.decision();
    RCLCPP_INFO(logger_,
      "[RPP_TRACE] cycle=%llu plan=%llu path_frame=%s input_pose_frame=%s "
      "planning_frame=%s base_frame=%s tf_stamp=%.9f robot=(%.3f,%.3f,%.3f) "
      "carrot_planning=(%.3f,%.3f) "
      "carrot_planar=(%.3f,%.3f) mode=%s vx=%.3f wz=%.3f "
      "retained_id=%llu candidate_id=%llu current_cost=%.3f candidate_cost=%.3f "
      "current_valid=%d candidate_valid=%d reason=%s",
      static_cast<unsigned long long>(cycle_seq_),
      static_cast<unsigned long long>(plan_seq_), global_plan_.header.frame_id.c_str(),
      pose.header.frame_id.c_str(), planning_frame.c_str(), base_frame.c_str(),
      control_time.seconds(), planning_pose.pose.position.x, planning_pose.pose.position.y, pose_yaw,
      carrot_planning_x, carrot_planning_y, carrot_pose.pose.position.x,
      carrot_pose.pose.position.y, heading_mode, linear_vel, angular_vel,
      static_cast<unsigned long long>(decision.current_id),
      static_cast<unsigned long long>(decision.candidate_id), decision.current_cost,
      decision.candidate_cost, decision.current_valid, decision.candidate_valid,
      decision.reason.c_str());
  }

  if (last_heading_mode_ != heading_mode) {
    RCLCPP_INFO(
      logger_,
      "控制模式: %s -> %s heading_mode: %s -> %s goal_distance=%.4f carrot_distance=%.4f "
      "path_error=%.6f goal_error=%.6f command_vx=%.4f command_wz=%.4f",
      motionModeLabel(last_heading_mode_), motionModeLabel(heading_mode),
      last_heading_mode_.c_str(), heading_mode, goal_distance,
      std::hypot(carrot_pose.pose.position.x, carrot_pose.pose.position.y),
      path_heading_error, angle_to_goal, linear_vel, angular_vel);
    last_heading_mode_ = heading_mode;
  }

  // populate and return message
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.header.frame_id = base_frame;
  cmd_vel.header.stamp = pose.header.stamp;
  cmd_vel.twist.linear.x = linear_vel;
  cmd_vel.twist.angular.z = angular_vel;
  return cmd_vel;
  } catch (...) {
    // Capture the failing cycle before restoring the previously accepted state.
    const size_t failed_local_poses = local_plan_.poses.size();
    const size_t previous_local_poses = old_plan.poses.size();
    const auto log_failure = [&](const char * detail) {
      RCLCPP_ERROR_THROTTLE(
        logger_, *clock_, 2000,
        "FollowPath failed at %s: detail=%s global_poses=%zu failed_local_poses=%zu "
        "previous_local_poses=%zu costmap=%ux%u origin=(%.3f,%.3f) resolution=%.4f "
        "frame=%s stamp=%.9f source=%s",
        allocation_stage, detail, global_plan_.poses.size(), failed_local_poses,
        previous_local_poses, costmap_->getSizeInCellsX(), costmap_->getSizeInCellsY(),
        costmap_->getOriginX(), costmap_->getOriginY(), costmap_->getResolution(),
        planning_frame.c_str(), control_time.seconds(), candidate_source_.c_str());
    };
    try {throw;} catch (const std::exception & e) {log_failure(e.what());}
    catch (...) {log_failure("non-standard exception");}
    state = std::move(previous);
    local_plan_ = std::move(old_plan);
    if (command_collision) {
      // A collision invalidates a sticky route even when other decisions roll back.
      path_hysteresis_.reset();
      have_last_planning_goal_ = false;
      if (replan_after_collision) {
        force_theta_replan_ = true;
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
          "[RPP_REPLAN] reason=predicted_collision next_source=theta_star");
      }
    }
    throw;
  }
}

bool RegulatedPurePursuitController::isBackupPoseSafe(double x, double y, double yaw)
{
  const double cost = collision_checker_->footprintCostAtPose(
    x, y, yaw, costmap_ros_->getRobotFootprint());
  // Recovery requires observed clearance for the whole footprint, including
  // the current pose; do not waive collisions to escape a lethal cell.
  return cost >= 0.0 && cost < INSCRIBED_INFLATED_OBSTACLE;
}

bool RegulatedPurePursuitController::backupPathIsSafe(
  const geometry_msgs::msg::PoseStamped & pose, double distance)
{
  const double yaw = tf2::getYaw(pose.pose.orientation);
  const int steps = std::max(1, static_cast<int>(std::ceil(distance/(costmap_->getResolution()/2))));
  for (int i = 0; i <= steps; ++i) {
    const double offset = distance*i/steps;
    const double x = pose.pose.position.x-offset*std::cos(yaw);
    const double y = pose.pose.position.y-offset*std::sin(yaw);
    unsigned int mx, my;
    if (!costmap_->worldToMap(x, y, mx, my) ||
      costmap_->getCost(mx, my) >= INSCRIBED_INFLATED_OBSTACLE ||
      !isBackupPoseSafe(x, y, yaw)) {return false;}
  }
  return true;
}

bool RegulatedPurePursuitController::computeBackupCommand(
  const geometry_msgs::msg::PoseStamped & pose, double & linear, double & angular)
{
  if (!use_backup_recovery_) {return false;}
  unsigned int mx, my;
  if (!costmap_->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my)) {
    throw nav2_core::PlannerException("Robot is outside local costmap");
  }
  const double cost = costmap_->getCost(mx, my);
  double travelled = std::hypot(
    pose.pose.position.x-backup_start_x_, pose.pose.position.y-backup_start_y_);
  if (backup_active_ && (cost < backup_recovery_trigger_cost_ ||
    travelled >= backup_target_distance_))
  {
    backup_active_ = false;
    backup_exhausted_ = true;
    rotating_to_path_ = false;
    rotation_direction_ = 0.0;
    if (cost >= backup_recovery_trigger_cost_) {
      throw nav2_core::PlannerException("Backup distance exhausted without leaving high-cost space");
    }
    return false;
  }
  if (!backup_active_) {
    if (cost < backup_recovery_trigger_cost_ || backup_exhausted_) {return false;}
    const double yaw = tf2::getYaw(pose.pose.orientation);
    bool found = false;
    for (double distance = costmap_->getResolution()/2;
      distance <= backup_recovery_distance_+1e-9; distance += costmap_->getResolution()/2)
    {
      const double x = pose.pose.position.x-distance*std::cos(yaw);
      const double y = pose.pose.position.y-distance*std::sin(yaw);
      unsigned int rx, ry;
      if (!costmap_->worldToMap(x, y, rx, ry)) {break;}
      if (costmap_->getCost(rx, ry) < backup_recovery_trigger_cost_ &&
        backupPathIsSafe(pose, distance))
      {
        backup_target_distance_ = distance;
        found = true;
        break;
      }
    }
    if (!found) {
      throw nav2_core::PlannerException("High-cost start: no collision-free reverse escape within backup distance");
    }
    backup_start_x_ = pose.pose.position.x;
    backup_start_y_ = pose.pose.position.y;
    backup_started_ = clock_->now();
    travelled = 0.0;
    backup_active_ = true;
  }
  const double remaining = std::max(0.0, backup_target_distance_-travelled);
  if ((clock_->now()-backup_started_).seconds() > backup_recovery_distance_/backup_recovery_speed_+2.0 ||
    !backupPathIsSafe(pose, remaining))
  {
    throw nav2_core::PlannerException("Backup recovery timed out or reverse corridor became blocked");
  }
  linear = -backup_recovery_speed_;
  angular = 0.0;
  return true;
}

bool RegulatedPurePursuitController::shouldRotateToPath(
  const geometry_msgs::msg::PoseStamped & carrot_pose, double & angle_to_path)
{
  // Whether we should rotate robot to rough path heading
  angle_to_path = atan2(carrot_pose.pose.position.y, carrot_pose.pose.position.x);
  const double threshold = rotating_to_path_ ?
    std::max(0.0, rotate_to_heading_min_angle_ - rotate_to_heading_hysteresis_) :
    rotate_to_heading_min_angle_;
  rotating_to_path_ = use_rotate_to_heading_ && fabs(angle_to_path) > threshold;
  if (!rotating_to_path_) {rotation_direction_ = 0.0; rotation_command_ = 0.0;}
  return rotating_to_path_;
}

bool RegulatedPurePursuitController::shouldRotateToGoalHeading(
  const geometry_msgs::msg::PoseStamped & goal_pose)
{
  if (!use_rotate_to_heading_ || !use_rotate_to_goal_heading_) {
    return false;
  }
  const auto & p = goal_pose.pose.position;
  const bool within_xy_tolerance = p.x * p.x + p.y * p.y <= goal_dist_tol_ * goal_dist_tol_;
  reached_xy_tolerance_ = reached_xy_tolerance_ || within_xy_tolerance;
  // Match SimpleGoalChecker's stateful position -> heading handover. Position
  // noise around the tolerance must not restart translation during alignment.
  return stateful_ ? reached_xy_tolerance_ : within_xy_tolerance;
}

void RegulatedPurePursuitController::rotateToHeading(
  double & linear_vel, double & angular_vel,
  const double & angle_to_path, const geometry_msgs::msg::Twist & curr_speed)
{
  // Use the shortest signed angular distance. This also handles equivalent
  // headings outside [-pi, pi] (for example, +350 degrees becomes -10).
  const double shortest_angle = std::atan2(std::sin(angle_to_path), std::cos(angle_to_path));
  const double shortest_sign = shortest_angle >= 0.0 ? 1.0 : -1.0;
  // +/-pi represents the same heading. Preserve the last selected direction
  // only in this ambiguous band; use shortest rotation again outside it.
  const bool ambiguous = rotate_to_heading_direction_lock_angle_ > 0.0 &&
    M_PI - std::abs(shortest_angle) <= rotate_to_heading_direction_lock_angle_;
  if (rotation_direction_ == 0.0 || !ambiguous) {rotation_direction_ = shortest_sign;}
  const double rotation_angle = rotation_direction_ == shortest_sign ? shortest_angle :
    rotation_direction_ * (2.0 * M_PI - std::abs(shortest_angle));

  // Rotate in place using max angular velocity / acceleration possible
  linear_vel = 0.0;
  const double sign = rotation_direction_;
  // Integrate bounded heading-error acceleration from the previous command.
  // Body IMU yaw-rate contains gait impulses: re-anchoring the command to it
  // every cycle can reverse a correctly selected turn direction.
  (void)curr_speed;
  const double angular_acc = std::clamp(
    rotation_accel_gain_ * rotation_angle - rotation_damping_gain_ * rotation_command_,
    -max_angular_accel_, max_angular_accel_);
  angular_vel = std::clamp(
    rotation_command_ + angular_acc * control_duration_,
    -rotate_to_heading_angular_vel_, rotate_to_heading_angular_vel_);

  // Check if we need to slow down to avoid overshooting
  double max_vel_to_stop = std::sqrt(2 * max_angular_accel_ * fabs(rotation_angle));
  if (fabs(angular_vel) > max_vel_to_stop) {
    angular_vel = sign * max_vel_to_stop;
  }
  rotation_command_ = angular_vel;

}

geometry_msgs::msg::Point RegulatedPurePursuitController::circleSegmentIntersection(
  const geometry_msgs::msg::Point & p1,
  const geometry_msgs::msg::Point & p2,
  double r)
{
  // Formula for intersection of a line with a circle centered at the origin,
  // modified to always return the point that is on the segment between the two points.
  // https://mathworld.wolfram.com/Circle-LineIntersection.html
  // This works because the poses are transformed into the robot frame.
  // This can be derived from solving the system of equations of a line and a circle
  // which results in something that is just a reformulation of the quadratic formula.
  // Interactive illustration in doc/circle-segment-intersection.ipynb as well as at
  // https://www.desmos.com/calculator/td5cwbuocd
  double x1 = p1.x;
  double x2 = p2.x;
  double y1 = p1.y;
  double y2 = p2.y;

  double dx = x2 - x1;
  double dy = y2 - y1;
  double dr2 = dx * dx + dy * dy;
  double D = x1 * y2 - x2 * y1;

  // Augmentation to only return point within segment
  double d1 = x1 * x1 + y1 * y1;
  double d2 = x2 * x2 + y2 * y2;
  double dd = d2 - d1;

  geometry_msgs::msg::Point p;
  double sqrt_term = std::sqrt(r * r * dr2 - D * D);
  p.x = (D * dy + std::copysign(1.0, dd) * dx * sqrt_term) / dr2;
  p.y = (-D * dx + std::copysign(1.0, dd) * dy * sqrt_term) / dr2;
  return p;
}

geometry_msgs::msg::PoseStamped RegulatedPurePursuitController::getLookAheadPoint(
  const double & lookahead_dist,
  const nav_msgs::msg::Path & transformed_plan)
{
  // Find the first pose which is at a distance greater than the lookahead distance
  auto goal_pose_it = std::find_if(
    transformed_plan.poses.begin(), transformed_plan.poses.end(), [&](const auto & ps) {
      return hypot(ps.pose.position.x, ps.pose.position.y) >= lookahead_dist;
    });

  // If the no pose is not far enough, take the last pose
  if (goal_pose_it == transformed_plan.poses.end()) {
    goal_pose_it = std::prev(transformed_plan.poses.end());
  } else if (use_interpolation_ && goal_pose_it != transformed_plan.poses.begin()) {
    // Find the point on the line segment between the two poses
    // that is exactly the lookahead distance away from the robot pose (the origin)
    // This can be found with a closed form for the intersection of a segment and a circle
    // Because of the way we did the std::find_if, prev_pose is guaranteed to be inside the circle,
    // and goal_pose is guaranteed to be outside the circle.
    auto prev_pose_it = std::prev(goal_pose_it);
    auto point = circleSegmentIntersection(
      prev_pose_it->pose.position,
      goal_pose_it->pose.position, lookahead_dist);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = prev_pose_it->header.frame_id;
    pose.header.stamp = goal_pose_it->header.stamp;
    pose.pose.position = point;
    return pose;
  }

  return *goal_pose_it;
}

bool RegulatedPurePursuitController::isCollisionImminent(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const double & linear_vel, const double & angular_vel,
  const double & carrot_dist)
{
  // Simulate in the costmap frame, with the actual robot yaw (not path tangent).
  const double x0 = robot_pose.pose.position.x;
  const double y0 = robot_pose.pose.position.y;
  const double yaw0 = tf2::getYaw(robot_pose.pose.orientation);
  const double resolution = costmap_->getResolution();
  const double radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius();
  const double horizon = max_allowed_time_to_collision_up_to_carrot_;
  if (robot_pose.header.frame_id != costmap_ros_->getGlobalFrameID() ||
    !std::isfinite(linear_vel) || !std::isfinite(angular_vel) ||
    !std::isfinite(carrot_dist) || carrot_dist < 0.0 ||
    !std::isfinite(resolution) || resolution <= 0.0 ||
    !std::isfinite(radius) || radius < 0.0 || !std::isfinite(horizon) || horizon <= 0.0)
  {
    throw nav2_core::PlannerException("Invalid collision projection inputs");
  }
  if (inCollision(x0, y0, yaw0)) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
      "[RPP_COLLISION_STAGE] stage=current_pose pose=(%.3f,%.3f,%.3f)", x0, y0, yaw0);
    return true;
  }

  nav_msgs::msg::Path arc;
  arc.header = robot_pose.header;
  // Bound the displacement of any footprint vertex by half a grid cell.
  // Including both translation and rotation prevents skipping cells on tight turns.
  const double sweep_speed = std::abs(linear_vel) + radius * std::abs(angular_vel);
  if (sweep_speed == 0.0) {
    if (carrot_arc_pub_) {carrot_arc_pub_->publish(arc);}
    return false;
  }
  const double samples = std::max(1.0, std::ceil(horizon * sweep_speed / (0.5 * resolution)));
  if (!std::isfinite(samples) || samples > 4096.0) {
    throw nav2_core::PlannerException("Collision projection exceeds bounded sample budget");
  }
  const int count = static_cast<int>(samples);
  const double dt = horizon / count;
  for (int i = 1; i <= count; ++i) {
    const double t = i * dt;
    // Exact constant body-twist integration, numerically stable near omega=0.
    const double half_angle = 0.5 * angular_vel * t;
    const double sinc = std::abs(half_angle) < 1e-8 ? 1.0 : std::sin(half_angle) / half_angle;
    const double travel = linear_vel * t * sinc;
    const double x = x0 + travel * std::cos(yaw0 + half_angle);
    const double y = y0 + travel * std::sin(yaw0 + half_angle);
    const double yaw = yaw0 + angular_vel * t;
    geometry_msgs::msg::PoseStamped sample;
    sample.header = arc.header;
    sample.pose.position.x = x;
    sample.pose.position.y = y;
    sample.pose.position.z = robot_pose.pose.position.z;
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, yaw);
    sample.pose.orientation = tf2::toMsg(orientation);
    arc.poses.push_back(sample);
    if (inCollision(x, y, yaw)) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
        "[RPP_COLLISION_STAGE] stage=predicted_pose t=%.3f pose=(%.3f,%.3f,%.3f) "
        "vx=%.3f wz=%.3f", t, x, y, yaw, linear_vel, angular_vel);
      if (carrot_arc_pub_) {carrot_arc_pub_->publish(arc);}
      return true;
    }
    // Check the first sample crossing the carrot distance before stopping;
    // rotation-only commands still check the full angular sweep.
    if (std::abs(linear_vel) > 0.0 && std::hypot(x - x0, y - y0) >= carrot_dist) {
      break;
    }
  }
  if (carrot_arc_pub_) {carrot_arc_pub_->publish(arc);}
  return false;
}

bool RegulatedPurePursuitController::inCollision(
  const double & x,
  const double & y,
  const double & theta)
{
  unsigned int mx = 0, my = 0;
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(theta) ||
    !costmap_->worldToMap(x, y, mx, my))
  {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
      "[RPP_COLLISION] reason=center_outside_or_invalid pose=(%.3f,%.3f,%.3f) "
      "frame=%s origin=(%.3f,%.3f) size=%ux%u resolution=%.4f",
      x, y, theta, costmap_ros_->getGlobalFrameID().c_str(),
      costmap_->getOriginX(), costmap_->getOriginY(), costmap_->getSizeInCellsX(),
      costmap_->getSizeInCellsY(), costmap_->getResolution());
    return true;
  }
  const auto footprint = costmap_ros_->getRobotFootprint();
  if (footprint.size() < 3) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
      "[RPP_COLLISION] reason=invalid_footprint vertices=%zu", footprint.size());
    return true;
  }
  const double c = std::cos(theta), s = std::sin(theta);
  for (const auto & vertex : footprint) {
    unsigned int vx = 0, vy = 0;
    const double wx = x + c * vertex.x - s * vertex.y;
    const double wy = y + s * vertex.x + c * vertex.y;
    if (!std::isfinite(wx) || !std::isfinite(wy) || !costmap_->worldToMap(wx, wy, vx, vy)) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
        "[RPP_COLLISION] reason=footprint_outside pose=(%.3f,%.3f,%.3f) "
        "vertex=(%.3f,%.3f) grid=(%u,%u)", x, y, theta, wx, wy, mx, my);
      return true;
    }
  }
  const auto center_cost = costmap_->getCost(mx, my);
  const bool tracking_unknown = costmap_ros_->getLayeredCostmap()->isTrackingUnknown();
  const double footprint_cost = collision_checker_->footprintCostAtPose(x, y, theta, footprint);
  // Preserve the existing unknown-space policy and 253/254 distinction.
  // An explicitly lethal center must never be masked by unknown footprint cost.
  const bool blocked = center_cost == LETHAL_OBSTACLE ||
    (center_cost == NO_INFORMATION && !tracking_unknown) ||
    !std::isfinite(footprint_cost) || footprint_cost < 0.0 ||
    (footprint_cost >= static_cast<double>(LETHAL_OBSTACLE) &&
    !(footprint_cost == static_cast<double>(NO_INFORMATION) && tracking_unknown));
  if (blocked) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
      "[RPP_COLLISION] reason=%s pose=(%.3f,%.3f,%.3f) grid=(%u,%u) "
      "center_cost=%u footprint_cost=%.1f unknown_tracking=%d footprint_vertices=%zu",
      center_cost == LETHAL_OBSTACLE ? "lethal_center" :
      (center_cost == NO_INFORMATION && !tracking_unknown ? "unknown_center" :
      (footprint_cost == NO_INFORMATION ? "unknown_footprint" : "footprint_cost")),
      x, y, theta, mx, my, static_cast<unsigned int>(center_cost), footprint_cost,
      tracking_unknown, footprint.size());
  }
  return blocked;
}

double RegulatedPurePursuitController::costAtPose(const double & x, const double & y)
{
  unsigned int mx, my;

  if (!costmap_->worldToMap(x, y, mx, my)) {
    RCLCPP_FATAL(
      logger_,
      "The dimensions of the costmap is too small to fully include your robot's footprint, "
      "thusly the robot cannot proceed further");
    throw nav2_core::PlannerException(
            "RegulatedPurePursuitController: Dimensions of the costmap are too small "
            "to encapsulate the robot footprint at current speeds!");
  }

  unsigned char cost = costmap_->getCost(mx, my);
  return static_cast<double>(cost);
}

double RegulatedPurePursuitController::approachVelocityScalingFactor(
  const nav_msgs::msg::Path & transformed_path
) const
{
  // Waiting to apply the threshold based on integrated distance ensures we don't
  // erroneously apply approach scaling on curvy paths that are contained in a large local costmap.
  double remaining_distance = nav2_util::geometry_utils::calculate_path_length(transformed_path);
  if (remaining_distance < approach_velocity_scaling_dist_) {
    auto & last = transformed_path.poses.back();
    // Here we will use a regular euclidean distance from the robot frame (origin)
    // to get smooth scaling, regardless of path density.
    double distance_to_last_pose = std::hypot(last.pose.position.x, last.pose.position.y);
    return distance_to_last_pose / approach_velocity_scaling_dist_;
  } else {
    return 1.0;
  }
}

void RegulatedPurePursuitController::applyApproachVelocityScaling(
  const nav_msgs::msg::Path & path,
  double & linear_vel
) const
{
  double approach_vel = linear_vel;
  double velocity_scaling = approachVelocityScalingFactor(path);
  double unbounded_vel = approach_vel * velocity_scaling;
  if (unbounded_vel < min_approach_linear_velocity_) {
    approach_vel = min_approach_linear_velocity_;
  } else {
    approach_vel *= velocity_scaling;
  }

  // Use the lowest velocity between approach and other constraints, if all overlapping
  linear_vel = std::min(linear_vel, approach_vel);
}

void RegulatedPurePursuitController::applyConstraints(
  const double & curvature, const geometry_msgs::msg::Twist & /*curr_speed*/,
  const double & pose_cost, const nav_msgs::msg::Path & path, double & linear_vel, double & sign)
{
  double curvature_vel = linear_vel;
  double cost_vel = linear_vel;

  // limit the linear velocity by curvature
  const double radius = fabs(1.0 / curvature);
  const double & min_rad = regulated_linear_scaling_min_radius_;
  if (use_regulated_linear_velocity_scaling_ && radius < min_rad) {
    curvature_vel *= 1.0 - (fabs(radius - min_rad) / min_rad);
  }

  // limit the linear velocity by proximity to obstacles
  if (use_cost_regulated_linear_velocity_scaling_ &&
    pose_cost != static_cast<double>(NO_INFORMATION) &&
    pose_cost != static_cast<double>(FREE_SPACE))
  {
    const double inscribed_radius = costmap_ros_->getLayeredCostmap()->getInscribedRadius();
    const double min_distance_to_obstacle = (-1.0 / inflation_cost_scaling_factor_) *
      std::log(pose_cost / (INSCRIBED_INFLATED_OBSTACLE - 1)) + inscribed_radius;

    if (min_distance_to_obstacle < cost_scaling_dist_) {
      cost_vel *= cost_scaling_gain_ * min_distance_to_obstacle / cost_scaling_dist_;
    }
  }

  // Use the lowest of the 2 constraint heuristics, but above the minimum translational speed
  linear_vel = std::min(cost_vel, curvature_vel);
  linear_vel = std::max(linear_vel, regulated_linear_scaling_min_speed_);

  applyApproachVelocityScaling(path, linear_vel);

  // Limit linear velocities to be valid
  linear_vel = std::clamp(fabs(linear_vel), 0.0, desired_linear_vel_);
  linear_vel = sign * linear_vel;
}

void RegulatedPurePursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  if (path.poses.empty()) {
    force_theta_replan_ = false;
    global_plan_ = path;
    local_plan_ = nav_msgs::msg::Path{};
    global_plan_progress_index_ = 0;
    global_base_s_ = 0.0;
    have_last_planning_goal_ = false;
    path_hysteresis_.setGoal(path);
    ++plan_seq_;
    ++global_geometry_rev_;
    rotation_command_ = 0.0;
    reached_xy_tolerance_ = false;
    rotating_to_path_ = false;
    rotation_direction_ = 0.0;
    backup_active_ = false;
    backup_exhausted_ = false;
    return;
  }
  if (path.header.frame_id.empty()) {
    throw nav2_core::PlannerException(
            "RPP received a path with empty header.frame_id.");
  }
  nav_msgs::msg::Path normalized = path;
  for (auto & pose : normalized.poses) {
    if (!pose.header.frame_id.empty() && pose.header.frame_id != normalized.header.frame_id) {
      throw nav2_core::PlannerException("RPP path pose frame conflicts with Path header");
    }
    pose.header.frame_id = normalized.header.frame_id;
    if (pose.header.stamp.sec == 0 && pose.header.stamp.nanosec == 0) {
      pose.header.stamp = normalized.header.stamp;
    }
    if (!planar_frame_utils::finitePose(pose)) {
      throw nav2_core::PlannerException("RPP received a path containing invalid pose data");
    }
  }
  ++plan_seq_;
  ++global_geometry_rev_;
  global_base_s_ = 0.0;
  if (log_path_trace_) {
    RCLCPP_INFO(logger_, "[RPP_TRACE_PLAN] plan=%llu points=%zu frame=%s",
      static_cast<unsigned long long>(plan_seq_), normalized.poses.size(), normalized.header.frame_id.c_str());
  }
  // A repeated global plan for the same goal must not undo collision feedback.
  if (global_plan_.poses.empty() || global_plan_.header.frame_id != normalized.header.frame_id ||
    planarDistance(global_plan_.poses.back(), normalized.poses.back()) > 1e-3 ||
    std::abs(global_plan_.poses.back().pose.position.z -
    normalized.poses.back().pose.position.z) > 1e-3 ||
    std::abs(std::remainder(tf2::getYaw(global_plan_.poses.back().pose.orientation) -
    tf2::getYaw(normalized.poses.back().pose.orientation), 2.0 * M_PI)) > 1e-3)
  {
    force_theta_replan_ = false;
  }
  path_hysteresis_.setGoal(normalized);
  global_plan_ = std::move(normalized);
  global_plan_progress_index_ = 0;
  have_last_planning_goal_ = false;
  rotation_command_ = 0.0;
  // ControllerServer resets its goal checker on every setPlan as well.
  reached_xy_tolerance_ = false;
  rotating_to_path_ = false;
  rotation_direction_ = 0.0;
  backup_active_ = false;
  backup_exhausted_ = false;
}

void RegulatedPurePursuitController::setSpeedLimit(
  const double & speed_limit,
  const bool & percentage)
{
  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    // Restore default value
    desired_linear_vel_ = base_desired_linear_vel_;
  } else {
    if (percentage) {
      // Speed limit is expressed in % from maximum speed of robot
      desired_linear_vel_ = base_desired_linear_vel_ * speed_limit / 100.0;
    } else {
      // Speed limit is expressed in absolute value
      desired_linear_vel_ = speed_limit;
    }
  }
}

nav_msgs::msg::Path RegulatedPurePursuitController::transformGlobalPlan(
  const geometry_msgs::msg::PoseStamped & pose)
{
  if (local_plan_.poses.empty() || pose.header.frame_id != local_plan_.header.frame_id ||
    !planar_frame_utils::finitePose(pose) || !finitePath(local_plan_))
  {
    throw nav2_core::PlannerException("RPP cannot track an empty or inconsistent local plan");
  }
  const double robot_yaw = tf2::getYaw(pose.pose.orientation);
  auto begin = local_plan_.poses.begin();
  double accumulated = 0.0;
  size_t nearest_index = 0;
  double nearest_distance = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < local_plan_.poses.size(); ++i) {
    const double distance = planarDistance(pose, local_plan_.poses[i]);
    if (distance < nearest_distance) {nearest_distance = distance; nearest_index = i;}
    if (i + 1 < local_plan_.poses.size()) {
      accumulated += planarDistance(local_plan_.poses[i], local_plan_.poses[i + 1]);
      if (accumulated > max_robot_pose_search_dist_) {break;}
    }
  }
  std::advance(begin, static_cast<std::ptrdiff_t>(nearest_index));
  auto end = begin;
  const double max_extent = getCostmapMaxExtent();
  while (end != local_plan_.poses.end() &&
    planarDistance(pose, *end) <= max_extent)
  {
    ++end;
  }
  if (end == begin) {throw nav2_core::PlannerException("RPP local plan has no trackable points");}

  // Apply the inverse planar robot pose. TF for this control cycle was already
  // sampled once at the input pose stamp; no per-waypoint time drift is possible.
  nav_msgs::msg::Path transformed_plan;
  // Internal yaw-relative coordinates have no ROS frame.
  transformed_plan.header.stamp = pose.header.stamp;
  transformed_plan.poses.reserve(static_cast<size_t>(std::distance(begin, end)));
  for (auto it = begin; it != end; ++it) {
    geometry_msgs::msg::PoseStamped target = *it;
    const double dx = it->pose.position.x - pose.pose.position.x;
    const double dy = it->pose.position.y - pose.pose.position.y;
    target.header.frame_id = transformed_plan.header.frame_id;
    target.header.stamp = pose.header.stamp;
    target.pose.position.x = std::cos(robot_yaw) * dx + std::sin(robot_yaw) * dy;
    target.pose.position.y = -std::sin(robot_yaw) * dx + std::cos(robot_yaw) * dy;
    target.pose.position.z = 0.0;
    tf2::Quaternion relative;
    relative.setRPY(0.0, 0.0, tf2::getYaw(it->pose.orientation) - robot_yaw);
    target.pose.orientation = tf2::toMsg(relative);
    if (!planar_frame_utils::finitePose(target)) {
      throw nav2_core::PlannerException("RPP local-to-base projection produced an invalid pose");
    }
    transformed_plan.poses.push_back(std::move(target));
  }
  nav_msgs::msg::Path display;
  display.header = local_plan_.header;
  display.poses.assign(begin, end);
  for (auto & point : display.poses) {point.pose.position.z = pose.pose.position.z;}
  global_path_pub_->publish(display);
  return transformed_plan;
}

double RegulatedPurePursuitController::findVelocitySignChange(
  const nav_msgs::msg::Path & transformed_plan)
{
  // Iterating through the transformed global path to determine the position of the cusp
  for (unsigned int pose_id = 1; pose_id < transformed_plan.poses.size() - 1; ++pose_id) {
    // We have two vectors for the dot product OA and AB. Determining the vectors.
    double oa_x = transformed_plan.poses[pose_id].pose.position.x -
      transformed_plan.poses[pose_id - 1].pose.position.x;
    double oa_y = transformed_plan.poses[pose_id].pose.position.y -
      transformed_plan.poses[pose_id - 1].pose.position.y;
    double ab_x = transformed_plan.poses[pose_id + 1].pose.position.x -
      transformed_plan.poses[pose_id].pose.position.x;
    double ab_y = transformed_plan.poses[pose_id + 1].pose.position.y -
      transformed_plan.poses[pose_id].pose.position.y;

    /* Checking for the existance of cusp, in the path, using the dot product
    and determine it's distance from the robot. If there is no cusp in the path,
    then just determine the distance to the goal location. */
    if ( (oa_x * ab_x) + (oa_y * ab_y) < 0.0) {
      // returning the distance if there is a cusp
      // The transformed path is in the robots frame, so robot is at the origin
      return hypot(
        transformed_plan.poses[pose_id].pose.position.x,
        transformed_plan.poses[pose_id].pose.position.y);
    }
  }

  return std::numeric_limits<double>::max();
}

double RegulatedPurePursuitController::getCostmapMaxExtent() const
{
  const double max_costmap_dim_meters = std::max(
    costmap_->getSizeInMetersX(), costmap_->getSizeInMetersY());
  return max_costmap_dim_meters / 2.0;
}

nav_msgs::msg::Path RegulatedPurePursuitController::getLocalPlan(
  const geometry_msgs::msg::PoseStamped & robot_pose)
{
  if (robot_pose.header.frame_id.empty() || robot_pose.header.frame_id != global_plan_.header.frame_id) {
    throw nav2_core::PlannerException("Same-frame getLocalPlan test seam received mismatched frames");
  }
  return getLocalPlan(robot_pose, global_plan_);
}

nav_msgs::msg::Path RegulatedPurePursuitController::getLocalPlan(
  const geometry_msgs::msg::PoseStamped & robot_pose,
  const nav_msgs::msg::Path & planning_global_plan)
{
  local_plan_.poses.clear();
  local_plan_.header.frame_id = planning_global_plan.header.frame_id;
  local_plan_.header.stamp = robot_pose.header.stamp;
  if (planning_global_plan.header.frame_id.empty() || robot_pose.header.frame_id.empty() ||
    planning_global_plan.header.frame_id != robot_pose.header.frame_id ||
    !planar_frame_utils::finitePose(robot_pose) || !finitePath(planning_global_plan))
  {
    throw nav2_core::PlannerException("Local planner inputs must be finite and share the costmap frame");
  }
  const auto blocked_cost = block_inscribed_cost_ ?
    nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE : nav2_costmap_2d::LETHAL_OBSTACLE;
  if (planning_global_plan.poses.empty())
  {
    RCLCPP_WARN(logger_, "Global plan is empty, cannot find goal");
    path_hysteresis_.reset();
    return local_plan_;
  }

  // A rolling costmap eventually excludes the original start of a long leg.
  // Prune passed points before looking for a local goal; otherwise the first
  // out-of-map point aborts the search even when the remaining path is nearby.
  const size_t start_index = std::min(global_plan_progress_index_, planning_global_plan.poses.size() - 1);
  size_t closest_idx = start_index;
  double closest_error = std::numeric_limits<double>::infinity();
  for (size_t i = start_index; i < planning_global_plan.poses.size(); ++i) {
    const double error = planarDistance(robot_pose, planning_global_plan.poses[i]);
    if (error < closest_error) {closest_error = error; closest_idx = i;}
  }
  double pruned_s = 0.0;
  for (size_t i = start_index + 1; i <= closest_idx; ++i) {
    pruned_s += planarDistance(planning_global_plan.poses[i - 1], planning_global_plan.poses[i]);
  }
  global_base_s_ += pruned_s;
  if (closest_idx > global_plan_progress_index_) {++global_geometry_rev_;}
  global_plan_progress_index_ = closest_idx;
  nav_msgs::msg::Path remaining_plan = planning_global_plan;
  remaining_plan.poses.erase(remaining_plan.poses.begin(),
    remaining_plan.poses.begin() + static_cast<std::ptrdiff_t>(closest_idx));
  setPlanMetadata(remaining_plan, planning_global_plan.header.frame_id,
    robot_pose.header.stamp, &planning_global_plan.poses.back().pose.orientation);
  if (log_path_trace_) {
    RCLCPP_INFO(logger_,
      "[RPP_TRACE_MATCH] cycle=%llu plan=%llu rev=%llu closest_idx=%zu err=%.3f "
      "s_base=%.3f pruned_s=%.3f remaining_before=%zu",
      static_cast<unsigned long long>(cycle_seq_), static_cast<unsigned long long>(plan_seq_),
      static_cast<unsigned long long>(global_geometry_rev_), closest_idx,
      closest_error, global_base_s_, pruned_s,
      remaining_plan.poses.size());
  }

  bool found_goal = false;
  auto goal_end = remaining_plan.poses.begin();
  geometry_msgs::msg::PoseStamped goal;
  // Keep the entire footprint inside the rolling costmap. A center point on
  // its edge passes worldToMap(), but the path selector rejects its footprint.
  const auto footprint = localGoalFootprint();
  const auto footprint_inside_map = [this, &footprint](double x, double y, double heading) {
      const double c = std::cos(heading);
      const double s = std::sin(heading);
      for (const auto & vertex : footprint) {
        unsigned int mx, my;
        if (!costmap_->worldToMap(x + c * vertex.x - s * vertex.y,
          y + s * vertex.x + c * vertex.y, mx, my))
        {
          return false;
        }
      }
      return true;
    };
  double guide_distance = 0.0;
  auto it = remaining_plan.poses.begin();
  for (; it != remaining_plan.poses.end(); ++it)
  {
    unsigned int cx, cy;
    if (!costmap_->worldToMap(it->pose.position.x, it->pose.position.y, cx, cy))
    {
      break;
    }
    const auto next = std::next(it);
    const auto & previous = it == remaining_plan.poses.begin() ? robot_pose : *std::prev(it);
    guide_distance += planarDistance(previous, *it);
    if (local_plan_horizon_m_ > 0.0 && guide_distance > local_plan_horizon_m_) {break;}
    const double incoming = std::atan2(
      it->pose.position.y - previous.pose.position.y,
      it->pose.position.x - previous.pose.position.x);
    const double outgoing = next == remaining_plan.poses.end() ? incoming : std::atan2(
      next->pose.position.y - it->pose.position.y,
      next->pose.position.x - it->pose.position.x);
    if (!footprint_inside_map(it->pose.position.x, it->pose.position.y, incoming) ||
      !footprint_inside_map(it->pose.position.x, it->pose.position.y, outgoing))
    {
      break;
    }

    if (costmap_->getCost(cx, cy) < blocked_cost &&
      (footprint_replan_budget_ms_ <= 0.0 ||
      (isRetainedPathPoseSafe(it->pose.position.x, it->pose.position.y, incoming) &&
      isRetainedPathPoseSafe(it->pose.position.x, it->pose.position.y, outgoing))))
    {
      goal = *it;
      found_goal = true;
      goal_end = std::next(it);
    }
  }

  if (!found_goal)
  {
    RCLCPP_WARN(logger_, "No valid local goal found within local costmap!");
    path_hysteresis_.reset();
    return local_plan_;
  }

  // Compare identical source indices across cycles. Keep the original anchor
  // through small corrections so sub-cell updates accumulate.
  if (have_last_planning_goal_ && (anchor_start_ >= planning_global_plan.poses.size() ||
    anchor_end_ >= planning_global_plan.poses.size() ||
    planarDistance(anchor_pose_, planning_global_plan.poses[anchor_start_]) >
    costmap_->getResolution() ||
    planarDistance(last_planning_goal_, planning_global_plan.poses[anchor_end_]) >
    costmap_->getResolution()))
  {
    path_hysteresis_.reset();
    have_last_planning_goal_ = false;
  }

  // Preserve the task planner's optimized guide instead of replacing every
  // curve by a new start-to-end Theta* path. Newly blocked guides still use
  // Theta*; all existing footprint/command collision checks remain in place.
  bool supplied_safe = prefer_supplied_path_ && !force_theta_replan_;
  std::vector<coordsW> supplied{{robot_pose.pose.position.x, robot_pose.pose.position.y}};
  unsigned int previous_x = 0, previous_y = 0;
  bool have_previous = false;
  for (auto point = remaining_plan.poses.begin(); supplied_safe && point != goal_end; ++point) {
    const coordsW next{point->pose.position.x, point->pose.position.y};
    const auto previous = supplied.back();
    const int samples = std::max(1, static_cast<int>(std::ceil(
      std::hypot(next.x - previous.x, next.y - previous.y) / (costmap_->getResolution() * .5))));
    for (int j = 0; j <= samples; ++j) {
      const double t = static_cast<double>(j) / samples;
      unsigned int x, y;
      if (!costmap_->worldToMap(previous.x + t * (next.x - previous.x),
        previous.y + t * (next.y - previous.y), x, y) ||
        costmap_->getCost(x, y) >= blocked_cost)
      {
        supplied_safe = false; break;
      }
      if (have_previous && x != previous_x && y != previous_y &&
        (costmap_->getCost(previous_x, y) >= blocked_cost ||
        costmap_->getCost(x, previous_y) >= blocked_cost))
      {
        supplied_safe = false; break;
      }
      previous_x = x; previous_y = y; have_previous = true;
    }
    if (std::hypot(next.x - previous.x, next.y - previous.y) > 1e-9) {
      supplied.push_back(next);
    }
  }
  if (supplied_safe) {
    candidate_source_ = "supplied";
    local_plan_ = linearInterpolation(supplied, costmap_->getResolution());
    setPlanMetadata(local_plan_, planning_global_plan.header.frame_id,
      robot_pose.header.stamp, &goal.pose.orientation);
    // selectLocalPath validates the entire candidate footprint even when
    // hysteresis is disabled. If no safe retained or supplied path exists,
    // try the existing local planner rather than sending the unsafe guide.
    local_plan_ = selectLocalPath(local_plan_, robot_pose);
    if (local_plan_.poses.empty()) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
        "[RPP_REPLAN] reason=supplied_path_rejected next_source=theta_star");
    }
  }
  if (!supplied_safe || local_plan_.poses.empty()) {
    candidate_source_ = "theta_star";
    planner_->setStartAndGoal(robot_pose, goal);
    getPlan(local_plan_);
    if (local_plan_.poses.empty()) {
      path_hysteresis_.reset();
      return local_plan_;
    }
    setPlanMetadata(local_plan_, planning_global_plan.header.frame_id,
      robot_pose.header.stamp, &goal.pose.orientation);
    local_plan_ = selectLocalPath(local_plan_, robot_pose);
    if (local_plan_.poses.empty() && footprint_replan_budget_ms_ > 0.0) {
      // The centre-only proposal failed full-footprint validation. Retry
      // once using exactly the selector's directional pose predicate on
      // neighbour edges and LOS shortcuts. Scope the constraint to this search.
      RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000,
        "[RPP_REPLAN] reason=theta_candidate_rejected next_source=theta_star_footprint");
      const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double, std::milli>(footprint_replan_budget_ms_));
      planner_->search_deadline_ = deadline;
      planner_->pose_safety_ = [this](double x, double y, double heading) {
          return isRetainedPathPoseSafe(x, y, heading);
        };
      struct RestoreSearch
      {
        theta_star::ThetaStar & planner;
        ~RestoreSearch()
        {
          planner.pose_safety_ = {};
          planner.search_deadline_ = std::chrono::steady_clock::time_point::max();
        }
      } restore{*planner_};
      candidate_source_ = "theta_star_footprint";
      // Use the constrained raw edges; unconstrained corner rounding can
      // otherwise reintroduce the rejected geometry. Full selection still
      // checks every continuous segment and its terminal orientation.
      std::vector<coordsW> raw;
      if (planner_->generatePath(raw) && std::chrono::steady_clock::now() < deadline) {
        local_plan_ = linearInterpolation(raw, costmap_->getResolution());
        setPlanMetadata(local_plan_, planning_global_plan.header.frame_id,
          robot_pose.header.stamp, &goal.pose.orientation);
        local_plan_ = selectLocalPath(local_plan_, robot_pose);
      }
      if (local_plan_.poses.empty() || std::chrono::steady_clock::now() >= deadline) {
        local_plan_.poses.clear();
        path_hysteresis_.reset();
        RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000,
          "[RPP_REPLAN] reason=footprint_retry_failed_or_budget_exhausted");
      }
    }
  }
  if (!local_plan_.poses.empty() &&
    (!have_last_planning_goal_ || path_hysteresis_.decision().switched ||
    path_hysteresis_.decision().reason == "horizon_continue" ||
    path_hysteresis_.decision().reason == "initial"))
  {
    anchor_start_ = closest_idx;
    anchor_end_ = closest_idx + std::distance(remaining_plan.poses.begin(), goal_end) - 1;
    anchor_pose_ = planning_global_plan.poses[anchor_start_];
    last_planning_goal_ = goal;
    have_last_planning_goal_ = true;
  }
  return local_plan_;
}

nav_msgs::msg::Path RegulatedPurePursuitController::selectLocalPath(
  const nav_msgs::msg::Path & candidate, const geometry_msgs::msg::PoseStamped & robot_pose)
{
  const double now = std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
  auto chosen = path_hysteresis_.select(candidate, robot_pose, *costmap_, now,
    planner_->w_euc_cost_, planner_->w_traversal_cost_,
    [this](double x, double y, double heading) {
      return isRetainedPathPoseSafe(x, y, heading);
    });
  const auto & choice = path_hysteresis_.decision();
  if (log_path_trace_) {
    RCLCPP_INFO(logger_, "[RPP_TRACE_PLAN] selection source=%s frame=%s poses=%zu "
      "first=(%.3f,%.3f) last=(%.3f,%.3f) valid=%d cost=%.3f reason=%s",
      candidate_source_.c_str(), candidate.header.frame_id.c_str(), candidate.poses.size(),
      candidate.poses.empty() ? 0.0 : candidate.poses.front().pose.position.x,
      candidate.poses.empty() ? 0.0 : candidate.poses.front().pose.position.y,
      candidate.poses.empty() ? 0.0 : candidate.poses.back().pose.position.x,
      candidate.poses.empty() ? 0.0 : candidate.poses.back().pose.position.y,
      choice.candidate_valid, choice.candidate_cost, choice.reason.c_str());
  }
  if (log_path_switch_) {
    // Both switches and repeated holds are throttled; normal operation logs nothing.
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000,
      "path_selection current=%llu candidate=%llu J_current=%.4f J_candidate=%.4f "
      "switch_penalty=%.4f current_valid=%d candidate_valid=%d switched=%d reason=%s",
      static_cast<unsigned long long>(choice.current_id),
      static_cast<unsigned long long>(choice.candidate_id), choice.current_cost,
      choice.candidate_cost, path_hysteresis_.switch_penalty, choice.current_valid,
      choice.candidate_valid, choice.switched, choice.reason.c_str());
  }
  // A retained path has today's common endpoint, stamp, and final orientation.
  chosen.header = candidate.header;
  for (auto & point : chosen.poses) {point.header = chosen.header;}
  if (!chosen.poses.empty() && !candidate.poses.empty()) {
    chosen.poses.back().pose.orientation = candidate.poses.back().pose.orientation;
  }
  return chosen;
}

void RegulatedPurePursuitController::getPlan(nav_msgs::msg::Path & path)
{
  std::vector<coordsW> tmp_path;
  if (planner_->isUnsafeToPlan()) {
    RCLCPP_ERROR(logger_, "Start or goal pose is blocked at the configured cost threshold");
    path.poses.clear();
  } else if (planner_->generatePath(tmp_path)) {
    path = linearInterpolation(smoothLocalPath(tmp_path), planner_->costmap_->getResolution());
  } else {
    RCLCPP_ERROR(logger_, "Could not generate path between the given poses");
    path.poses.clear();
  }
}

std::vector<coordsW> RegulatedPurePursuitController::smoothLocalPath(
  const std::vector<coordsW> & path)
{
  const auto blocked_cost = block_inscribed_cost_ ?
    nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE : nav2_costmap_2d::LETHAL_OBSTACLE;
  auto safe = [&](const coordsW & a, const coordsW & b, unsigned char & peak) {
      const int count = std::max(1, static_cast<int>(std::ceil(
        std::hypot(b.x - a.x, b.y - a.y) / (costmap_->getResolution() / 3.0))));
      unsigned int px = 0, py = 0;
      bool previous = false;
      for (int i = 0; i <= count; ++i) {
        const double t = static_cast<double>(i) / count;
        unsigned int x, y;
        if (!costmap_->worldToMap(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), x, y)) {
          return false;
        }
        const auto cost = costmap_->getCost(x, y);
        if (cost >= blocked_cost) {return false;}
        if (previous && x != px && y != py &&
          (costmap_->getCost(px, y) >= blocked_cost ||
          costmap_->getCost(x, py) >= blocked_cost))
        {
          return false;
        }
        peak = std::max(peak, cost); px = x; py = y; previous = true;
      }
      return true;
    };
  unsigned char first_peak = 0;
  if (path.size() > 1 && !safe(path.front(), path[1], first_peak)) {return {};}
  auto current = path;
  for (int iteration = 0; iteration < local_path_smoothing_iterations_ && current.size() > 2;
    ++iteration)
  {
    std::vector<coordsW> result{current.front()};
    for (size_t i = 1; i + 1 < current.size(); ++i) {
      const auto & a = current[i - 1];
      const auto & b = current[i];
      const auto & c = current[i + 1];
      unsigned char original_peak = 0;
      bool rounded = false;
      if (safe(result.back(), b, original_peak) && safe(b, c, original_peak)) {
        for (double factor : {.25, .125, .0625, .03125}) {
          const coordsW entry{b.x + factor * (a.x - b.x), b.y + factor * (a.y - b.y)};
          const coordsW exit{b.x + factor * (c.x - b.x), b.y + factor * (c.y - b.y)};
          unsigned char peak = 0;
          if (safe(result.back(), entry, peak) && safe(entry, exit, peak) &&
            safe(exit, c, peak) && peak <= original_peak)
          {
            result.push_back(entry); result.push_back(exit); rounded = true; break;
          }
        }
      }
      if (!rounded) {result.push_back(b);}
    }
    result.push_back(current.back()); current = std::move(result);
  }
  return current;
}

nav_msgs::msg::Path RegulatedPurePursuitController::linearInterpolation(
  const std::vector<coordsW> & raw_path,
  const double & dist_bw_points)
{
  nav_msgs::msg::Path pa;
  if (raw_path.empty()) {
    return pa;
  }

  geometry_msgs::msg::PoseStamped p1;
  for (size_t j = 0; j + 1 < raw_path.size(); j++) {
    coordsW pt1 = raw_path[j];
    p1.pose.position.x = pt1.x;
    p1.pose.position.y = pt1.y;
    pa.poses.push_back(p1);

    coordsW pt2 = raw_path[j + 1];
    double distance = std::hypot(pt2.x - pt1.x, pt2.y - pt1.y);
    if (distance < 1e-9) {
      continue;
    }
    int loops = static_cast<int>(distance / dist_bw_points);
    double sin_alpha = (pt2.y - pt1.y) / distance;
    double cos_alpha = (pt2.x - pt1.x) / distance;
    for (int k = 1; k < loops; k++) {
      p1.pose.position.x = pt1.x + k * dist_bw_points * cos_alpha;
      p1.pose.position.y = pt1.y + k * dist_bw_points * sin_alpha;
      pa.poses.push_back(p1);
    }
  }

  // Keep a valid terminal pose even when Theta* returns a single cell. Dropping
  // it prevents the controller from finishing the final position/yaw check.
  p1.pose.position.x = raw_path.back().x;
  p1.pose.position.y = raw_path.back().y;
  pa.poses.push_back(p1);

  return pa;
}

rcl_interfaces::msg::SetParametersResult
RegulatedPurePursuitController::dynamicParametersCallback(
  std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  std::lock_guard<std::mutex> lock_reinit(mutex_);

  // Reject invalid new settings before mutating any controller state.
  for (const auto & parameter : parameters) {
    const auto name = parameter.get_name();
    if (name == plugin_name_ + ".w_traversal_cost" || name == plugin_name_ + ".w_euc_cost") {
      if (parameter.get_type() != ParameterType::PARAMETER_DOUBLE ||
        !std::isfinite(parameter.as_double()) || parameter.as_double() < 0.0 ||
        (name == plugin_name_ + ".w_euc_cost" && parameter.as_double() == 0.0))
      {
        result.successful = false;
        result.reason = "Theta* weights require finite double w_traversal_cost >= 0 and w_euc_cost > 0";
        return result;
      }
    }
    if (name == plugin_name_ + ".enable_path_hysteresis" || name == plugin_name_ + ".log_path_switch" ||
      name == plugin_name_ + ".log_path_trace" ||
      name == plugin_name_ + ".switch_only_on_obstacle") {
      if (parameter.get_type() != ParameterType::PARAMETER_BOOL) {
        result.successful = false; result.reason = "Path hysteresis flags must be boolean"; return result;
      }
    }
    if (name == plugin_name_ + ".switch_penalty" || name == plugin_name_ + ".min_switch_interval") {
      if (parameter.get_type() != ParameterType::PARAMETER_DOUBLE ||
        !std::isfinite(parameter.as_double()) || parameter.as_double() < 0.0)
      {
        result.successful = false;
        result.reason = "Path switch penalty and interval must be finite nonnegative doubles";
        return result;
      }
    }
    if (name == plugin_name_ + ".local_path_smoothing_iterations" &&
      (parameter.get_type() != ParameterType::PARAMETER_INTEGER ||
      parameter.as_int() < 0 || parameter.as_int() > 5))
    {
      result.successful = false;
      result.reason = "local_path_smoothing_iterations must be between 0 and 5";
      return result;
    }
    if (name == plugin_name_ + ".rotation_accel_gain" ||
      name == plugin_name_ + ".rotation_damping_gain" ||
      name == plugin_name_ + ".tracking_angular_vel_limit")
    {
      if (parameter.get_type() != ParameterType::PARAMETER_DOUBLE ||
        !std::isfinite(parameter.as_double()) || parameter.as_double() < 0.0 ||
        (name != plugin_name_ + ".rotation_damping_gain" && parameter.as_double() == 0.0))
      {
        result.successful = false;
        result.reason = "Invalid heading control gain or tracking angular velocity limit";
        return result;
      }
    }
    if (name == plugin_name_ + ".backup_recovery_trigger_cost" ||
      name == plugin_name_ + ".backup_recovery_distance" ||
      name == plugin_name_ + ".backup_recovery_speed")
    {
      if (parameter.get_type() != ParameterType::PARAMETER_DOUBLE ||
        !std::isfinite(parameter.as_double()) || parameter.as_double() <= 0.0 ||
        (name == plugin_name_ + ".backup_recovery_trigger_cost" &&
        parameter.as_double() > LETHAL_OBSTACLE))
      {
        result.successful = false;
        result.reason = "Invalid backup recovery parameter";
        return result;
      }
    }
    if (parameter.get_name() != plugin_name_ + ".rotate_to_heading_hysteresis" &&
      parameter.get_name() != plugin_name_ + ".rotate_to_heading_direction_lock_angle") {continue;}
    if (parameter.get_type() != ParameterType::PARAMETER_DOUBLE ||
      !std::isfinite(parameter.as_double()) || parameter.as_double() < 0.0 ||
      (parameter.get_name() == plugin_name_ + ".rotate_to_heading_direction_lock_angle" &&
      parameter.as_double() >= M_PI_2))
    {
      result.successful = false;
      result.reason = "Invalid heading hysteresis or direction lock angle";
      return result;
    }
  }

  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();
    if (name == plugin_name_ + ".w_traversal_cost") {
      planner_->w_traversal_cost_ = parameter.as_double();
      path_hysteresis_.reset();
    } else if (name == plugin_name_ + ".w_euc_cost") {
      planner_->w_euc_cost_ = parameter.as_double();
      path_hysteresis_.reset();
    }
    if (name == plugin_name_ + ".enable_path_hysteresis") {
      path_hysteresis_.enabled = parameter.as_bool();
      path_hysteresis_.reset();
    } else if (name == plugin_name_ + ".log_path_switch") {
      log_path_switch_ = parameter.as_bool();
    } else if (name == plugin_name_ + ".log_path_trace") {
      log_path_trace_ = parameter.as_bool();
    } else if (name == plugin_name_ + ".switch_penalty") {
      path_hysteresis_.switch_penalty = parameter.as_double();
    } else if (name == plugin_name_ + ".min_switch_interval") {
      path_hysteresis_.min_switch_interval = parameter.as_double();
    } else if (name == plugin_name_ + ".switch_only_on_obstacle") {
      path_hysteresis_.switch_only_on_obstacle = parameter.as_bool();
      path_hysteresis_.reset();
    } else if (name == plugin_name_ + ".block_inscribed_cost") {
      block_inscribed_cost_ = parameter.as_bool();
      planner_->block_inscribed_cost_ = block_inscribed_cost_;
      path_hysteresis_.reset();
    }


    if (name == plugin_name_ + ".local_path_smoothing_iterations") {
      local_path_smoothing_iterations_ = static_cast<int>(parameter.as_int());
    }
    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == plugin_name_ + ".inflation_cost_scaling_factor") {
        if (parameter.as_double() <= 0.0) {
          RCLCPP_WARN(
            logger_, "The value inflation_cost_scaling_factor is incorrectly set, "
            "it should be >0. Ignoring parameter update.");
          continue;
        }
        inflation_cost_scaling_factor_ = parameter.as_double();
      } else if (name == plugin_name_ + ".desired_linear_vel") {
        desired_linear_vel_ = parameter.as_double();
        base_desired_linear_vel_ = parameter.as_double();
      } else if (name == plugin_name_ + ".lookahead_dist") {
        lookahead_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_lookahead_dist") {
        max_lookahead_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".min_lookahead_dist") {
        min_lookahead_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".lookahead_time") {
        lookahead_time_ = parameter.as_double();
      } else if (name == plugin_name_ + ".rotate_to_heading_angular_vel") {
        rotate_to_heading_angular_vel_ = parameter.as_double();
      } else if (name == plugin_name_ + ".min_approach_linear_velocity") {
        min_approach_linear_velocity_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_allowed_time_to_collision_up_to_carrot") {
        max_allowed_time_to_collision_up_to_carrot_ = parameter.as_double();
      } else if (name == plugin_name_ + ".cost_scaling_dist") {
        cost_scaling_dist_ = parameter.as_double();
      } else if (name == plugin_name_ + ".cost_scaling_gain") {
        cost_scaling_gain_ = parameter.as_double();
      } else if (name == plugin_name_ + ".regulated_linear_scaling_min_radius") {
        regulated_linear_scaling_min_radius_ = parameter.as_double();
      } else if (name == plugin_name_ + ".transform_tolerance") {
        double transform_tolerance = parameter.as_double();
        transform_tolerance_ = tf2::durationFromSec(transform_tolerance);
      } else if (name == plugin_name_ + ".regulated_linear_scaling_min_speed") {
        regulated_linear_scaling_min_speed_ = parameter.as_double();
      } else if (name == plugin_name_ + ".max_angular_accel") {
        max_angular_accel_ = parameter.as_double();
      } else if (name == plugin_name_ + ".rotation_accel_gain") {
        rotation_accel_gain_ = parameter.as_double();
      } else if (name == plugin_name_ + ".rotation_damping_gain") {
        rotation_damping_gain_ = parameter.as_double();
      } else if (name == plugin_name_ + ".tracking_angular_vel_limit") {
        tracking_angular_vel_limit_ = parameter.as_double();
      } else if (name == plugin_name_ + ".rotate_to_heading_min_angle") {
        rotate_to_heading_min_angle_ = parameter.as_double();
      } else if (name == plugin_name_ + ".backup_recovery_trigger_cost") {
        backup_recovery_trigger_cost_ = parameter.as_double();
      } else if (name == plugin_name_ + ".backup_recovery_distance") {
        backup_recovery_distance_ = parameter.as_double();
      } else if (name == plugin_name_ + ".backup_recovery_speed") {
        backup_recovery_speed_ = parameter.as_double();
      } else if (name == plugin_name_ + ".rotate_to_heading_hysteresis") {
        rotate_to_heading_hysteresis_ = parameter.as_double();
      } else if (name == plugin_name_ + ".rotate_to_heading_direction_lock_angle") {
        rotate_to_heading_direction_lock_angle_ = parameter.as_double();
        rotation_direction_ = 0.0;
      }
    } else if (type == ParameterType::PARAMETER_BOOL) {
      if (name == plugin_name_ + ".prefer_supplied_path") {
        prefer_supplied_path_ = parameter.as_bool();
      }
      if (name == plugin_name_ + ".use_backup_recovery") {
        use_backup_recovery_ = parameter.as_bool();
        backup_active_ = false;
        backup_exhausted_ = false;
      } else if (name == plugin_name_ + ".use_rotate_to_goal_heading") {
        use_rotate_to_goal_heading_ = parameter.as_bool();
        reached_xy_tolerance_ = false;
      } else if (name == plugin_name_ + ".stateful") {
        stateful_ = parameter.as_bool();
        reached_xy_tolerance_ = false;
        rotating_to_path_ = false;
        rotation_direction_ = 0.0;
      } else if (name == plugin_name_ + ".use_velocity_scaled_lookahead_dist") {
        use_velocity_scaled_lookahead_dist_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".use_regulated_linear_velocity_scaling") {
        use_regulated_linear_velocity_scaling_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".use_cost_regulated_linear_velocity_scaling") {
        use_cost_regulated_linear_velocity_scaling_ = parameter.as_bool();
      } else if (name == plugin_name_ + ".use_rotate_to_heading") {
        if (parameter.as_bool() && allow_reversing_) {
          RCLCPP_WARN(
            logger_, "Both use_rotate_to_heading and allow_reversing "
            "parameter cannot be set to true. Rejecting parameter update.");
          continue;
        }
        use_rotate_to_heading_ = parameter.as_bool();
        rotating_to_path_ = false;
        rotation_direction_ = 0.0;
      } else if (name == plugin_name_ + ".allow_reversing") {
        if (use_rotate_to_heading_ && parameter.as_bool()) {
          RCLCPP_WARN(
            logger_, "Both use_rotate_to_heading and allow_reversing "
            "parameter cannot be set to true. Rejecting parameter update.");
          continue;
        }
        allow_reversing_ = parameter.as_bool();
      }
    }
  }

  result.successful = true;
  return result;
}

}  // namespace nav2_regulated_pure_pursuit_controller

// Register this controller as a nav2_core plugin
PLUGINLIB_EXPORT_CLASS(
  nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController,
  nav2_core::Controller)