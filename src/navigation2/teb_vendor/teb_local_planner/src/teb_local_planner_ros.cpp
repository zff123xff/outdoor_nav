/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2016,
 *  TU Dortmund - Institute of Control Theory and Systems Engineering.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the institute nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Christoph Rösmann
 *********************************************************************/

#include "teb_local_planner/teb_local_planner_ros.h"
#include "nav2_util/nav_stage_probe.hpp"
#include "teb_local_planner/grid_cell_obstacle.h"
#include "nav2_costmap_2d/current_obstacle_source.hpp"
#include "teb_local_planner/path_progress.h"

//#include <tf_conversions/tf_eigen.h>
#include <chrono>
#include <algorithm>
#include <cmath>
#include "nav2_util/planar_frame_utils.hpp"

#include <string>

// pluginlib macros
#include <pluginlib/class_list_macros.hpp>

#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/factory.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/solvers/csparse/linear_solver_csparse.h"

#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav_2d_utils/tf_help.hpp>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

using nav2_util::declare_parameter_if_not_declared;

namespace teb_local_planner
{
  

TebLocalPlannerROS::TebLocalPlannerROS() 
    : costmap_ros_(nullptr), tf_(nullptr), cfg_(new TebConfig()), costmap_model_(nullptr),
                                           custom_via_points_active_(false),
                                           last_preferred_rotdir_(RotType::none), initialized_(false)
{
}


TebLocalPlannerROS::~TebLocalPlannerROS()
{
}

void TebLocalPlannerROS::initialize(nav2_util::LifecycleNode::SharedPtr node)
{
  // check if the plugin is already initialized
  if(!initialized_)
  {	
    cfg_->declareParameters(node, name_);

    // get parameters of TebConfig via the nodehandle and override the default config
    cfg_->loadRosParamFromNodeHandle(node, name_);
    declare_parameter_if_not_declared(node, name_ + ".require_goal_heading", rclcpp::ParameterValue(false));
    node->get_parameter(name_ + ".require_goal_heading", require_goal_heading_);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_enabled", rclcpp::ParameterValue(false));
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_enter_angle", rclcpp::ParameterValue(heading_alignment::pi / 2.));
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_exit_angle", rclcpp::ParameterValue(heading_alignment::pi / 9.));
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_lookahead", rclcpp::ParameterValue(0.6));
    node->get_parameter(name_ + ".heading_alignment_enabled", heading_alignment_enabled_);
    node->get_parameter(name_ + ".heading_alignment_enter_angle", heading_alignment_enter_angle_);
    node->get_parameter(name_ + ".heading_alignment_exit_angle", heading_alignment_exit_angle_);
    node->get_parameter(name_ + ".heading_alignment_lookahead", heading_alignment_lookahead_);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_stop_speed", rclcpp::ParameterValue(0.05));
    node->get_parameter(name_ + ".heading_alignment_stop_speed", alignment_motion_config_.stop_speed);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_resume_stop_speed", rclcpp::ParameterValue(0.15));
    node->get_parameter(name_ + ".heading_alignment_resume_stop_speed", alignment_motion_config_.resume_stop_speed);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_hard_stop_speed", rclcpp::ParameterValue(0.25));
    node->get_parameter(name_ + ".heading_alignment_hard_stop_speed", alignment_motion_config_.hard_stop_speed);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_filter_tau", rclcpp::ParameterValue(0.15));
    node->get_parameter(name_ + ".heading_alignment_filter_tau", alignment_motion_config_.filter_tau);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_settle_time", rclcpp::ParameterValue(0.15));
    node->get_parameter(name_ + ".heading_alignment_settle_time", alignment_motion_config_.settle_time);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_stop_confirm_count",rclcpp::ParameterValue(3));
    node->get_parameter(name_ + ".heading_alignment_stop_confirm_count",alignment_motion_config_.stop_confirm_count);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_resume_confirm_count",rclcpp::ParameterValue(3));
    node->get_parameter(name_ + ".heading_alignment_resume_confirm_count",alignment_motion_config_.resume_confirm_count);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_opposite_yaw_rate", rclcpp::ParameterValue(0.05));
    node->get_parameter(name_ + ".heading_alignment_opposite_yaw_rate", alignment_motion_config_.opposite_yaw_rate);
    declare_parameter_if_not_declared(node, name_ + ".heading_alignment_max_sample_gap", rclcpp::ParameterValue(0.20));
    node->get_parameter(name_ + ".heading_alignment_max_sample_gap", alignment_motion_config_.max_sample_gap);
    if (heading_alignment_enabled_ &&
        (!(heading_alignment_exit_angle_ > 0.) ||
         !(heading_alignment_enter_angle_ > heading_alignment_exit_angle_) ||
         !(heading_alignment_enter_angle_ < heading_alignment::pi) ||
         !std::isfinite(heading_alignment_lookahead_) || !(heading_alignment_lookahead_ > 0.) ||
         !alignment_motion_config_.valid() ||
         cfg_->robot.min_turning_radius != 0. || cfg_->robot.cmd_angle_instead_rotvel ||
         cfg_->robot.max_vel_y != 0.)) {
      throw nav2_core::PlannerException("Invalid TEB heading alignment configuration");
    }
    resetHeadingAlignment();
    RCLCPP_INFO(logger_, "TEB heading alignment enabled=%d enter=%.3f exit=%.3f lookahead=%.2f",
      heading_alignment_enabled_, heading_alignment_enter_angle_,
      heading_alignment_exit_angle_, heading_alignment_lookahead_);
    RCLCPP_INFO(logger_, "TEB alignment motion: stop=%.3f resume_stop=%.3f hard_stop=%.3f tau=%.3f "
      "settle=%.3f opposite_yaw=%.3f max_gap=%.3f stop_n=%d resume_n=%d",
      alignment_motion_config_.stop_speed, alignment_motion_config_.resume_stop_speed,
      alignment_motion_config_.hard_stop_speed, alignment_motion_config_.filter_tau,
      alignment_motion_config_.settle_time, alignment_motion_config_.opposite_yaw_rate,
      alignment_motion_config_.max_sample_gap,
      alignment_motion_config_.stop_confirm_count, alignment_motion_config_.resume_confirm_count);
    // This integration has one obstacle source: the live local costmap.
    if (!cfg_->obstacles.include_costmap_obstacles || cfg_->obstacles.include_dynamic_obstacles) {
      throw nav2_core::PlannerException("TEB requires lethal costmap obstacles and no external dynamic obstacles");
    }
    
    // Establish the costmap-owned padded polygon before creating planners.
    costmap_ = costmap_ros_->getCostmap();
    costmap_model_ = std::make_shared<LethalFootprintChecker>(costmap_);
    cfg_->map_frame = costmap_ros_->getGlobalFrameID();
    footprint_spec_ = costmap_ros_->getRobotFootprint();
    nav2_costmap_2d::calculateMinAndMaxDistances(footprint_spec_, robot_inscribed_radius_, robot_circumscribed_radius);
    if (cfg_->obstacles.segment_obstacle_constraints) {
      if (cfg_->obstacles.legacy_obstacle_association)
        throw nav2_core::PlannerException("Segment obstacle constraints require non-legacy association");
      refreshFootprint();
      RCLCPP_INFO(logger_, "TEB segment obstacles enabled; padded costmap footprint, sample_step=%.3f",
        cfg_->obstacles.segment_sample_step);
    }
    // reserve some memory for obstacles
    obstacles_.reserve(500);
        
    // create the planner instance
    if (cfg_->hcp.enable_homotopy_class_planning)
    {
      planner_ = PlannerInterfacePtr(new HomotopyClassPlanner(node, *cfg_.get(), &obstacles_, visualization_, &via_points_));
      RCLCPP_INFO(logger_, "Parallel planning in distinctive topologies enabled.");
    }
    else
    {
      planner_ = PlannerInterfacePtr(new TebOptimalPlanner(node, *cfg_.get(), &obstacles_, visualization_, &via_points_));
      RCLCPP_INFO(logger_, "Parallel planning in distinctive topologies disabled.");
    }
    
    RCLCPP_INFO(logger_, "TEB: direct lethal-cell obstacles, unknown cells allowed");

    // Add callback for dynamic parameters
    dyn_params_handler = node->add_on_set_parameters_callback(
      std::bind(&TebConfig::dynamicParametersCallback, std::ref(cfg_), std::placeholders::_1));

    // validate optimization footprint and costmap footprint
    validateFootprints(cfg_->robot_model->getInscribedRadius(), robot_inscribed_radius_, cfg_->obstacles.min_obstacle_dist);
        
    // setup callback for custom via-points
    via_points_sub_ = node->create_subscription<nav_msgs::msg::Path>(
                "via_points", 
                rclcpp::SystemDefaultsQoS(),
                std::bind(&TebLocalPlannerROS::customViaPointsCB, this, std::placeholders::_1));
    
    // initialize failure detector
    //rclcpp::Node::SharedPtr nh_move_base("~");
    double controller_frequency = 5;
    node->get_parameter("controller_frequency", controller_frequency);
    failure_detector_.setBufferLength(std::round(cfg_->recovery.oscillation_filter_duration*controller_frequency));
    
    // set initialized flag
    initialized_ = true;

    // Initialize the oscillation recovery timer using the node clock.
    time_last_oscillation_ = clock_->now();
    RCLCPP_DEBUG(logger_, "teb_local_planner plugin initialized.");
  }
  else
  {
    RCLCPP_INFO(logger_, "teb_local_planner has already been initialized, doing nothing.");
  }
}

void TebLocalPlannerROS::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
  nh_ = parent;

  auto node = nh_.lock();
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  costmap_ros_ = costmap_ros;
  tf_ = tf;
  name_ = name;

  initialize(node);
  visualization_ = std::make_shared<TebVisualization>(node, *cfg_);
  visualization_->on_configure();
  planner_->setVisualization(visualization_);
  
  return;
}

void TebLocalPlannerROS::setPlan(const nav_msgs::msg::Path & orig_global_plan)
{
  // check if plugin is initialized
  if(!initialized_)
  {
    RCLCPP_ERROR(logger_, "teb_local_planner has not been initialized, please call initialize() before using this planner");
    return;
  }

  // Ordinary replans keep an active turn direction. A materially different
  // mission endpoint resets it; guide changes are also handled by State.
  bool new_endpoint = source_plan_size_ == 0 || orig_global_plan.poses.empty();
  if (!new_endpoint) {
    const auto & old_goal = mission_endpoint_;
    const auto & new_goal = orig_global_plan.poses.back();
    new_endpoint = old_goal.header.frame_id != orig_global_plan.header.frame_id ||
      std::hypot(old_goal.pose.position.x - new_goal.pose.position.x,
        old_goal.pose.position.y - new_goal.pose.position.y) > 0.10 ||
      (require_goal_heading_ && std::abs(heading_alignment::wrap(
        tf2::getYaw(old_goal.pose.orientation) - tf2::getYaw(new_goal.pose.orientation))) > 0.20);
  }
  if (new_endpoint) {
    collision_feedback_.clear();
    collision_horizon_.reset();
    if (heading_alignment_.active()) {planner_->clearPlanner();}
    resetHeadingAlignment();
  }

  source_plan_size_ = orig_global_plan.poses.size();
  projected_full_count_ = 0;
  progress_fraction_ = -1.;  // New source plan: reacquire along the route.
  if (source_plan_size_ != 0) {
    mission_endpoint_ = orig_global_plan.poses.back();
    mission_endpoint_.header = orig_global_plan.header;
  }

  // store the global plan
  global_plan_.clear();
  global_plan_.reserve(orig_global_plan.poses.size());
  for(const auto &in_pose :orig_global_plan.poses) {
    geometry_msgs::msg::PoseStamped out_pose;
    out_pose.pose = in_pose.pose;
    out_pose.header = orig_global_plan.header;
    global_plan_.push_back(out_pose);
  }

  // we do not clear the local planner here, since setPlan is called frequently whenever the global planner updates the plan.
  // the local planner checks whether it is required to reinitialize the trajectory or not within each velocity computation step.  
            
  return;
}


void TebLocalPlannerROS::setProjectedGuide(const nav_msgs::msg::Path & guide, bool reset_band)
{
  if (!initialized_ || guide.header.frame_id != cfg_->map_frame ||
      guide.poses.empty() || guide.poses.size() != source_plan_size_) {
    throw nav2_core::PlannerException("TEB invalid projected cycle guide");
  }
  // Keep the same monotonically pruned prefix across cycle projections.
  // New source plans and large localization jumps may reacquire the guide.
  size_t pruned = 0;
  if (!reset_band && projected_full_count_ == guide.poses.size() &&
      global_plan_.size() <= projected_full_count_) {
    pruned = projected_full_count_ - global_plan_.size();
  }
  if (reset_band || projected_full_count_ != guide.poses.size()) {
    progress_fraction_ = -1.;
  }
  if (reset_band) {
    collision_feedback_.clear();
    collision_horizon_.reset();
    planner_->clearPlanner();
    resetHeadingAlignment();
    failure_detector_.clear();
    last_preferred_rotdir_ = RotType::none;
    planner_->setPreferredTurningDir(RotType::none);
  }
  projected_full_count_ = guide.poses.size();
  global_plan_.assign(guide.poses.begin() + std::min(pruned, guide.poses.size() - 1),
    guide.poses.end());
}

geometry_msgs::msg::TwistStamped TebLocalPlannerROS::computeVelocityCommands(const geometry_msgs::msg::PoseStamped &pose,
  const geometry_msgs::msg::Twist &velocity, nav2_core::GoalChecker *goal_checker)
{
  // check if plugin initialized
  if(!initialized_)
  {
    throw nav2_core::PlannerException(
      std::string("teb_local_planner has not been initialized, please call initialize() before using this planner")
    );
  }
  geometry_msgs::msg::TwistStamped cmd_vel;
  
  cmd_vel.header.stamp = clock_->now();
  cmd_vel.header.frame_id = costmap_ros_->getBaseFrameID();
  cmd_vel.twist.linear.x = 0;
  cmd_vel.twist.linear.y = 0;
  cmd_vel.twist.angular.z = 0;

  const auto cycle_start = std::chrono::steady_clock::now();
  static thread_local nav_stage_probe::Window probe_window;
  nav_stage_probe::Trace probe(probe_window,logger_,"TEB_CONTROL_TRACE",100.);
  probe.arm(static_cast<int64_t>(pose.header.stamp.sec)*1000000000LL + pose.header.stamp.nanosec);
  // Read server timing before taking the TEB config mutex.
  const auto node = nh_.lock();
  double controller_frequency = 0.;
  if (!node || !node->get_parameter("controller_frequency", controller_frequency)) {
    throw nav2_core::PlannerException("TEB controller frequency unavailable");
  }
  const double control_period = commandSweepHorizon(controller_frequency);
  if (!(control_period > 0.)) {
    throw nav2_core::PlannerException("TEB invalid controller frequency");
  }
  std::lock_guard<std::mutex> cfg_lock(cfg_->configMutex());
  probe.mark("config_lock");
  std::lock_guard<std::mutex> via_lock(via_point_mutex_);
  probe.mark("via_lock");
  visualization_->beginCycle();
  // Clear stale accepted paths on any failed attempt. Preserve the current
  // rejected candidate for inspection. Stage one complete snapshot even on
  // early returns or exceptions; no DDS calls on the control thread.
  struct PlanDisplayGuard {
    TebVisualizationPtr visual;
    bool candidate{false};
    bool accepted{false};
    ~PlanDisplayGuard() noexcept {
      try {
        if (!candidate) {visual->clearCandidatePlan();}
        if (!accepted) {visual->clearLocalPlan();}
      } catch (...) {} // diagnostic publication cannot mask control failure
      visual->finishCycle();
    }
  } display{visualization_};
  if (pose.header.frame_id != cfg_->map_frame || !nav2_util::planar_frame_utils::finitePose(pose) ||
      !std::isfinite(velocity.linear.x) || !std::isfinite(velocity.linear.y) ||
      !std::isfinite(velocity.angular.z) || global_plan_.empty() ||
      !goal_checker || !costmap_ros_->isCurrent() ||
      !cfg_->obstacles.include_costmap_obstacles || cfg_->obstacles.include_dynamic_obstacles) {
    throw nav2_core::PlannerException("TEB invalid or stale control snapshot");
  }
  cmd_vel.header.stamp = pose.header.stamp;
  if (rejected_command_pending_) {
    // A previous optimized command was never accepted by ControllerServer.
    // Discard only the local band/ramp, not the mission guide or progress.
    planner_->clearPlanner();
    alignment_motion_gate_.reset();
    alignment_last_wz_ = 0.;
    last_cmd_ = geometry_msgs::msg::Twist{};
    rejected_command_pending_ = false;
    NAV_ASYNC_INFO_THROTTLE(logger_, *clock_, 1000, "[TEB_REJECTED_COMMAND_RESET] discarded unexecuted band");
  }

  // Update for the current goal checker's state
  geometry_msgs::msg::Pose pose_tolerance;
  geometry_msgs::msg::Twist vel_tolerance;
  if (!goal_checker->getTolerances(pose_tolerance, vel_tolerance)) {
    RCLCPP_WARN(logger_, "Unable to retrieve goal checker's tolerances!");
  } else {
    cfg_->goal_tolerance.xy_goal_tolerance = pose_tolerance.position.x;
  }
  
  // Get robot pose
  robot_pose_ = PoseSE2(pose.pose);
  geometry_msgs::msg::PoseStamped robot_pose;
  robot_pose.header = pose.header;
  robot_pose_.toPoseMsg(robot_pose.pose);
  robot_pose.pose.position.z = pose.pose.position.z;
  
  // Get robot velocity
  robot_vel_ = velocity;
  
  probe.mark("snapshot_setup");
  // Match once in the planning frame, advance progress, and extract the forward guide.
  std::vector<geometry_msgs::msg::PoseStamped> transformed_plan;
  int goal_idx;
  double next_guide_distance = 0.;
  const double base_lookahead = cfg_->trajectory.max_global_plan_lookahead_dist;
  const double active_lookahead = collision_horizon_.effective(base_lookahead);
  geometry_msgs::msg::TransformStamped tf_plan_to_global;
  if (!transformGlobalPlan(global_plan_, robot_pose, *costmap_, cfg_->map_frame, active_lookahead,
                           transformed_plan, &goal_idx, &tf_plan_to_global, &next_guide_distance))
  {
    throw nav2_core::PlannerException(
      std::string("Could not transform the global plan to the frame of the controller")
    );
  }

  probe.mark("transform_guide");
  // Heading alignment precedes recovery shortening and TEB optimization.
  // The goal checker still owns final mission position/yaw; near the final
  // position leave endpoint handling to the normal controller.
  if (heading_alignment_enabled_) {
    if (cfg_->robot.min_turning_radius != 0. || cfg_->robot.cmd_angle_instead_rotvel ||
        cfg_->robot.max_vel_y != 0.) {
      resetHeadingAlignment();
      throw nav2_core::PlannerException("TEB heading alignment requires in-place rotation");
    }
    const bool was_active = heading_alignment_.active();
    double guide_heading = 0., turn = 0.;
    const bool near_goal = !transformed_plan.empty() &&
      goal_idx == static_cast<int>(global_plan_.size()) - 1 &&
      std::hypot(transformed_plan.back().pose.position.x - robot_pose_.x(),
        transformed_plan.back().pose.position.y - robot_pose_.y()) <=
        cfg_->goal_tolerance.xy_goal_tolerance;
    if (!near_goal && heading_alignment::pathHeading(transformed_plan.size(),
        [&](size_t i) {return transformed_plan[i].pose.position;},
        robot_pose_.x(), robot_pose_.y(), heading_alignment_lookahead_, guide_heading)) {
      turn = heading_alignment_.update(guide_heading, robot_pose_.theta(),
        heading_alignment_enter_angle_, heading_alignment_exit_angle_);
    } else {
      heading_alignment_.reset();
    }

    if (heading_alignment_.active()) {
      const bool entering = !was_active || alignment_last_turn_ * turn < 0.;
      if (entering) {
        planner_->clearPlanner();
        failure_detector_.clear();
        last_preferred_rotdir_ = RotType::none;
        planner_->setPreferredTurningDir(RotType::none);
        alignment_last_wz_ = 0.;
        alignment_motion_gate_.reset();
        alignment_last_tick_ = cycle_start;
        NAV_ASYNC_INFO(logger_, "[TEB_HEADING_ALIGN] enter turn_deg=%.1f", turn * 180. / heading_alignment::pi);
      }
      refreshFootprint();
      alignment_last_turn_ = turn;
      const double speed = std::hypot(velocity.linear.x, velocity.linear.y);
      const double elapsed = std::chrono::duration<double>(
        cycle_start - alignment_last_tick_).count();
      alignment_last_tick_ = cycle_start;
      const bool can_turn = alignment_motion_gate_.update(speed, velocity.angular.z,
        turn, elapsed, alignment_motion_config_);
      const bool stopping_rotation = velocity.angular.z * turn < 0. &&
        std::abs(velocity.angular.z) > alignment_motion_config_.opposite_yaw_rate;
      if (can_turn) {
        cmd_vel.twist.angular.z = heading_alignment::angularCommand(turn, alignment_last_wz_,
          cfg_->robot.max_vel_theta, cfg_->robot.acc_lim_theta, std::clamp(elapsed, 0., 0.05));
      }
      const double wz = cmd_vel.twist.angular.z;
      // Two independent gates: all remaining orientations must be feasible,
      // and the actual command must pass the ordinary short-horizon sweep.
      // Waiting cycles also check the current footprint with a zero command.
      try {
        if (wz != 0.) checkAlignmentRotation(turn);
        checkCommandSweep(cmd_vel.twist, control_period);
      } catch (...) {
        alignment_motion_gate_.reset();
        alignment_last_wz_ = 0.;
        last_cmd_ = geometry_msgs::msg::Twist{};
        NAV_ASYNC_WARN_THROTTLE(logger_, *clock_, 1000,
          "[TEB_HEADING_ALIGN_BLOCKED] turn_deg=%.1f wz=%.3f",
          turn * 180. / heading_alignment::pi, wz);
        throw;
      }
      alignment_last_wz_ = wz;
      last_cmd_ = cmd_vel.twist;
      NAV_ASYNC_INFO_THROTTLE(logger_, *clock_, 1000,
        "[TEB_HEADING_ALIGN] active turn_deg=%.1f vx=0.000 wz=%.3f "
        "phase=%s speed=%.3f filtered_speed=%.3f waiting_translation=%d waiting_rotation=%d",
        turn * 180. / heading_alignment::pi, wz, can_turn ? "turning" : "settling",
        speed, alignment_motion_gate_.filteredSpeed(), !can_turn && !stopping_rotation, stopping_rotation);
      return cmd_vel; // display guard clears old optimized paths
    }
    if (was_active) {
      resetHeadingAlignment();
      planner_->clearPlanner();
      failure_detector_.clear();
      refreshFootprint();
      checkCommandSweep(cmd_vel.twist, control_period);
      last_cmd_ = cmd_vel.twist;
      NAV_ASYNC_INFO(logger_, "[TEB_HEADING_ALIGN] exit; restart TEB with current heading");
      return cmd_vel; // one zero-command cycle before fresh TEB optimization
    }
  }

  // Keep the complete selected guide. Real lethal collisions may extend the
  // next cycle along the source path; failures never truncate the guide.
  configureOscillationRecovery();
  if (!custom_via_points_active_)
    updateViaPointsContainer(transformed_plan, cfg_->trajectory.global_plan_viapoint_sep);
    
  // Return false if the transformed global plan is empty
  if (transformed_plan.empty())
  {
    throw nav2_core::PlannerException(
      std::string("Transformed plan is empty. Cannot determine a local plan.")
    );
  }
              
  // Get current goal point (last point of the transformed plan)
  const geometry_msgs::msg::PoseStamped &goal_point = transformed_plan.back();
  robot_goal_.x() = goal_point.pose.position.x;
  robot_goal_.y() = goal_point.pose.position.y;
  // Local horizon endpoint yaw follows the guide. Only FollowTarget
  // at the mission endpoint carries a mandatory final yaw.
  double goal_yaw = tf2::getYaw(goal_point.pose.orientation);
  if (goal_idx != static_cast<int>(global_plan_.size()) - 1 || !require_goal_heading_) {
    goal_yaw = robot_pose_.theta();
    const auto & end = goal_point.pose.position;
    for (size_t j = transformed_plan.size() - 1; j > 0; --j) {
      const auto & prev = transformed_plan[j - 1].pose.position;
      if (std::hypot(end.x - prev.x, end.y - prev.y) > 1e-5) {
        goal_yaw = std::atan2(end.y - prev.y, end.x - prev.x);
        break;
      }
    }
    if (transformed_plan.size() == 1 &&
        std::hypot(end.x - robot_pose_.x(), end.y - robot_pose_.y()) > 1e-5) {
      goal_yaw = std::atan2(end.y - robot_pose_.y(), end.x - robot_pose_.x());
    }
  }
  robot_goal_.theta() = goal_yaw;
  tf2::Quaternion goal_q; goal_q.setRPY(0., 0., goal_yaw);
  transformed_plan.back().pose.orientation = tf2::toMsg(goal_q);

  // overwrite/update start of the transformed plan with the actual robot position (allows using the plan as initial trajectory)
  if (transformed_plan.size()==1) // plan only contains the goal
  {
    transformed_plan.insert(transformed_plan.begin(), geometry_msgs::msg::PoseStamped()); // insert start (not yet initialized)
  }
  //tf::poseTFToMsg(robot_pose, transformed_plan.front().pose); // update start;
  transformed_plan.front() = robot_pose;
    
  // Use the same padded footprint for the fixed endpoint and optimizer.
  refreshFootprint();
  if (next_guide_distance > 0.) {
    LethalFootprintChecker::Failure endpoint_hit;
    bool start_free = false;
    {
      std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
      geometry_msgs::msg::Pose2D endpoint, start;
      robot_goal_.toPoseMsg(endpoint);
      if (!costmap_model_->isFree(endpoint, footprint_spec_, &endpoint_hit) &&
          endpoint_hit.cell_x >= 0 && endpoint_hit.cell_y >= 0) {
        robot_pose_.toPoseMsg(start);
        start_free = costmap_model_->isFree(start, footprint_spec_);
      }
    }
    if (collision_horizon_.extend(base_lookahead, next_guide_distance, start_free,
        endpoint_hit.cell_x >= 0 && endpoint_hit.cell_y >= 0)) {
      collision_feedback_.remember({endpoint_hit.world_x, endpoint_hit.world_y});
      planner_->clearPlanner();
      last_cmd_ = cmd_vel.twist;
      NAV_ASYNC_WARN_THROTTLE(logger_, *clock_, 1000,
        "[TEB_HORIZON_EXTEND] reason=local_endpoint previous=%.2f next=%.2f cell_world=(%.3f,%.3f)",
        active_lookahead, collision_horizon_.effective(base_lookahead), endpoint_hit.world_x, endpoint_hit.world_y);
      throw nav2_core::PlannerException("TEB local endpoint collision; extending guide next cycle");
    }
  }

  // clear currently existing obstacles
  obstacles_.clear();
  
  const auto perf_elapsed = [](std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
  };
  auto perf_start = std::chrono::steady_clock::now();
  probe.mark("heading_guide_prepare");
  updateObstacleContainerWithCostmap();
  probe.mark("obstacle_inclusive");
  const double obstacle_ms = perf_elapsed(perf_start);
  perf_start = std::chrono::steady_clock::now();

  // The padded footprint was refreshed before the endpoint check.
  // Now perform the actual planning
//   bool success = planner_->plan(robot_pose_, robot_goal_, robot_vel_, cfg_->goal_tolerance.free_goal_vel); // straight line init
  probe.mark("footprint_refresh");
  bool success = planner_->plan(transformed_plan, &robot_vel_, cfg_->goal_tolerance.free_goal_vel);
  probe.mark("plan_inclusive");
  const double plan_ms = perf_elapsed(perf_start);
  perf_start = std::chrono::steady_clock::now();
  if (success) {
    try {
      if (auto single = std::dynamic_pointer_cast<TebOptimalPlanner>(planner_)) {
        display.candidate = visualization_->publishCandidatePlan(single->teb());
      } else if (auto multi = std::dynamic_pointer_cast<HomotopyClassPlanner>(planner_)) {
        if (auto best = multi->bestTeb()) {
          display.candidate = visualization_->publishCandidatePlan(best->teb());
        }
      }
    } catch (...) {}  // visualization is diagnostic only
  }
  if (!success)
  {
    planner_->clearPlanner(); // force reinitialization for next time
    last_cmd_ = cmd_vel.twist;
    
    throw nav2_core::PlannerException(
      std::string("teb_local_planner was not able to obtain a local plan for the current setting.")
    );
  }

  // Check for divergence
  if (planner_->hasDiverged())
  {
    cmd_vel.twist.linear.x = cmd_vel.twist.linear.y = cmd_vel.twist.angular.z = 0;

    // Reset everything to start again with the initialization of new trajectories.
    planner_->clearPlanner();
    NAV_ASYNC_WARN_THROTTLE(logger_, *(clock_), 1, "TebLocalPlannerROS: the trajectory has diverged. Resetting planner...");
    last_cmd_ = cmd_vel.twist;
    throw nav2_core::PlannerException(
      std::string("TebLocalPlannerROS: velocity command invalid (hasDiverged). Resetting planner...")
    );
  }
         
  probe.mark("candidate_divergence");
  const double candidate_ms = perf_elapsed(perf_start);
  // Check the optimized trajectory, including the full extended band.
  perf_start = std::chrono::steady_clock::now();
  refreshFootprint();

  bool feasible;
  bool start_free = false;
  LethalFootprintChecker::Failure collision;
  double feasibility_lock_ms = 0.;
  {
  const auto lock_start = std::chrono::steady_clock::now();
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
  feasibility_lock_ms = perf_elapsed(lock_start);
  const bool extended = collision_horizon_.extended(base_lookahead);
  feasible = planner_->isTrajectoryFeasible(costmap_model_.get(), footprint_spec_,
    robot_inscribed_radius_, robot_circumscribed_radius,
    extended ? -1 : cfg_->trajectory.feasibility_check_no_poses,
    extended ? -1. : cfg_->trajectory.feasibility_check_lookahead_distance, &collision);
  if (!feasible && next_guide_distance > 0. && collision.cell_x >= 0 && collision.cell_y >= 0) {
    geometry_msgs::msg::Pose2D start;
    robot_pose_.toPoseMsg(start);
    start_free = costmap_model_->isFree(start, footprint_spec_);
  }
  }
  if (!feasible)
  {
    // The hard checker returns the real blocking lethal cell. Membership
    // in optimizer input is not proof that a particular g2o edge existed.
    if (collision.cell_x >= 0 && collision.cell_y >= 0) {
      const CollisionFeedback::Cell cell{collision.world_x, collision.world_y};
      bool in_observation_input=false, in_feedback_input=false;
      for (std::size_t j=0;j<obstacles_.size();++j) {
        const auto &p=obstacles_[j]->getCentroid();
        if (!CollisionFeedback::same(cell, {p.x(),p.y()})) continue;
        if (j<current_obstacle_count_) in_observation_input=true;
        else in_feedback_input=true;
      }
      const bool inserted=collision_feedback_.remember(cell);
      NAV_ASYNC_WARN_THROTTLE(logger_, *clock_, 1000,
        "[TEB_COLLISION_FEEDBACK] cell_world=(%.3f,%.3f) in_optimizer_input=%d in_observation_input=%d in_feedback_input=%d new=%d retained=%zu",
        cell.x, cell.y, in_observation_input || in_feedback_input,
        in_observation_input, in_feedback_input, inserted, collision_feedback_.size());
    }
    if (collision_horizon_.extend(base_lookahead, next_guide_distance, start_free,
        collision.cell_x >= 0 && collision.cell_y >= 0)) {
      NAV_ASYNC_WARN_THROTTLE(logger_, *clock_, 1000,
        "[TEB_HORIZON_EXTEND] reason=trajectory_collision previous=%.2f next=%.2f cell_world=(%.3f,%.3f)",
        active_lookahead, collision_horizon_.effective(base_lookahead), collision.world_x, collision.world_y);
    }
    cmd_vel.twist.linear.x = cmd_vel.twist.linear.y = cmd_vel.twist.angular.z = 0;
   
    // now we reset everything to start again with the initialization of new trajectories.
    planner_->clearPlanner();
    last_cmd_ = cmd_vel.twist;
    
    throw nav2_core::PlannerException(
      std::string("TebLocalPlannerROS: trajectory is not feasible. Resetting planner...")
    );
  }

  probe.mark("feasibility_inclusive");
  const double feasibility_ms = perf_elapsed(perf_start);
  perf_start = std::chrono::steady_clock::now();
  // Get the velocity command for this sampling interval
  if (!planner_->getVelocityCommand(cmd_vel.twist.linear.x, cmd_vel.twist.linear.y, cmd_vel.twist.angular.z, cfg_->trajectory.control_look_ahead_poses))
  {
    planner_->clearPlanner();
    last_cmd_ = cmd_vel.twist;
    
    throw nav2_core::PlannerException(
      std::string("TebLocalPlannerROS: velocity command invalid. Resetting planner...")
    );
  }
  
  // Saturate velocity, if the optimization results violates the constraints (could be possible due to soft constraints).
  saturateVelocity(cmd_vel.twist.linear.x, cmd_vel.twist.linear.y, cmd_vel.twist.angular.z, cfg_->robot.max_vel_x, cfg_->robot.max_vel_y,
                   cfg_->robot.max_vel_theta, cfg_->robot.max_vel_x_backwards);

  // convert rot-vel to steering angle if desired (carlike robot).
  // The min_turning_radius is allowed to be slighly smaller since it is a soft-constraint
  // and opposed to the other constraints not affected by penalty_epsilon. The user might add a safety margin to the parameter itself.
  if (cfg_->robot.cmd_angle_instead_rotvel)
  {
    cmd_vel.twist.angular.z = convertTransRotVelToSteeringAngle(cmd_vel.twist.linear.x, cmd_vel.twist.angular.z, cfg_->robot.wheelbase, 0.95*cfg_->robot.min_turning_radius);
    if (!std::isfinite(cmd_vel.twist.angular.z))
    {
      cmd_vel.twist.linear.x = cmd_vel.twist.linear.y = cmd_vel.twist.angular.z = 0;
      last_cmd_ = cmd_vel.twist;
      planner_->clearPlanner();
      throw nav2_core::PlannerException(
        std::string("TebLocalPlannerROS: Resulting steering angle is not finite. Resetting planner...")
      );
    }
  }
  
  checkCommandSweep(cmd_vel.twist, control_period);
  probe.mark("command_sweep");
  const double command_ms = perf_elapsed(perf_start);
  const auto & v = cmd_vel.twist;

  // Store the last command for oscillation detection and recovery.
  last_cmd_ = cmd_vel.twist;
  
  // Now visualize everything    
  perf_start = std::chrono::steady_clock::now();
  try {
    planner_->visualize();
    display.accepted = true;
    visualization_->publishObstacles(obstacles_);
    visualization_->publishViaPoints(via_points_);
    visualization_->publishGlobalPlan(global_plan_);
  } catch (...) {}  // visualization is diagnostic only
  
  probe.mark("visual_stage");
  NAV_ASYNC_INFO_THROTTLE(logger_, *clock_, 1000,
    "[TEB_STAGE_PERF] obstacle_ms=%.2f plan_ms=%.2f candidate_ms=%.2f feasibility_ms=%.2f feasibility_lock_ms=%.2f command_ms=%.2f visualize_ms=%.2f",
    obstacle_ms, plan_ms, candidate_ms, feasibility_ms, feasibility_lock_ms,
    command_ms, perf_elapsed(perf_start));
  NAV_ASYNC_INFO_THROTTLE(logger_, *clock_, 1000,
    "[TEB_CYCLE] obstacles=%zu guide_poses=%zu elapsed_ms=%.2f vx=%.3f wz=%.3f",
    obstacles_.size(), transformed_plan.size(),
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - cycle_start).count(),
    v.linear.x, v.angular.z);
  probe.mark("existing_perf_logs");
  probe.complete();
  return cmd_vel;
}

void TebLocalPlannerROS::resetHeadingAlignment()
{
  heading_alignment_.reset();
  alignment_motion_gate_.reset();
  alignment_last_turn_ = 0.;
  alignment_last_wz_ = 0.;
  alignment_last_tick_ = {};
}

void TebLocalPlannerROS::refreshFootprint()
{
  if(cfg_->robot.is_footprint_dynamic || cfg_->obstacles.segment_obstacle_constraints)
  {
    // Update footprint of the robot and minimum and maximum distance from the center of the robot to its footprint vertices.
    std::vector<geometry_msgs::msg::Point> updated_footprint_spec_ = costmap_ros_->getRobotFootprint();
    if (updated_footprint_spec_ != footprint_spec_) {
      footprint_spec_ = updated_footprint_spec_;
      nav2_costmap_2d::calculateMinAndMaxDistances(footprint_spec_, robot_inscribed_radius_, robot_circumscribed_radius);
    }
    if (cfg_->obstacles.segment_obstacle_constraints) {
      std::vector<lethal_geometry::Point> geometry;
      Point2dContainer vertices;
      geometry.reserve(footprint_spec_.size());
      vertices.reserve(footprint_spec_.size());
      for (const auto &p:footprint_spec_) {
        geometry.push_back({p.x,p.y});
        vertices.emplace_back(p.x,p.y);
      }
      cfg_->obstacles.segment_sample_step=0.5*costmap_model_->resolution();
      if (!lethal_geometry::convex(geometry) ||
          !std::isfinite(cfg_->obstacles.segment_sample_step) ||
          !(cfg_->obstacles.segment_sample_step>0.))
        throw nav2_core::PlannerException("TEB invalid padded costmap footprint or segment resolution");
      // No active graph at this point; both unary and binary edges use this
      // exact padded polygon. Hard checks may refresh it again after solve.
      cfg_->robot_model=std::make_shared<PolygonRobotFootprint>(vertices);
    }
  }
}

void TebLocalPlannerROS::checkAlignmentRotation(double turn)
{
  const double samples = heading_alignment::rotationSampleCount(
    turn, robot_circumscribed_radius, costmap_model_->resolution());
  if (!(samples >= 1.) || samples > 10000.) {
    throw nav2_core::PlannerException("TEB alignment rotation exceeds safety budget");
  }
  const int n = static_cast<int>(samples);
  std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
  geometry_msgs::msg::Pose2D p;
  p.x = robot_pose_.x(); p.y = robot_pose_.y();
  for (int i = 0; i <= n; ++i) {
    const double angle = turn * static_cast<double>(i) / n;
    p.theta = robot_pose_.theta() + angle;
    if (!costmap_model_->isFree(p, footprint_spec_)) {
      planner_->clearPlanner();
      NAV_ASYNC_WARN_THROTTLE(logger_, *clock_, 1000,
        "[TEB_ALIGNMENT_ROTATION_BLOCKED] angle_deg=%.2f pose=(%.3f,%.3f,%.3f)",
        angle * 180. / heading_alignment::pi, p.x, p.y, p.theta);
      throw nav2_core::PlannerException("TEB alignment rotation footprint collision");
    }
  }
}

void TebLocalPlannerROS::checkCommandSweep(
    const geometry_msgs::msg::Twist & v, double control_period)
{
  // The optimizer uses soft penalties; the actual command
  // must also pass a swept padded-footprint check against real occupied cells.
  // The constant command represents one nominal control period.
  // Longer-range feasibility is checked on the time-varying TEB band.
  // This is NOT a braking or communication-loss guarantee.
  if (!std::isfinite(v.linear.x) || !std::isfinite(v.linear.y) ||
      !std::isfinite(v.angular.z) || !(cfg_->robot.acc_lim_x > 0.) ||
      !(cfg_->robot.acc_lim_theta > 0.)) {
    throw nav2_core::PlannerException("TEB invalid velocity or acceleration limits");
  }
  const double speed = std::hypot(v.linear.x, v.linear.y);
  if (!std::isfinite(control_period) || !(control_period > 0.)) {
    throw nav2_core::PlannerException("TEB invalid command sweep period");
  }
  const double horizon = control_period;
  const double sweep = horizon * (speed + robot_circumscribed_radius * std::abs(v.angular.z));
  const double samples = std::ceil(sweep / (0.5 * costmap_model_->resolution()));
  if (!std::isfinite(samples) || samples > 10000.) {
    throw nav2_core::PlannerException("TEB command sweep exceeds safety budget");
  }
  const int n = std::max(1, static_cast<int>(samples));
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    geometry_msgs::msg::Pose2D p;
    p.x = robot_pose_.x(); p.y = robot_pose_.y(); p.theta = robot_pose_.theta();
    const double dt = horizon / n;
    for (int i = 0; i <= n; ++i) {
      if (!costmap_model_->isFree(p, footprint_spec_)) {
        planner_->clearPlanner();
        NAV_ASYNC_WARN_THROTTLE(logger_, *clock_, 1000,
          "[TEB_COMMAND_BLOCKED] t=%.3f pose=(%.3f,%.3f,%.3f)", i * dt, p.x, p.y, p.theta);
        throw nav2_core::PlannerException("TEB command footprint collision");
      }
      const double next = p.theta + v.angular.z * dt;
      if (std::abs(v.angular.z) < 1e-9) {
        p.x += dt * (v.linear.x * std::cos(p.theta) - v.linear.y * std::sin(p.theta));
        p.y += dt * (v.linear.x * std::sin(p.theta) + v.linear.y * std::cos(p.theta));
      } else {
        p.x += (v.linear.x * (std::sin(next) - std::sin(p.theta)) +
          v.linear.y * (std::cos(next) - std::cos(p.theta))) / v.angular.z;
        p.y += (v.linear.x * (std::cos(p.theta) - std::cos(next)) +
          v.linear.y * (std::sin(next) - std::sin(p.theta))) / v.angular.z;
      }
      p.theta = next;
    }
  }

}

void TebLocalPlannerROS::updateObstacleContainerWithCostmap()
{
  static thread_local nav_stage_probe::Window probe_window;
  nav_stage_probe::Trace probe(probe_window,logger_,"TEB_OBSTACLE_TRACE",50.);
  probe.arm();
  const auto start = std::chrono::steady_clock::now();
  double lock_ms = 0., half = 0.;
  std::vector<std::pair<double,double>> centers;
  std::size_t hit_cells=0, feedback_added=0, feedback_removed=0;
  int64_t stamp_ns=0;
  bool current_only=false;
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    lock_ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    probe.mark("master_lock");
    half = 0.5 * costmap_->getResolution();
    auto * layered = costmap_ros_->getLayeredCostmap();
    auto & plugins = *layered->getPlugins();
    // Production rolling map has exactly one temporal obstacle layer.
    // Other maps with mixed/legacy layers keep their existing behavior.
    auto * source = plugins.size()==1 && layered->getFilters()->empty() ?
      dynamic_cast<nav2_costmap_2d::CurrentObstacleSource *>(plugins.front().get()) : nullptr;
    const double lookahead = collision_horizon_.effective(cfg_->trajectory.max_global_plan_lookahead_dist);
    const auto add = [&](double x, double y) {
      if (lookahead > 0. &&
          std::hypot(x-robot_pose_.x(), y-robot_pose_.y()) > lookahead + 2.) return;
      centers.emplace_back(x,y);
    };
    if (source && source->currentObstacleSnapshotEnabled()) {
      nav2_costmap_2d::CurrentObstacleSnapshot snapshot;
      if (!source->copyCurrentObstacleSnapshot(snapshot)) {
        throw nav2_core::PlannerException("TEB current obstacle snapshot unavailable");
      }
      current_only = true;
      stamp_ns = snapshot.stamp_ns;
      hit_cells = snapshot.cells.size();
      centers.reserve(hit_cells);
      for (const auto &cell : snapshot.cells) {
        unsigned int mx,my;
        if (!costmap_->worldToMap(cell.x,cell.y,mx,my) ||
            costmap_->getCost(mx,my)!=nav2_costmap_2d::LETHAL_OBSTACLE) continue;
        double x,y;
        costmap_->mapToWorld(mx,my,x,y);
        add(x,y);
      }
    } else {
      for (unsigned int j=0;j<costmap_->getSizeInCellsY();++j) {
        for (unsigned int i=0;i<costmap_->getSizeInCellsX();++i) {
          if (costmap_->getCost(i,j)!=nav2_costmap_2d::LETHAL_OBSTACLE) continue;
          ++hit_cells;
          double x,y;
          costmap_->mapToWorld(i,j,x,y);
          add(x,y);
        }
      }
    }
    current_obstacle_count_=centers.size();
    // Revalidate only previously blocking world cells, never scan history.
    const auto before=collision_feedback_.size();
    collision_feedback_.retain([&](CollisionFeedback::Cell &cell) {
      unsigned int mx,my;
      if (!costmap_->worldToMap(cell.x,cell.y,mx,my) ||
          costmap_->getCost(mx,my)!=nav2_costmap_2d::LETHAL_OBSTACLE) return false;
      costmap_->mapToWorld(mx,my,cell.x,cell.y);
      return true;
    });
    feedback_removed=before-collision_feedback_.size();
    if (current_only) {
      for (std::size_t i=0;i<collision_feedback_.size();++i) {
        const auto &cell=collision_feedback_[i];
        if (std::any_of(centers.begin(), centers.end(), [&](const auto &p) {
            return CollisionFeedback::same(cell, {p.first,p.second});
          })) continue;
        const auto n=centers.size();
        add(cell.x,cell.y);
        feedback_added += centers.size()-n;
      }
    }
  }
  probe.mark("snapshot_feedback");
  // Allocate optimizer obstacles outside the master grid mutex.
  obstacles_.reserve(centers.size());
  for (const auto &p:centers) {
    // Tag revalidated blocking cells even when the current scan already
    // supplied them. Input ordering and deduplication remain unchanged.
    bool feedback=false;
    for (std::size_t i=0;i<collision_feedback_.size();++i) {
      if (CollisionFeedback::same(collision_feedback_[i],{p.first,p.second})) {
        feedback=true;
        break;
      }
    }
    obstacles_.push_back(ObstaclePtr(new GridCellObstacle(
      Eigen::Vector2d(p.first,p.second),half,feedback)));
  }
  probe.mark("allocate_obstacles");
  NAV_ASYNC_INFO_THROTTLE(logger_, *clock_, 1000,
    "[TEB_COSTMAP_PERF] current_only=%d scan_stamp_ns=%lld hit_cells=%zu obstacles=%zu feedback_added=%zu feedback_retained=%zu feedback_removed=%zu lock_ms=%.2f total_ms=%.2f",
    current_only, static_cast<long long>(stamp_ns), hit_cells, obstacles_.size(), feedback_added, collision_feedback_.size(), feedback_removed, lock_ms,
    std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count());
  probe.mark("existing_costmap_log");
  probe.complete();
}

void TebLocalPlannerROS::updateViaPointsContainer(const std::vector<geometry_msgs::msg::PoseStamped>& transformed_plan, double min_separation)
{
  via_points_.clear();
  
  if (min_separation<=0)
    return;
  
  std::size_t prev_idx = 0;
  for (std::size_t i=1; i < transformed_plan.size(); ++i) // skip first one, since we do not need any point before the first min_separation [m]
  {
    // check separation to the previous via-point inserted
    if (distance_points2d( transformed_plan[prev_idx].pose.position, transformed_plan[i].pose.position ) < min_separation)
      continue;
        
    // add via-point
    via_points_.push_back( Eigen::Vector2d( transformed_plan[i].pose.position.x, transformed_plan[i].pose.position.y ) );
    prev_idx = i;
  }
  
}
      
//Eigen::Vector2d TebLocalPlannerROS::tfPoseToEigenVector2dTransRot(const tf::Pose& tf_vel)
//{
//  Eigen::Vector2d vel;
//  vel.coeffRef(0) = std::sqrt( tf_vel.getOrigin().getX() * tf_vel.getOrigin().getX() + tf_vel.getOrigin().getY() * tf_vel.getOrigin().getY() );
//  vel.coeffRef(1) = tf::getYaw(tf_vel.getRotation());
//  return vel;
//}
      
      
bool TebLocalPlannerROS::transformGlobalPlan(std::vector<geometry_msgs::msg::PoseStamped>& global_plan,
                  const geometry_msgs::msg::PoseStamped& global_pose, const nav2_costmap_2d::Costmap2D& costmap, const std::string& global_frame, double max_plan_length,
                  std::vector<geometry_msgs::msg::PoseStamped>& transformed_plan, int* current_goal_idx, geometry_msgs::msg::TransformStamped* tf_plan_to_global,
                  double* next_guide_distance)
{
  transformed_plan.clear();
  if (next_guide_distance) {*next_guide_distance = 0.;}
  if (global_plan.empty() || global_pose.header.frame_id != global_frame) {return false;}
  const auto & plan_frame = global_plan.front().header.frame_id;
  const rclcpp::Time stamp(global_pose.header.stamp, clock_->get_clock_type());
  geometry_msgs::msg::TransformStamped tf;
  try {
    if (plan_frame == global_frame) {
      tf.header = global_pose.header;
      tf.child_frame_id = plan_frame;
      tf.transform.rotation.w = 1.;
    } else {
      tf = tf_->lookupTransform(global_frame, plan_frame, stamp,
        rclcpp::Duration::from_seconds(0.0));
    }
  } catch (const tf2::TransformException & ex) {
    NAV_ASYNC_WARN_THROTTLE(logger_, *clock_, 1000, "[TEB_TF] %s", ex.what());
    return false;
  }
  nav_msgs::msg::Path input, guide;
  input.header = global_plan.front().header;
  input.poses = global_plan;
  if (projected_full_count_ != 0) {
    // ControllerServer already performed the full 3D-to-planar projection
    // using the frozen correction. Do not look up or reapply map->odom.
    if (plan_frame != global_frame) {return false;}
    guide = std::move(input);
  } else if (!nav2_util::planar_frame_utils::transformPathToPlane(
      input, tf, global_frame, global_pose.pose.position.z, stamp, guide)) {return false;}

  const double rx = global_pose.pose.position.x, ry = global_pose.pose.position.y;
  // The full guide is searched only on a new plan or correction reset.
  // Otherwise limit forward arc-length advancement to avoid jumping across
  // nearby branches and preserve the fractional progress on the first segment.
  const bool reacquire = progress_fraction_ < 0.;
  const double advance = cfg_->trajectory.global_plan_prune_distance;
  if (!std::isfinite(advance) || !(advance > 0.)) {return false;}
  const auto match = path_progress::nearest(guide.poses.size(),
    [&](std::size_t i) {return guide.poses[i].pose.position;}, rx, ry,
    reacquire ? 0. : progress_fraction_,
    reacquire ? std::numeric_limits<double>::infinity() : advance);
  if (!match) {return false;}
  const size_t first = match->index;
  const double best = match->distance;
  auto anchor = guide.poses[first];
  if (match->fraction > 0. && first + 1 < guide.poses.size()) {
    const auto & next = guide.poses[first+1].pose.position;
    auto & p = anchor.pose.position;
    const double f = match->fraction;
    const double yaw = std::atan2(next.y-p.y, next.x-p.x);
    p.x += f*(next.x-p.x);
    p.y += f*(next.y-p.y);
    p.z += f*(next.z-p.z);
    tf2::Quaternion q; q.setRPY(0., 0., yaw);
    anchor.pose.orientation = tf2::toMsg(q);
  }
  double length = best;
  size_t last = first;
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    const double map_radius = 0.5 * std::min(costmap.getSizeInMetersX(), costmap.getSizeInMetersY());
    unsigned int mx, my;
    if (!std::isfinite(best) || best >= 0.85 * map_radius ||
        (max_plan_length > 0. && best > max_plan_length) ||
        !costmap.worldToMap(anchor.pose.position.x, anchor.pose.position.y, mx, my)) {
      return false;
    }
    // The interpolated anchor replaces (not inserts before) its segment's
    // start vertex, preserving the one-to-one endpoint index arithmetic.
    transformed_plan.push_back(anchor);
    for (size_t i = first + 1; i < guide.poses.size(); ++i) {
      const auto & p = guide.poses[i].pose.position;
      const auto & prev = transformed_plan.back().pose.position;
      length += std::hypot(p.x-prev.x, p.y-prev.y);
      if (!costmap.worldToMap(p.x,p.y,mx,my)) {break;}
      if (max_plan_length > 0. && length > max_plan_length) {
        if (next_guide_distance) {*next_guide_distance = length;}
        break;
      }
      transformed_plan.push_back(guide.poses[i]);
      last = i;
    }
  }
  // A synthetic anchor alone is not a valid new local target.
  if (transformed_plan.size() == 1 && first + 1 < guide.poses.size()) {return false;}
  // Commit only after a valid local guide was constructed. Retain the actual
  // source vertex, not the synthetic anchor, so reprojection is exact.
  global_plan.erase(global_plan.begin(), global_plan.begin() + first);
  progress_fraction_ = match->fraction;
  if (current_goal_idx) {*current_goal_idx = static_cast<int>(last-first);}
  RCLCPP_DEBUG_THROTTLE(logger_, *clock_, 1000,
    "[TEB_PATH_MATCH] source_index=%zu fraction=%.3f distance=%.3f guide_poses=%zu reacquire=%d",
    source_plan_size_ - global_plan.size(), progress_fraction_, best,
    transformed_plan.size(), reacquire);
  if (tf_plan_to_global) {*tf_plan_to_global = tf;}
  return true;
}

double TebLocalPlannerROS::estimateLocalGoalOrientation(const std::vector<geometry_msgs::msg::PoseStamped>& global_plan, const geometry_msgs::msg::PoseStamped& local_goal,
                    int current_goal_idx, const geometry_msgs::msg::TransformStamped& tf_plan_to_global, int moving_average_length) const
{
  int n = (int)global_plan.size();
  
  // check if we are near the global goal already
  if (current_goal_idx > n-moving_average_length-2)
  {
    if (current_goal_idx >= n-1) // we've exactly reached the goal
    {
      return tf2::getYaw(local_goal.pose.orientation);
    }
    else
    {
//      tf::Quaternion global_orientation;
//      tf::quaternionMsgToTF(global_plan.back().pose.orientation, global_orientation);
//      return  tf2::getYaw(tf_plan_to_global.getRotation() *  global_orientation );

        tf2::Quaternion global_orientation, tf_plan_to_global_orientation;
        tf2::fromMsg(global_plan.back().pose.orientation, global_orientation);
        tf2::fromMsg(tf_plan_to_global.transform.rotation, tf_plan_to_global_orientation);

        return tf2::getYaw(tf_plan_to_global_orientation * global_orientation);
    }     
  }
  
  // reduce number of poses taken into account if the desired number of poses is not available
  moving_average_length = std::min(moving_average_length, n-current_goal_idx-1 ); // maybe redundant, since we have checked the vicinity of the goal before
  
  std::vector<double> candidates;
  geometry_msgs::msg::PoseStamped tf_pose_k = local_goal;
  geometry_msgs::msg::PoseStamped tf_pose_kp1;
  
  int range_end = current_goal_idx + moving_average_length;
  for (int i = current_goal_idx; i < range_end; ++i)
  {
    // Transform pose of the global plan to the planning frame
    const geometry_msgs::msg::PoseStamped& pose = global_plan.at(i+1);
    tf2::doTransform(global_plan.at(i+1), tf_pose_kp1, tf_plan_to_global);
      
    // calculate yaw angle  
    candidates.push_back( std::atan2(tf_pose_kp1.pose.position.y - tf_pose_k.pose.position.y,
              tf_pose_kp1.pose.position.x - tf_pose_k.pose.position.x ) );
    
    if (i<range_end-1) 
      tf_pose_k = tf_pose_kp1;
  }
  return average_angles(candidates);
}
      
      
void TebLocalPlannerROS::saturateVelocity(double& vx, double& vy, double& omega, double max_vel_x, double max_vel_y, double max_vel_theta, double max_vel_x_backwards) const
{
  double ratio_x = 1, ratio_omega = 1, ratio_y = 1;
  // Limit translational velocity for forward driving
  if (vx > max_vel_x)
    ratio_x = max_vel_x / vx;
  
  // limit strafing velocity
  if (vy > max_vel_y || vy < -max_vel_y)
    ratio_y = std::abs(max_vel_y / vy);
  
  // Limit angular velocity
  if (omega > max_vel_theta || omega < -max_vel_theta)
    ratio_omega = std::abs(max_vel_theta / omega);
  
  // Limit backwards velocity
  if (max_vel_x_backwards<=0)
  {
    RCLCPP_WARN_ONCE(
                logger_,
                "TebLocalPlannerROS(): Do not choose max_vel_x_backwards to be <=0. Disable backwards driving by increasing the optimization weight for penalyzing backwards driving.");
  }
  else if (vx < -max_vel_x_backwards)
    ratio_x = - max_vel_x_backwards / vx;

  if (cfg_->robot.use_proportional_saturation)
  {
    double ratio = std::min(std::min(ratio_x, ratio_y), ratio_omega);
    vx *= ratio;
    vy *= ratio;
    omega *= ratio;
  }
  else
  {
    vx *= ratio_x;
    vy *= ratio_y;
    omega *= ratio_omega;
  }
}
     
     
double TebLocalPlannerROS::convertTransRotVelToSteeringAngle(double v, double omega, double wheelbase, double min_turning_radius) const
{
  if (omega==0 || v==0)
    return 0;
    
  double radius = v/omega;
  
  if (fabs(radius) < min_turning_radius)
    radius = double(g2o::sign(radius)) * min_turning_radius; 

  return std::atan(wheelbase / radius);
}
     

void TebLocalPlannerROS::validateFootprints(double opt_inscribed_radius, double costmap_inscribed_radius, double min_obst_dist)
{
    RCLCPP_WARN_EXPRESSION(
                logger_, opt_inscribed_radius + min_obst_dist < costmap_inscribed_radius,
                  "The inscribed radius of the footprint specified for TEB optimization (%f) + min_obstacle_dist (%f) are smaller "
                  "than the inscribed radius of the robot's footprint in the costmap parameters (%f, including 'footprint_padding'). "
                  "Infeasible optimziation results might occur frequently!", opt_inscribed_radius, min_obst_dist, costmap_inscribed_radius);
}
   
   
   
void TebLocalPlannerROS::configureOscillationRecovery()
{
    // Detect and resolve oscillations independently of planning horizon.

    if (cfg_->recovery.oscillation_recovery)
    {
        double max_vel_theta;
        double max_vel_current = last_cmd_.linear.x >= 0 ? cfg_->robot.max_vel_x : cfg_->robot.max_vel_x_backwards;
        if (cfg_->robot.min_turning_radius!=0 && max_vel_current>0)
            max_vel_theta = std::max( max_vel_current/std::abs(cfg_->robot.min_turning_radius),  cfg_->robot.max_vel_theta );
        else
            max_vel_theta = cfg_->robot.max_vel_theta;
        
        failure_detector_.update(last_cmd_, cfg_->robot.max_vel_x, cfg_->robot.max_vel_x_backwards, max_vel_theta,
                               cfg_->recovery.oscillation_v_eps, cfg_->recovery.oscillation_omega_eps);
        
        bool oscillating = failure_detector_.isOscillating();
        bool recently_oscillated = (clock_->now()-time_last_oscillation_).seconds() < cfg_->recovery.oscillation_recovery_min_duration; // check if we have already detected an oscillation recently
        
        if (oscillating)
        {
            if (!recently_oscillated)
            {
                // save current turning direction
                if (robot_vel_.angular.z > 0)
                    last_preferred_rotdir_ = RotType::left;
                else
                    last_preferred_rotdir_ = RotType::right;
                RCLCPP_INFO(logger_, "TebLocalPlannerROS: possible oscillation (of the robot or its local plan) detected. Activating recovery strategy (prefer current turning direction during optimization).");
            }
            time_last_oscillation_ = clock_->now();
            planner_->setPreferredTurningDir(last_preferred_rotdir_);
        }
        else if (!recently_oscillated && last_preferred_rotdir_ != RotType::none) // clear recovery behavior
        {
            last_preferred_rotdir_ = RotType::none;
            planner_->setPreferredTurningDir(last_preferred_rotdir_);
            RCLCPP_INFO(logger_, "TebLocalPlannerROS: oscillation recovery disabled/expired.");
        }
    }

}
     

void TebLocalPlannerROS::setSpeedLimit(
    const double & speed_limit, const bool & percentage)
{
  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    // Restore default value
    cfg_->robot.max_vel_x = cfg_->robot.base_max_vel_x;
    cfg_->robot.base_max_vel_x_backwards = cfg_->robot.base_max_vel_x_backwards;
    cfg_->robot.base_max_vel_y = cfg_->robot.base_max_vel_y;
    cfg_->robot.base_max_vel_theta = cfg_->robot.base_max_vel_theta;
  } else {
    if (percentage) {
      // Speed limit is expressed in % from maximum speed of robot
      cfg_->robot.max_vel_x = cfg_->robot.base_max_vel_x * speed_limit / 100.0;
      cfg_->robot.base_max_vel_x_backwards = cfg_->robot.base_max_vel_x_backwards * speed_limit / 100.0;
      cfg_->robot.base_max_vel_y = cfg_->robot.base_max_vel_y * speed_limit / 100.0;
      cfg_->robot.base_max_vel_theta = cfg_->robot.base_max_vel_theta * speed_limit / 100.0;
    } else {
      // Speed limit is expressed in absolute value
      double max_speed_xy = std::max(
            std::max(cfg_->robot.base_max_vel_x,cfg_->robot.base_max_vel_x_backwards),cfg_->robot.base_max_vel_y);
      if (speed_limit < max_speed_xy) {
        // Handling components and angular velocity changes:
        // Max velocities are being changed in the same proportion
        // as absolute linear speed changed in order to preserve
        // robot moving trajectories to be the same after speed change.
        // G. Doisy: not sure if that's applicable to base_max_vel_x_backwards.
        const double ratio = speed_limit / max_speed_xy;
        cfg_->robot.max_vel_x = cfg_->robot.base_max_vel_x * ratio;
        cfg_->robot.base_max_vel_x_backwards = cfg_->robot.base_max_vel_x_backwards * ratio;
        cfg_->robot.base_max_vel_y = cfg_->robot.base_max_vel_y * ratio;
        cfg_->robot.base_max_vel_theta = cfg_->robot.base_max_vel_theta * ratio;
      }
    }
  }
}

void TebLocalPlannerROS::customViaPointsCB(const nav_msgs::msg::Path::ConstSharedPtr via_points_msg)
{
  std::lock_guard<std::mutex> cfg_lock(cfg_->configMutex());
  RCLCPP_INFO_ONCE(logger_, "Via-points received. This message is printed once.");
  if (cfg_->trajectory.global_plan_viapoint_sep > 0)
  {
    RCLCPP_INFO(logger_, "Via-points are already obtained from the global plan (global_plan_viapoint_sep>0)."
             "Ignoring custom via-points.");
    custom_via_points_active_ = false;
    return;
  }

  std::lock_guard<std::mutex> l(via_point_mutex_);
  via_points_.clear();
  for (const geometry_msgs::msg::PoseStamped& pose : via_points_msg->poses)
  {
    via_points_.emplace_back(pose.pose.position.x, pose.pose.position.y);
  }
  custom_via_points_active_ = !via_points_.empty();
}

void TebLocalPlannerROS::activate() {
  visualization_->on_activate();

  return;
}
void TebLocalPlannerROS::deactivate() {
  collision_feedback_.clear();
  collision_horizon_.reset();
  resetHeadingAlignment();
  visualization_->on_deactivate();
  if (planner_) {planner_->clearPlanner();}

  return;
}
void TebLocalPlannerROS::cleanup() {
  collision_feedback_.clear();
  collision_horizon_.reset();
  current_obstacle_count_=0;
  resetHeadingAlignment();
  rejected_command_pending_ = false;
  if (visualization_) {visualization_->on_cleanup();}
  dyn_params_handler.reset();
  via_points_sub_.reset();
  planner_.reset();
  visualization_.reset();
  costmap_model_.reset();
  global_plan_.clear();
  source_plan_size_ = 0;
  projected_full_count_ = 0;
  obstacles_.clear();
  via_points_.clear();
  custom_via_points_active_ = false;
  initialized_ = false;
  
  return;
}

} // end namespace teb_local_planner

// register this planner as a nav2_core::Controller plugin
PLUGINLIB_EXPORT_CLASS(teb_local_planner::TebLocalPlannerROS, nav2_core::Controller)
