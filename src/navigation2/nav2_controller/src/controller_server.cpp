// Copyright (c) 2019 Intel Corporation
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
#include <chrono>
#include <vector>
#include <memory>
#include <string>
#include <utility>
#include <limits>
#include <cmath>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav_2d_utils/conversions.hpp"
#include "nav_2d_utils/tf_help.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_controller/controller_server.hpp"
#include "nav2_util/nav_stage_probe.hpp"

using namespace std::chrono_literals;
using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

#include "nav2_util/planar_frame_utils.hpp"
#include "nav2_core/projected_guide_controller.hpp"
#include "nav2_core/command_rejection_aware_controller.hpp"
#include "nav2_controller/correction_snapshot.hpp"

namespace nav2_controller
{
namespace
{
nav_msgs::msg::Path projectGuide(
  const nav_msgs::msg::Path & guide, const geometry_msgs::msg::PoseStamped & robot,
  nav2_costmap_2d::Costmap2DROS & map, rcl_clock_type_t clock_type,
  const nav2_msgs::msg::LocalizationCorrection * correction = nullptr)
{
  const rclcpp::Time stamp(robot.header.stamp, clock_type);
  geometry_msgs::msg::TransformStamped tf;
  try {
    if (robot.header.frame_id == guide.header.frame_id) {
      tf.header = robot.header;
      tf.child_frame_id = guide.header.frame_id;
      tf.transform.rotation.w = 1.0;
    } else if (correction) {
      const auto & committed = correction->correction;
      if (committed.header.frame_id != guide.header.frame_id ||
        committed.child_frame_id != robot.header.frame_id ||
        !nav2_util::planar_frame_utils::finiteTransform(committed))
      {
        throw nav2_core::PlannerException("Committed correction does not connect guide/local frames");
      }
      tf2::Transform map_from_odom;
      tf2::fromMsg(committed.transform, map_from_odom);
      tf.header = committed.header;
      tf.header.frame_id = robot.header.frame_id;
      tf.child_frame_id = guide.header.frame_id;
      tf.transform = tf2::toMsg(map_from_odom.inverse());
    } else {
      tf = map.getTfBuffer()->lookupTransform(
        robot.header.frame_id, guide.header.frame_id, stamp,
        rclcpp::Duration::from_seconds(0.0));
    }
  } catch (const tf2::TransformException & error) {
    throw nav2_core::PlannerException(error.what());
  }
  nav_msgs::msg::Path result;
  if (!nav2_util::planar_frame_utils::transformPathToPlane(
      guide, tf, robot.header.frame_id, robot.pose.position.z, stamp, result))
  {
    throw nav2_core::PlannerException("Invalid projected task path");
  }
  return result;
}

// Compare the effect of a correction change at the robot, not at the
// distant map origin. A rotation about the map origin can translate the
// projected guide substantially at the current location.
bool correctionJump(
  const nav2_msgs::msg::LocalizationCorrection & a,
  const nav2_msgs::msg::LocalizationCorrection & b,
  const geometry_msgs::msg::PoseStamped & pose)
{
  if (a.epoch != b.epoch ||
    a.correction.header.frame_id != b.correction.header.frame_id ||
    a.correction.child_frame_id != b.correction.child_frame_id ||
    !nav2_util::planar_frame_utils::finiteTransform(a.correction) ||
    !nav2_util::planar_frame_utils::finiteTransform(b.correction)) {return true;}
  tf2::Transform ta, tb;
  tf2::fromMsg(a.correction.transform, ta);
  tf2::fromMsg(b.correction.transform, tb);
  const auto delta = tb.inverse() * ta;
  const auto & p = pose.pose.position;
  const tf2::Vector3 x(p.x, p.y, p.z);
  const auto d = delta * x - x;
  const double shift = std::hypot(d.x(), d.y());
  const double angle = delta.getRotation().getAngleShortestPath();
  return !std::isfinite(shift) || !std::isfinite(angle) ||
    shift > 0.25 || angle > 0.17453292519943295;
}
}  // namespace


ControllerServer::ControllerServer(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("controller_server", "", options),
  progress_checker_loader_("nav2_core", "nav2_core::ProgressChecker"),
  default_progress_checker_id_{"progress_checker"},
  default_progress_checker_type_{"nav2_controller::SimpleProgressChecker"},
  goal_checker_loader_("nav2_core", "nav2_core::GoalChecker"),
  default_goal_checker_ids_{"goal_checker"},
  default_goal_checker_types_{"nav2_controller::SimpleGoalChecker"},
  lp_loader_("nav2_core", "nav2_core::Controller"),
  default_ids_{"FollowPath"},
  default_types_{"dwb_core::DWBLocalPlanner"}
{
  RCLCPP_INFO(get_logger(), "Creating controller server");

  declare_parameter("controller_frequency", 20.0);

  declare_parameter("progress_checker_plugin", default_progress_checker_id_);
  declare_parameter("goal_checker_plugins", default_goal_checker_ids_);
  declare_parameter("controller_plugins", default_ids_);
  declare_parameter("min_x_velocity_threshold", rclcpp::ParameterValue(0.0001));
  declare_parameter("min_y_velocity_threshold", rclcpp::ParameterValue(0.0001));
  declare_parameter("min_theta_velocity_threshold", rclcpp::ParameterValue(0.0001));

  declare_parameter("speed_limit_topic", rclcpp::ParameterValue("speed_limit"));

  declare_parameter("failure_tolerance", rclcpp::ParameterValue(0.0));
  declare_parameter("publish_zero_velocity", rclcpp::ParameterValue(true));
  // Startup-only: real navigation gate consumes a stamped command; simulation retains Twist.
  declare_parameter("stamped_navigation_command", false);
  // Independent of costmap transform tolerance and controller failure tolerance.
  declare_parameter("navigation_data_timeout", 3.0);
  declare_parameter("max_pose_age", 0.3);
  declare_parameter("use_independent_localization_correction", false);
  declare_parameter("max_global_correction_age", 0.0);

  // The costmap node is used in the implementation of the controller
  costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
    "local_costmap", std::string{get_namespace()}, "local_costmap");
}

ControllerServer::~ControllerServer()
{
  feedback_worker_.stop();
  progress_checker_.reset();
  goal_checkers_.clear();
  controllers_.clear();
  costmap_thread_.reset();
}

nav2_util::CallbackReturn
ControllerServer::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  auto node = shared_from_this();

  (void)nav_async::Diagnostics::instance();
  RCLCPP_INFO(get_logger(), "Configuring controller interface");

  get_parameter("progress_checker_plugin", progress_checker_id_);
  if (progress_checker_id_ == default_progress_checker_id_) {
    nav2_util::declare_parameter_if_not_declared(
      node, default_progress_checker_id_ + ".plugin",
      rclcpp::ParameterValue(default_progress_checker_type_));
  }

  RCLCPP_INFO(get_logger(), "getting goal checker plugins..");
  get_parameter("goal_checker_plugins", goal_checker_ids_);
  if (goal_checker_ids_ == default_goal_checker_ids_) {
    for (size_t i = 0; i < default_goal_checker_ids_.size(); ++i) {
      nav2_util::declare_parameter_if_not_declared(
        node, default_goal_checker_ids_[i] + ".plugin",
        rclcpp::ParameterValue(default_goal_checker_types_[i]));
    }
  }

  get_parameter("controller_plugins", controller_ids_);
  if (controller_ids_ == default_ids_) {
    for (size_t i = 0; i < default_ids_.size(); ++i) {
      nav2_util::declare_parameter_if_not_declared(
        node, default_ids_[i] + ".plugin",
        rclcpp::ParameterValue(default_types_[i]));
    }
  }

  controller_types_.resize(controller_ids_.size());
  goal_checker_types_.resize(goal_checker_ids_.size());

  get_parameter("controller_frequency", controller_frequency_);
  get_parameter("min_x_velocity_threshold", min_x_velocity_threshold_);
  get_parameter("min_y_velocity_threshold", min_y_velocity_threshold_);
  get_parameter("min_theta_velocity_threshold", min_theta_velocity_threshold_);
  RCLCPP_INFO(get_logger(), "Controller frequency set to %.4fHz", controller_frequency_);

  std::string speed_limit_topic;
  get_parameter("speed_limit_topic", speed_limit_topic);
  get_parameter("failure_tolerance", failure_tolerance_);
  get_parameter("publish_zero_velocity", publish_zero_velocity_);
  const double data_timeout = get_parameter("navigation_data_timeout").as_double();
  const double max_pose_age = get_parameter("max_pose_age").as_double();
  const double max_correction_age = get_parameter("max_global_correction_age").as_double();
  independent_correction_ = get_parameter("use_independent_localization_correction").as_bool();
  if (!std::isfinite(max_correction_age) || max_correction_age < 0.0 ||
    !std::isfinite(data_timeout) || data_timeout <= 0.0 ||
    !std::isfinite(max_pose_age) || max_pose_age <= 0.0 ||
    !std::isfinite(controller_frequency_) || controller_frequency_ <= 0.0)
  {
    RCLCPP_ERROR(get_logger(), "Invalid controller timing parameters");
    return nav2_util::CallbackReturn::FAILURE;
  }

  const auto & costmap_state = costmap_ros_->configure();
  if (costmap_state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    RCLCPP_ERROR(
      get_logger(), "Local costmap configuration failed (state=%s); refusing to configure controller",
      costmap_state.label().c_str());
    return nav2_util::CallbackReturn::FAILURE;
  }
  // Launch a thread to run the costmap node
  costmap_thread_ = std::make_unique<nav2_util::NodeThread>(costmap_ros_);

  try {
    progress_checker_type_ = nav2_util::get_plugin_type_param(node, progress_checker_id_);
    progress_checker_ = progress_checker_loader_.createUniqueInstance(progress_checker_type_);
    RCLCPP_INFO(
      get_logger(), "Created progress_checker : %s of type %s",
      progress_checker_id_.c_str(), progress_checker_type_.c_str());
    progress_checker_->initialize(node, progress_checker_id_);
  } catch (const pluginlib::PluginlibException & ex) {
    RCLCPP_FATAL(
      get_logger(),
      "Failed to create progress_checker. Exception: %s", ex.what());
    return nav2_util::CallbackReturn::FAILURE;
  }

  for (size_t i = 0; i != goal_checker_ids_.size(); i++) {
    try {
      goal_checker_types_[i] = nav2_util::get_plugin_type_param(node, goal_checker_ids_[i]);
      nav2_core::GoalChecker::Ptr goal_checker =
        goal_checker_loader_.createUniqueInstance(goal_checker_types_[i]);
      RCLCPP_INFO(
        get_logger(), "Created goal checker : %s of type %s",
        goal_checker_ids_[i].c_str(), goal_checker_types_[i].c_str());
      goal_checker->initialize(node, goal_checker_ids_[i], costmap_ros_);
      goal_checkers_.insert({goal_checker_ids_[i], goal_checker});
    } catch (const pluginlib::PluginlibException & ex) {
      RCLCPP_FATAL(
        get_logger(),
        "Failed to create goal checker. Exception: %s", ex.what());
      return nav2_util::CallbackReturn::FAILURE;
    }
  }

  for (size_t i = 0; i != goal_checker_ids_.size(); i++) {
    goal_checker_ids_concat_ += goal_checker_ids_[i] + std::string(" ");
  }

  RCLCPP_INFO(
    get_logger(),
    "Controller Server has %s goal checkers available.", goal_checker_ids_concat_.c_str());

  for (size_t i = 0; i != controller_ids_.size(); i++) {
    try {
      controller_types_[i] = nav2_util::get_plugin_type_param(node, controller_ids_[i]);
      nav2_core::Controller::Ptr controller =
        lp_loader_.createUniqueInstance(controller_types_[i]);
      RCLCPP_INFO(
        get_logger(), "Created controller : %s of type %s",
        controller_ids_[i].c_str(), controller_types_[i].c_str());
      controller->configure(
        node, controller_ids_[i],
        costmap_ros_->getTfBuffer(), costmap_ros_);
      controllers_.insert({controller_ids_[i], controller});
    } catch (const pluginlib::PluginlibException & ex) {
      RCLCPP_FATAL(
        get_logger(),
        "Failed to create controller. Exception: %s", ex.what());
      return nav2_util::CallbackReturn::FAILURE;
    }
  }

  for (size_t i = 0; i != controller_ids_.size(); i++) {
    controller_ids_concat_ += controller_ids_[i] + std::string(" ");
  }

  RCLCPP_INFO(
    get_logger(),
    "Controller Server has %s controllers available.", controller_ids_concat_.c_str());

  if (independent_correction_) {
    for (const auto & entry : controllers_) {
      if (!dynamic_cast<nav2_core::ProjectedGuideController *>(entry.second.get())) {
        RCLCPP_ERROR(get_logger(), "Controller %s cannot consume projected cycle guides",
          entry.first.c_str());
        return nav2_util::CallbackReturn::FAILURE;
      }
    }
    correction_sub_ = create_subscription<Correction>(
      "localization_correction", rclcpp::QoS(1).reliable().transient_local(),
      [this](Correction::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(correction_mutex_);
        latest_correction_ = *msg;
      });
    RCLCPP_INFO(get_logger(), "Independent localization correction enabled; max_age=%.3fs",
      max_correction_age);
  }
  odom_sub_ = std::make_unique<nav_2d_utils::OdomSubscriber>(node);
  if (get_parameter("stamped_navigation_command").as_bool()) {
    stamped_vel_publisher_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 1);
  } else {
    vel_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
  }

  // Create the action server that we implement with our followPath method
  action_server_ = std::make_unique<ActionServer>(
    shared_from_this(),
    "follow_path",
    std::bind(&ControllerServer::computeControl, this),
    nullptr,
    std::chrono::milliseconds(500),
    true);

  // Set subscribtion to the speed limiting topic
  speed_limit_sub_ = create_subscription<nav2_msgs::msg::SpeedLimit>(
    speed_limit_topic, rclcpp::QoS(10),
    std::bind(&ControllerServer::speedLimitCallback, this, std::placeholders::_1));

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
ControllerServer::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating");

  const auto & costmap_state = costmap_ros_->activate();
  if (costmap_state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    RCLCPP_ERROR(
      get_logger(), "Local costmap activation failed (state=%s); refusing to activate controller",
      costmap_state.label().c_str());
    return nav2_util::CallbackReturn::FAILURE;
  }
  ControllerMap::iterator it;
  for (it = controllers_.begin(); it != controllers_.end(); ++it) {
    it->second->activate();
  }
  if (vel_publisher_) vel_publisher_->on_activate();
  if (stamped_vel_publisher_) stamped_vel_publisher_->on_activate();
  feedback_worker_.start([this](FeedbackJob job) {
    static thread_local nav_stage_probe::Window probe_window;
    nav_stage_probe::Trace probe(probe_window,get_logger(),"CONTROLLER_FEEDBACK_WORKER",100.);
    probe.arm(job.observation_ns);
    if (std::chrono::steady_clock::now()-job.captured > std::chrono::milliseconds(300) ||
      !rclcpp::ok() || !job.handle || !job.handle->is_active() || job.handle->is_canceling()) return;
    // Bound to the original goal. No SimpleActionServer update mutex across DDS.
    job.handle->publish_feedback(job.feedback);
    probe.mark("feedback_dds_publish");
    probe.complete();
  });
  action_server_->activate();

  auto node = shared_from_this();
  // Add callback for dynamic parameters
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&ControllerServer::dynamicParametersCallback, this, _1));

  // create bond connection
  createBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
ControllerServer::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating");

  action_server_->deactivate();
  // Stop motion before joining diagnostic workers.
  publishZeroVelocity();
  feedback_worker_.stop();
  ControllerMap::iterator it;
  for (it = controllers_.begin(); it != controllers_.end(); ++it) {
    it->second->deactivate();
  }

  /*
   * The costmap is also a lifecycle node, so it may have already fired on_deactivate
   * via rcl preshutdown cb. Despite the rclcpp docs saying on_shutdown callbacks fire
   * in the order added, the preshutdown callbacks clearly don't per se, due to using an
   * unordered_set iteration. Once this issue is resolved, we can maybe make a stronger
   * ordering assumption: https://github.com/ros2/rclcpp/issues/2096
   */
  costmap_ros_->deactivate();

  publishZeroVelocity();
  if (vel_publisher_) vel_publisher_->on_deactivate();
  if (stamped_vel_publisher_) stamped_vel_publisher_->on_deactivate();
  dyn_params_handler_.reset();

  // destroy bond connection
  destroyBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
ControllerServer::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up");

  // Cleanup the helper classes
  ControllerMap::iterator it;
  for (it = controllers_.begin(); it != controllers_.end(); ++it) {
    it->second->cleanup();
  }
  controllers_.clear();

  goal_checkers_.clear();

  costmap_ros_->cleanup();


  // Release any allocated resources
  feedback_worker_.stop();
  action_server_.reset();
  odom_sub_.reset();
  costmap_thread_.reset();
  vel_publisher_.reset();
  stamped_vel_publisher_.reset();
  speed_limit_sub_.reset();
  correction_sub_.reset();
  {
    std::lock_guard<std::mutex> lock(correction_mutex_);
    latest_correction_.reset();
  }

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
ControllerServer::on_shutdown(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Shutting down");
  return nav2_util::CallbackReturn::SUCCESS;
}

bool ControllerServer::findControllerId(
  const std::string & c_name,
  std::string & current_controller)
{
  if (controllers_.find(c_name) == controllers_.end()) {
    if (controllers_.size() == 1 && c_name.empty()) {
      RCLCPP_WARN_ONCE(
        get_logger(), "No controller was specified in action call."
        " Server will use only plugin loaded %s. "
        "This warning will appear once.", controller_ids_concat_.c_str());
      current_controller = controllers_.begin()->first;
    } else {
      RCLCPP_ERROR(
        get_logger(), "FollowPath called with controller name %s, "
        "which does not exist. Available controllers are: %s.",
        c_name.c_str(), controller_ids_concat_.c_str());
      return false;
    }
  } else {
    RCLCPP_DEBUG(get_logger(), "Selected controller: %s.", c_name.c_str());
    current_controller = c_name;
  }

  return true;
}

bool ControllerServer::findGoalCheckerId(
  const std::string & c_name,
  std::string & current_goal_checker)
{
  if (goal_checkers_.find(c_name) == goal_checkers_.end()) {
    if (goal_checkers_.size() == 1 && c_name.empty()) {
      RCLCPP_WARN_ONCE(
        get_logger(), "No goal checker was specified in parameter 'current_goal_checker'."
        " Server will use only plugin loaded %s. "
        "This warning will appear once.", goal_checker_ids_concat_.c_str());
      current_goal_checker = goal_checkers_.begin()->first;
    } else {
      RCLCPP_ERROR(
        get_logger(), "FollowPath called with goal_checker name %s in parameter"
        " 'current_goal_checker', which does not exist. Available goal checkers are: %s.",
        c_name.c_str(), goal_checker_ids_concat_.c_str());
      return false;
    }
  } else {
    RCLCPP_DEBUG(get_logger(), "Selected goal checker: %s.", c_name.c_str());
    current_goal_checker = c_name;
  }

  return true;
}

void ControllerServer::computeControl()
{
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);

  RCLCPP_INFO(get_logger(), "Received a goal, begin computing control effort.");

  try {
    std::string c_name = action_server_->get_current_goal()->controller_id;
    std::string current_controller;
    if (findControllerId(c_name, current_controller)) {
      current_controller_ = current_controller;
    } else {
      action_server_->terminate_current();
      return;
    }

    std::string gc_name = action_server_->get_current_goal()->goal_checker_id;
    std::string current_goal_checker;
    if (findGoalCheckerId(gc_name, current_goal_checker)) {
      current_goal_checker_ = current_goal_checker;
    } else {
      action_server_->terminate_current();
      return;
    }

    feedback_worker_.clear();
    setPlannerPath(action_server_->get_current_goal()->path);
    progress_checker_->reset();

    last_valid_cmd_time_ = now();
    bool waiting_for_navigation_data = false;
    std::optional<Correction> last_applied_correction;
    auto navigation_data_lost_at = std::chrono::steady_clock::now();
    const double navigation_data_timeout =
      get_parameter("navigation_data_timeout").as_double();
    rclcpp::WallRate loop_rate(controller_frequency_);
    while (rclcpp::ok()) {
      const auto cycle_start = std::chrono::steady_clock::now();
      static thread_local nav_stage_probe::Window probe_window;
      nav_stage_probe::Trace probe(probe_window,get_logger(),"CONTROLLER_LOOP_TRACE",100.);
      probe.arm();
      if (action_server_ == nullptr || !action_server_->is_server_active()) {
        RCLCPP_DEBUG(get_logger(), "Action server unavailable or inactive. Stopping.");
        return;
      }

      if (action_server_->is_cancel_requested()) {
        NAV_ASYNC_INFO(get_logger(), "Goal was canceled. Stopping the robot.");
        feedback_worker_.clear();
        publishZeroVelocity();
        action_server_->terminate_all();
        return;
      }

      // Freeze the original mission path and the localization correction for
      // the entire cycle. PCD uses the newest local odometry pose independently.
      updateGlobalPath();
      probe.mark("action_path_update");
      geometry_msgs::msg::PoseStamped pose;
      nav_msgs::msg::Path guide;
      const bool costmap_current = costmap_ros_->isCurrent();
      probe.mark("path_prepare");
      const bool pose_available = getRobotPose(pose);
      if (pose_available) probe.arm(static_cast<int64_t>(pose.header.stamp.sec)*1000000000LL + pose.header.stamp.nanosec);
      probe.mark("pose_lookup_costmap");
      const auto correction = independent_correction_ ? latestCorrection() : std::nullopt;
      const bool correction_available = !independent_correction_ ||
        (correction && isCorrectionFresh(*correction));
      probe.mark("correction_lookup");
      bool guide_available = false;
      std::string unavailable_detail;
      if (costmap_current && pose_available && correction_available) {
        try {
          guide = projectGuide(current_path_, pose, *costmap_ros_, get_clock()->get_clock_type(),
              correction ? &*correction : nullptr);
          guide_available = !guide.poses.empty() && isPoseFresh(pose) &&
            (!correction || correctionStillValid(*correction, pose));
        } catch (const nav2_core::PlannerException & e) {
          unavailable_detail = e.what();
        }
      }
      probe.mark("guide_projection");
      if (!costmap_current || !pose_available || !correction_available || !guide_available) {
        if (!waiting_for_navigation_data) {
          navigation_data_lost_at = std::chrono::steady_clock::now();
          NAV_ASYNC_WARN(get_logger(),
            "zero_cmd reason=navigation_data_unavailable costmap_current=%d pose_available=%d "
            "guide_available=%d correction_available=%d local_frame=%s path_frame=%s detail=%s",
            costmap_current, pose_available, guide_available, correction_available,
            costmap_ros_->getGlobalFrameID().c_str(), current_path_.header.frame_id.c_str(),
            unavailable_detail.c_str());
        }
        waiting_for_navigation_data = true;
        publishZeroVelocity();
        const double unavailable_s = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - navigation_data_lost_at).count();
        if (unavailable_s >= navigation_data_timeout) {
          throw nav2_core::PlannerException("Navigation data timeout");
        }
        // No progress reset, and no refresh of the valid-command clock.
        probe.mark("unavailable_zero_publish");
        probe.complete();
        probe.finish();
        loop_rate.sleep();
        continue;
      }
      if (waiting_for_navigation_data) {
        NAV_ASYNC_INFO(get_logger(),
          "Navigation data recovered; preserving progress and valid-command timers.");
        waiting_for_navigation_data = false;
      }

      if (correction) {
        const bool reset_band = !last_applied_correction ||
          correctionJump(*last_applied_correction, *correction, pose);
        auto * projected = dynamic_cast<nav2_core::ProjectedGuideController *>(
          controllers_[current_controller_].get());
        if (!projected) {
          throw nav2_core::PlannerException("Controller lost projected-guide interface");
        }
        projected->setProjectedGuide(guide, reset_band);
        if (reset_band) {
          goal_checkers_[current_goal_checker_]->reset();
          NAV_ASYNC_INFO(get_logger(), "[CONTROL_CORRECTION_RESET] new localization epoch or correction jump");
        }
        last_applied_correction = correction;
        NAV_ASYNC_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "[CONTROL_DATA_AGES] odom_pose_age_ms=%.1f correction_observation_age_ms=%.1f epoch=%llu",
          (now() - rclcpp::Time(pose.header.stamp, get_clock()->get_clock_type())).seconds() * 1000.,
          (now() - rclcpp::Time(correction->correction.header.stamp,
            get_clock()->get_clock_type())).seconds() * 1000.,
          static_cast<unsigned long long>(correction->epoch));
      }

      // The odometry subscriber provides latest velocity, not a time-indexed
      // history. Read it once; do not misrepresent it as synchronized odometry.
      probe.mark("guide_apply_logs");
      const auto twist = getThresholdedTwist(odom_sub_->getTwist());
      if ((!correction || correctionStillValid(*correction, pose)) &&
        isGoalReached(pose, guide, twist))
      {
        if (!correction || correctionStillValid(*correction, pose)) {
          NAV_ASYNC_INFO(get_logger(), "Reached the goal!");
          break;
        }
        // Do not retain a stateful goal checker's latch across revocation.
        goal_checkers_[current_goal_checker_]->reset();
      }
      if (!progress_checker_->check(pose)) {
        throw nav2_core::PlannerException(
                "Failed to make progress (loaded checker=" + progress_checker_type_ + ")");
      }
      probe.mark("goal_progress");
      computeAndPublishVelocity(pose, guide, twist, correction ? &*correction : nullptr);
      probe.mark("compute_publish_inclusive");

      probe.complete();
      probe.finish();
      if (!loop_rate.sleep()) {
        const auto elapsed_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - cycle_start).count();
        NAV_ASYNC_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Control loop missed %.1fHz target: cycle=%.1fms budget=%.1fms",
          controller_frequency_, elapsed_ms, 1000.0 / controller_frequency_);
      }
    }
  } catch (nav2_core::PlannerException & e) {
    feedback_worker_.clear();
    publishZeroVelocity();
    RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    action_server_->terminate_current();
    return;
  } catch (std::exception & e) {
    feedback_worker_.clear();
    publishZeroVelocity();
    RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    std::shared_ptr<Action::Result> result = std::make_shared<Action::Result>();
    action_server_->terminate_current(result);
    return;
  }

  if (!rclcpp::ok()) {
    publishZeroVelocity();
    action_server_->terminate_current();
    return;
  }
  if (publish_zero_velocity_) {
    publishZeroVelocity();
  }
  RCLCPP_DEBUG(get_logger(), "Controller succeeded, setting result");

  // TODO(orduno) #861 Handle a pending preemption and set controller name
  feedback_worker_.clear();
  action_server_->succeeded_current();
}

void ControllerServer::setPlannerPath(const nav_msgs::msg::Path & path)
{
  RCLCPP_DEBUG(
    get_logger(),
    "Providing path to the controller %s", current_controller_.c_str());
  if (path.poses.empty()) {
    throw nav2_core::PlannerException("Invalid path, Path is empty.");
  }
  if (path.header.frame_id.empty()) {
    throw nav2_core::PlannerException(
            "Invalid path, header.frame_id is empty; refusing to pass it to the controller.");
  }
  for (const auto & pose : path.poses) {
    if (!pose.header.frame_id.empty() && pose.header.frame_id != path.header.frame_id) {
      throw nav2_core::PlannerException(
              "Invalid path, pose frame conflicts with Path header.frame_id.");
    }
  }
  controllers_[current_controller_]->setPlan(path);

  end_pose_ = path.poses.back();
  end_pose_.header.frame_id = path.header.frame_id;
  goal_checkers_[current_goal_checker_]->reset();

  RCLCPP_DEBUG(
    get_logger(), "Path end point is (%.2f, %.2f)",
    end_pose_.pose.position.x, end_pose_.pose.position.y);

  current_path_ = path;
}

void ControllerServer::computeAndPublishVelocity(
  const geometry_msgs::msg::PoseStamped & pose,
  const nav_msgs::msg::Path & guide,
  const nav_2d_msgs::msg::Twist2D & twist,
  const Correction * correction)
{
  static thread_local nav_stage_probe::Window probe_window;
  nav_stage_probe::Trace probe(probe_window,get_logger(),"CONTROLLER_COMMAND_TRACE",100.);
  probe.arm(static_cast<int64_t>(pose.header.stamp.sec)*1000000000LL + pose.header.stamp.nanosec);
  geometry_msgs::msg::TwistStamped cmd_vel_2d;
  std::shared_ptr<Action::Feedback> feedback = std::make_shared<Action::Feedback>();
  bool controller_exception = false;
  bool computed_command = false;
  const auto reject_computed_command = [&]() noexcept {
      if (!computed_command) {return;}
      const auto it = controllers_.find(current_controller_);
      if (it == controllers_.end()) {return;}
      auto * aware = dynamic_cast<nav2_core::CommandRejectionAwareController *>(it->second.get());
      if (aware) {aware->notifyCommandRejected();}
    };

  try {
    size_t nearest = 0;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < guide.poses.size(); ++i) {
      const auto & p = guide.poses[i].pose.position;
      const double d = std::hypot(p.x - pose.pose.position.x, p.y - pose.pose.position.y);
      if (d < best) {best = d; nearest = i;}
    }
    feedback->distance_to_goal = nav2_util::geometry_utils::calculate_path_length(guide, nearest);
    if (!std::isfinite(feedback->distance_to_goal)) {
      throw nav2_core::PlannerException("Invalid feedback distance");
    }
    const auto computation_start = std::chrono::steady_clock::now();
    const auto pose_stamp = rclcpp::Time(pose.header.stamp, get_clock()->get_clock_type());
    const double pose_age_before_ms = (now() - pose_stamp).seconds() * 1000.0;
    const auto check_snapshot = [&](const char * stage) {
        const bool map_current = costmap_ros_->isCurrent();
        const bool pose_fresh = isPoseFresh(pose);
        const bool correction_fresh = !correction || correctionStillValid(*correction, pose);
        if (!pose_fresh || !map_current || !correction_fresh) {
          const double age_ms = (now() - pose_stamp).seconds() * 1000.0;
          const double elapsed_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - computation_start).count();
          const char * reason = !pose_fresh ?
            (map_current ? "pose_stale" : "pose_stale_and_costmap_not_current") :
            (!map_current ? "costmap_not_current" : "localization_correction_invalid_or_changed");
          NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "[CONTROL_SNAPSHOT_EXPIRED] stage=%s reason=%s controller=%s "
            "pose_age_before_ms=%.1f pose_age_now_ms=%.1f max_pose_age_ms=%.1f "
            "elapsed_ms=%.1f costmap_current=%d pose_fresh=%d correction_fresh=%d",
            stage, reason, current_controller_.c_str(), pose_age_before_ms, age_ms,
            get_parameter("max_pose_age").as_double() * 1000.0,
            elapsed_ms, map_current, pose_fresh, correction_fresh);
          throw nav2_core::PlannerException(
            std::string("Control snapshot expired ") + stage + ": " + reason);
        }
      };
    probe.mark("feedback_prepare");
    check_snapshot("before controller computation");
    probe.mark("pre_snapshot_check");
    cmd_vel_2d =
      controllers_[current_controller_]->computeVelocityCommands(
      pose,
      nav_2d_utils::twist2Dto3D(twist),
      goal_checkers_[current_goal_checker_].get());
    computed_command = true;
    probe.mark("plugin_compute");
    // A long trajectory optimization/collision cycle can consume the remaining freshness budget.
    // Reject the computed command instead of publishing it from an old pose.
    const auto & v = cmd_vel_2d.twist;
    if (!std::isfinite(v.linear.x) || !std::isfinite(v.linear.y) ||
      !std::isfinite(v.linear.z) || !std::isfinite(v.angular.x) ||
      !std::isfinite(v.angular.y) || !std::isfinite(v.angular.z))
    {
      throw nav2_core::PlannerException("Controller produced non-finite velocity");
    }
    probe.mark("command_validate");
    // The authoritative stamp is the frozen pose observation, not generation
    // completion, publish time or arrival at the gate.
    cmd_vel_2d.header.stamp = pose.header.stamp;
    cmd_vel_2d.header.frame_id = costmap_ros_->getBaseFrameID();
    feedback->speed = std::hypot(v.linear.x, v.linear.y);
    if (std::hypot(v.linear.x, v.linear.y) < 1e-4 && std::abs(v.angular.z) < 1e-4) {
      NAV_ASYNC_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "zero_cmd reason=controller_output_zero controller=%s pose=(%.3f,%.3f) "
        "odom_vx=%.3f odom_wz=%.3f path_points=%zu",
        current_controller_.c_str(), pose.pose.position.x, pose.pose.position.y,
        twist.x, twist.theta, current_path_.poses.size());
    }
    probe.mark("result_handling");
    check_snapshot("before velocity publication");
    probe.mark("post_snapshot_check");
    if (action_server_->is_cancel_requested() || !action_server_->is_server_active() ||
      !rclcpp::ok())
    {
      reject_computed_command();
      publishZeroVelocity();
      return;
    }
    // Final freshness check is immediately before the actual synchronous
    // command publication; no action feedback or logging follows this check.
    check_snapshot("final velocity publication");
    probe.mark("final_snapshot_check");
    publishVelocity(cmd_vel_2d);
    probe.mark("velocity_publish");
    // Publication itself can block. Reject the band and send zero on return if
    // the original snapshot expired; the stamped receiver also rejects it.
    check_snapshot("after velocity publication");
    probe.mark("post_publish_check");
    last_valid_cmd_time_ = now();
  } catch (nav2_core::PlannerException & e) {
    reject_computed_command();
    if (failure_tolerance_ > 0 || failure_tolerance_ == -1.0) {
      controller_exception = true;
      NAV_ASYNC_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "zero_cmd reason=controller_exception detail=%s", e.what());
      cmd_vel_2d.twist.angular.x = 0;
      cmd_vel_2d.twist.angular.y = 0;
      cmd_vel_2d.twist.angular.z = 0;
      cmd_vel_2d.twist.linear.x = 0;
      cmd_vel_2d.twist.linear.y = 0;
      cmd_vel_2d.twist.linear.z = 0;
      cmd_vel_2d.header.frame_id = costmap_ros_->getBaseFrameID();
      cmd_vel_2d.header.stamp = now();
      if ((now() - last_valid_cmd_time_).seconds() > failure_tolerance_ &&
        failure_tolerance_ != -1.0)
      {
        throw nav2_core::PlannerException(
                std::string("Controller patience exceeded; last error: ") + e.what());
      }
    } else {
      throw nav2_core::PlannerException(e.what());
    }
  }

  if (controller_exception) {
    feedback_worker_.clear();
    publishZeroVelocity();
    return;
  }
  // Diagnostic progress is strictly after motion publication. Capture the
  // original goal handle and never hold the update mutex across DDS.
  try {
    auto handle = action_server_->feedback_handle();
    if (handle) {
      FeedbackJob job{std::move(handle), std::move(feedback), std::chrono::steady_clock::now(),
        rclcpp::Time(pose.header.stamp, get_clock()->get_clock_type()).nanoseconds()};
      if (feedback_worker_.offer(std::move(job)) == nav_async::LatestWorker<FeedbackJob>::Offer::replaced)
        ++feedback_replaced_;
    }
  } catch (...) { /* Feedback cannot invalidate an otherwise valid motion command. */ }
  probe.mark("feedback_enqueue");
  NAV_ASYNC_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
    "[CONTROLLER_FEEDBACK_QUEUE] replaced_total=%zu errors_total=%zu",
    feedback_replaced_.load(), feedback_worker_.errors());
  probe.complete();
}

void ControllerServer::updateGlobalPath()
{
  if (action_server_->is_preempt_requested()) {
    NAV_ASYNC_INFO(get_logger(), "Passing new path to controller.");
    feedback_worker_.clear();
    auto goal = action_server_->accept_pending_goal();
    if (!goal) {
      throw nav2_core::PlannerException("No pending FollowPath goal after preemption");
    }
    std::string current_controller;
    if (findControllerId(goal->controller_id, current_controller)) {
      current_controller_ = current_controller;
    } else {
      RCLCPP_INFO(
        get_logger(), "Terminating action, invalid controller %s requested.",
        goal->controller_id.c_str());
      throw nav2_core::PlannerException("Invalid preempted FollowPath plugin ID");
    }
    std::string current_goal_checker;
    if (findGoalCheckerId(goal->goal_checker_id, current_goal_checker)) {
      current_goal_checker_ = current_goal_checker;
    } else {
      RCLCPP_INFO(
        get_logger(), "Terminating action, invalid goal checker %s requested.",
        goal->goal_checker_id.c_str());
      throw nav2_core::PlannerException("Invalid preempted FollowPath plugin ID");
    }
    setPlannerPath(goal->path);
  }
}

void ControllerServer::publishVelocity(const geometry_msgs::msg::TwistStamped & velocity)
{
  if (stamped_vel_publisher_) {
    if (stamped_vel_publisher_->is_activated() && stamped_vel_publisher_->get_subscription_count() > 0)
      stamped_vel_publisher_->publish(velocity);
    return;
  }
  auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>(velocity.twist);
  if (vel_publisher_ && vel_publisher_->is_activated() && vel_publisher_->get_subscription_count() > 0) {
    vel_publisher_->publish(std::move(cmd_vel));
  }
}

void ControllerServer::publishZeroVelocity()
{
  geometry_msgs::msg::TwistStamped velocity;
  velocity.twist.angular.x = 0;
  velocity.twist.angular.y = 0;
  velocity.twist.angular.z = 0;
  velocity.twist.linear.x = 0;
  velocity.twist.linear.y = 0;
  velocity.twist.linear.z = 0;
  velocity.header.frame_id = costmap_ros_->getBaseFrameID();
  velocity.header.stamp = now();
  publishVelocity(velocity);
}

bool ControllerServer::isGoalReached(
  const geometry_msgs::msg::PoseStamped & pose,
  const nav_msgs::msg::Path & guide,
  const nav_2d_msgs::msg::Twist2D & twist)
{
  if (guide.poses.empty() || !isPoseFresh(pose) || !costmap_ros_->isCurrent()) {
    return false;
  }
  return goal_checkers_[current_goal_checker_]->isGoalReached(
    pose.pose, guide.poses.back().pose, nav_2d_utils::twist2Dto3D(twist));
}

bool ControllerServer::isPoseFresh(const geometry_msgs::msg::PoseStamped & pose)
{
  const auto stamp = rclcpp::Time(pose.header.stamp, get_clock()->get_clock_type());
  const double age = (now() - stamp).seconds();
  const double max_age = get_parameter("max_pose_age").as_double();
  return stamp.nanoseconds() != 0 &&
         nav2_util::planar_frame_utils::finitePose(pose) &&
         std::isfinite(age) && std::isfinite(max_age) && max_age > 0.0 &&
         std::abs(age) <= max_age && (!stamped_vel_publisher_ || age >= 0.);
}

std::optional<ControllerServer::Correction> ControllerServer::latestCorrection()
{
  std::lock_guard<std::mutex> lock(correction_mutex_);
  return latest_correction_;
}

bool ControllerServer::isCorrectionFresh(const Correction & correction)
{
  const auto clock_type = get_clock()->get_clock_type();
  const auto obs = rclcpp::Time(correction.correction.header.stamp, clock_type).nanoseconds();
  const auto deadline = rclcpp::Time(correction.valid_until, clock_type).nanoseconds();
  const auto & frame = costmap_ros_->getGlobalFrameID();
  const auto slash = frame.find_last_of('/');
  const std::string expected_map = slash == std::string::npos ?
    "map" : frame.substr(0, slash + 1) + "map";
  const bool fresh = correction.correction.child_frame_id == frame &&
    correction.correction.header.frame_id == expected_map &&
    nav2_util::planar_frame_utils::finiteTransform(correction.correction) &&
    correction_snapshot::fresh(correction.valid, obs, deadline, now().nanoseconds(),
      get_parameter("max_global_correction_age").as_double());
  if (!fresh) {
    NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "[CONTROL_CORRECTION_UNAVAILABLE] valid=%d observation_ns=%lld deadline_ns=%lld now_ns=%lld",
      correction.valid, static_cast<long long>(obs), static_cast<long long>(deadline),
      static_cast<long long>(now().nanoseconds()));
  }
  return fresh;
}

bool ControllerServer::correctionStillValid(
  const Correction & correction, const geometry_msgs::msg::PoseStamped & pose)
{
  if (!isCorrectionFresh(correction)) {return false;}
  const auto latest = latestCorrection();
  return latest && isCorrectionFresh(*latest) && !correctionJump(correction, *latest, pose);
}

bool ControllerServer::getRobotPose(geometry_msgs::msg::PoseStamped & pose)
{
  const auto & local_frame = costmap_ros_->getGlobalFrameID();
  const auto & base_frame = costmap_ros_->getBaseFrameID();
  const auto & path_frame = independent_correction_ || current_path_.header.frame_id.empty() ?
    local_frame : current_path_.header.frame_id;
  const auto clock_type = get_clock()->get_clock_type();
  const auto tf = costmap_ros_->getTfBuffer();
  geometry_msgs::msg::PoseStamped current_pose;
  try {
    // PCD mode queries only local odom->base. Legacy modes retain the
    // exact common-time TF behavior. Never wait for a future sample.
    const auto common = tf->lookupTransform(
      path_frame, base_frame, rclcpp::Time(0, 0, clock_type),
      rclcpp::Duration::from_seconds(0.0));
    const rclcpp::Time stamp(common.header.stamp, clock_type);
    if (stamp.nanoseconds() == 0) {
      NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "pose_unavailable reason=%s query_frame=%s base_frame=%s",
        independent_correction_ ? "zero_local_stamp" : "zero_common_stamp",
        path_frame.c_str(), base_frame.c_str());
      return false;
    }
    // Express the robot in the local costmap frame at exactly this stamp.
    const auto local_from_base = path_frame == local_frame ? common :
      tf->lookupTransform(local_frame, base_frame, stamp,
        rclcpp::Duration::from_seconds(0.0));
    current_pose.header.frame_id = local_frame;
    current_pose.header.stamp = common.header.stamp;
    current_pose.pose.position.x = local_from_base.transform.translation.x;
    current_pose.pose.position.y = local_from_base.transform.translation.y;
    current_pose.pose.position.z = local_from_base.transform.translation.z;
    current_pose.pose.orientation = local_from_base.transform.rotation;
  } catch (const tf2::TransformException & e) {
    NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "pose_unavailable reason=%s query_frame=%s local_frame=%s "
      "base_frame=%s detail=%s",
      independent_correction_ ? "local_tf_lookup_failed" : "common_tf_lookup_failed",
      path_frame.c_str(), local_frame.c_str(),
      base_frame.c_str(), e.what());
    return false;
  }
  const double pose_age = (now() - rclcpp::Time(current_pose.header.stamp, clock_type)).seconds();
  const double max_pose_age = get_parameter("max_pose_age").as_double();
  if (!isPoseFresh(current_pose))
  {
    NAV_ASYNC_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "pose_unavailable reason=%s age=%.3fs max_age=%.3fs "
      "pose_stamp=%.3f now=%.3f query_frame=%s local_frame=%s",
      independent_correction_ ? "invalid_or_stale_local_tf" : "invalid_or_stale_common_tf",
      pose_age, max_pose_age, rclcpp::Time(current_pose.header.stamp, clock_type).seconds(),
      now().seconds(), path_frame.c_str(), local_frame.c_str());
    return false;
  }
  pose = current_pose;
  return true;
}

void ControllerServer::speedLimitCallback(const nav2_msgs::msg::SpeedLimit::SharedPtr msg)
{
  ControllerMap::iterator it;
  for (it = controllers_.begin(); it != controllers_.end(); ++it) {
    it->second->setSpeedLimit(msg->speed_limit, msg->percentage);
  }
}

rcl_interfaces::msg::SetParametersResult
ControllerServer::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;

  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    // If we are trying to change the parameter of a plugin we can just skip it at this point
    // as they handle parameter changes themselves and don't need to lock the mutex
    if (name.find('.') != std::string::npos) {
      continue;
    }

    if (name == "use_independent_localization_correction") {
      result.successful = false;
      result.reason = "Correction mode is configure-time only";
      return result;
    }
    if (name == "navigation_data_timeout" || name == "max_pose_age" ||
      name == "max_global_correction_age" ||
      name == "controller_frequency")
    {
      if (type != ParameterType::PARAMETER_DOUBLE ||
        !std::isfinite(parameter.as_double()) || parameter.as_double() < 0.0 ||
        (parameter.as_double() == 0.0 && name != "max_global_correction_age"))
      {
        result.successful = false;
        result.reason = "Timing parameters must be finite positive doubles (zero allowed for correction age)";
        return result;
      }
    }

    if (!dynamic_params_lock_.try_lock()) {
      RCLCPP_WARN(
        get_logger(),
        "Unable to dynamically change Parameters while the controller is currently running");
      result.successful = false;
      result.reason =
        "Unable to dynamically change Parameters while the controller is currently running";
      return result;
    }

    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == "controller_frequency") {
        controller_frequency_ = parameter.as_double();
      } else if (name == "min_x_velocity_threshold") {
        min_x_velocity_threshold_ = parameter.as_double();
      } else if (name == "min_y_velocity_threshold") {
        min_y_velocity_threshold_ = parameter.as_double();
      } else if (name == "min_theta_velocity_threshold") {
        min_theta_velocity_threshold_ = parameter.as_double();
      } else if (name == "failure_tolerance") {
        failure_tolerance_ = parameter.as_double();
      }
    }

    dynamic_params_lock_.unlock();
  }

  result.successful = true;
  return result;
}

}  // namespace nav2_controller

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(nav2_controller::ControllerServer)
