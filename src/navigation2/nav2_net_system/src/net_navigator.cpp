// Copyright 2026
// Author: Wei Wang -> shaxikai@outlook.com

#include "net_navigator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <filesystem>

#include <sstream>
#include <fmt/format.h>
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/string.hpp"

#include "lifecycle_msgs/msg/state.hpp"
#include "std_msgs/msg/empty.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"
#include "rclcpp_action/types.hpp"

namespace
{
const char * stateStr(nav2_net_system::NavigatorState s)
{
  using NS = nav2_net_system::NavigatorState;
  switch (s) {
    case NS::IDLE:      return "IDLE";
    case NS::PLANNING:  return "PLANNING";
    case NS::EXECUTING: return "EXECUTING";
    default:            return "UNKNOWN";
  }
}

const char * actionResultCodeStr(const rclcpp_action::ResultCode code)
{
  switch (code) {
    case rclcpp_action::ResultCode::UNKNOWN:    return "UNKNOWN";
    case rclcpp_action::ResultCode::SUCCEEDED:  return "SUCCEEDED";
    case rclcpp_action::ResultCode::CANCELED:   return "CANCELED";
    case rclcpp_action::ResultCode::ABORTED:    return "ABORTED";
    default:                                    return "UNRECOGNIZED";
  }
}
}  // namespace

namespace nav2_net_system
{

void NetNavigator::publishLog(const std::string& level, const std::string& msg)
{
  std_msgs::msg::String m;
  m.data = level + ": " + msg;
  log_pub_->publish(m);
}

NetNavigator::NetNavigator(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("net_navigator", "", options),
  last_follow_send_time_(std::chrono::steady_clock::time_point{}),
  nav_to_pose_start_time_(std::chrono::steady_clock::time_point{})
{
  declare_parameter("global_frame", std::string("map"));
  declare_parameter("robot_base_frame", std::string("base_link"));
  declare_parameter("goal_xy_tolerance", 0.3);
  declare_parameter("planning_period_s", 1.0);
  declare_parameter("goal_match_tolerance", 0.05);
  declare_parameter("controller_id", std::string("FollowPath"));
  declare_parameter("goal_checker_id", std::string("general_goal_checker"));
  declare_parameter("follow_path_action", std::string("/follow_path"));
  declare_parameter("compute_path_action", std::string("/compute_path_to_pose"));
  declare_parameter("executing_freq_hz", 1.0);
  declare_parameter("planning_timeout_s", 10.0);
  declare_parameter("max_replan_attempts", 2);
  declare_parameter("keepout_replan_radius", 0.45);
}

nav2_util::CallbackReturn
NetNavigator::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  get_parameter("global_frame", global_frame_);
  get_parameter("robot_base_frame", robot_frame_);
  get_parameter("goal_xy_tolerance", goal_xy_tolerance_);
  get_parameter("planning_period_s", planning_period_s_);
  get_parameter("goal_match_tolerance", goal_match_tolerance_);
  get_parameter("controller_id", controller_id_);
  get_parameter("goal_checker_id", goal_checker_id_);
  get_parameter("follow_path_action", follow_path_action_);
  get_parameter("compute_path_action", compute_path_action_);
  get_parameter("executing_freq_hz", executing_freq_hz_);
  get_parameter("planning_timeout_s", planning_timeout_s_);
  get_parameter("max_replan_attempts", max_replan_attempts_);
  get_parameter("keepout_replan_radius", keepout_replan_radius_);
  if (!std::isfinite(keepout_replan_radius_) || keepout_replan_radius_ < 0.0) {
    RCLCPP_ERROR(get_logger(), "keepout_replan_radius must be finite and non-negative");
    return nav2_util::CallbackReturn::FAILURE;
  }
  if (max_replan_attempts_ < 0 || !std::isfinite(executing_freq_hz_) || executing_freq_hz_ <= 0.0)
  {
    RCLCPP_ERROR(get_logger(), "Invalid route execution parameters");
    return nav2_util::CallbackReturn::FAILURE;
  }
  declare_parameter<bool>("require_localization_ready", false);
  get_parameter("require_localization_ready", require_localization_ready_);
  localization_ready_ = !require_localization_ready_;

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "goal_pose", rclcpp::QoS(10),
    std::bind(&NetNavigator::onGoal, this, std::placeholders::_1));

  keepout_mask_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    "keepout_filter_mask", rclcpp::QoS(1).transient_local().reliable(),
    std::bind(&NetNavigator::onKeepoutMask, this, std::placeholders::_1));

  if (require_localization_ready_) {
    localization_status_sub_ = create_subscription<std_msgs::msg::String>(
      "backend_status", rclcpp::QoS(1).transient_local(),
      std::bind(&NetNavigator::onLocalizationStatus, this, std::placeholders::_1));
  }

  cancel_sub_ = create_subscription<std_msgs::msg::Empty>(
    "cancel_navigation", rclcpp::QoS(1),
    std::bind(&NetNavigator::onCancelNavigation, this, std::placeholders::_1));

  global_path_pub_ = create_publisher<nav_msgs::msg::Path>(
    "global_path", rclcpp::QoS(1).transient_local());

  log_pub_ = create_publisher<std_msgs::msg::String>("log/event", 10);
  record_pub_ = create_publisher<std_msgs::msg::String>("/log/record", 10);

  follow_client_ = rclcpp_action::create_client<FollowPath>(
    this, follow_path_action_);
  compute_client_ = rclcpp_action::create_client<ComputePathToPose>(
    this, compute_path_action_);

  timer_ = create_wall_timer(
    std::chrono::milliseconds(10),  // 100Hz 状态机 tick
    std::bind(&NetNavigator::onPlanTick, this));
  timer_->cancel();

  nav_to_pose_action_server_ = rclcpp_action::create_server<NavigateToPose>(
    this,
    "navigate_to_pose",
    [this](const rclcpp_action::GoalUUID & uuid,
           std::shared_ptr<const NavigateToPose::Goal> goal) {
      return navToPoseGoalCallback(uuid, goal);
    },
    [this](std::shared_ptr<GoalHandleNavigateToPose> goal_handle) {
      return navToPoseCancelCallback(goal_handle);
    },
    [this](std::shared_ptr<GoalHandleNavigateToPose> goal_handle) {
      navToPoseAcceptedCallback(goal_handle);
    });

  publishLog("info", fmt::format("configured map={} base={} compute={} follow={} period={:.2f}s",
    global_frame_, robot_frame_, compute_path_action_,
    follow_path_action_, planning_period_s_));

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
NetNavigator::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  createBond();
  if (timer_) {
    timer_->reset();
  }
  publishLog("info", fmt::format("Activated (state={})", stateStr(state_)));
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
NetNavigator::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  if (timer_) {
    timer_->cancel();
  }

  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  cancelAllActive();
  setState(NavigatorState::IDLE);
  destroyBond();
  publishLog("info", "Deactivated");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
NetNavigator::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  goal_sub_.reset();
  keepout_mask_sub_.reset();
  global_path_pub_.reset();
  follow_client_.reset();
  compute_client_.reset();
  timer_.reset();
  nav_to_pose_action_server_.reset();
  cancel_sub_.reset();
  tf_listener_.reset();
  tf_buffer_.reset();

  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  active_follow_handle_.reset();
  active_compute_handle_.reset();
  active_nav_to_pose_handle_.reset();
  clearRoute();
  last_follow_send_time_ = std::chrono::steady_clock::time_point{};

  setState(NavigatorState::IDLE);

  publishLog("info", "Cleaned up");
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
NetNavigator::on_shutdown(const rclcpp_lifecycle::State & /*state*/)
{
  publishLog("info", "Shutdown");
  return nav2_util::CallbackReturn::SUCCESS;
}

// ============================================================================
// 状态机核心
// ============================================================================

void NetNavigator::setState(NavigatorState new_state)
{
  if (state_ != new_state) {
    publishLog("info", fmt::format("state_change {} -> {}", stateStr(state_), stateStr(new_state)));
    state_ = new_state;
  }
}

// ============================================================================
// NavigateToPose Action Server
// ============================================================================

rclcpp_action::GoalResponse
NetNavigator::navToPoseGoalCallback(
  const rclcpp_action::GoalUUID & /*uuid*/,
  std::shared_ptr<const NavigateToPose::Goal> goal)
{
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return rclcpp_action::GoalResponse::REJECT;
  }
  const auto & p = goal->pose.pose.position;
  publishLog("info", fmt::format("NavigateToPose goal (x={:.2f} y={:.2f})", p.x, p.y));
  if (require_localization_ready_ && !localization_ready_) {
    publishLog("warn", "Rejecting navigation goal: localization is not committed");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse
NetNavigator::navToPoseCancelCallback(std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
{
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  if (goal_handle != active_nav_to_pose_handle_) {
    return rclcpp_action::CancelResponse::REJECT;
  }
  // rclcpp_action enters CANCELING only after this callback returns ACCEPT.
  // The next state-machine tick cancels the child actions and completes it.
  return rclcpp_action::CancelResponse::ACCEPT;
}

void NetNavigator::navToPoseAcceptedCallback(std::shared_ptr<GoalHandleNavigateToPose> goal_handle)
{
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  cancelAllActive();

  active_nav_to_pose_handle_ = goal_handle;
  nav_to_pose_start_time_ = std::chrono::steady_clock::now();

  // 触发 PLANNING
  latest_goal_ = goal_handle->get_goal()->pose;

  {
    const auto & gp = latest_goal_.pose.position;
    const auto & go = latest_goal_.pose.orientation;
    double gr, gpi, gy;
    tf2::Matrix3x3(tf2::Quaternion(go.x, go.y, go.z, go.w)).getRPY(gr, gpi, gy);
    auto m = std_msgs::msg::String();
    m.data = fmt::format("{:.6f},{},{},{},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f}",
      now().seconds(), "net", "goal", static_cast<int>(exec_status_),
      gp.x, gp.y, gp.z, gr, gpi, gy);
    record_pub_->publish(m);
  }

  setState(NavigatorState::PLANNING);
}

void NetNavigator::publishNavigateToPoseFeedback(
  std::shared_ptr<GoalHandleNavigateToPose> goal_handle, float distance_remaining)
{
  if (!goal_handle || !goal_handle->is_active()) {
    return;
  }

  geometry_msgs::msg::PoseStamped robot;
  if (!getRobotPose(robot)) {
    return;
  }

  NavigateToPose::Feedback feedback;
  feedback.current_pose = robot;
  feedback.navigation_time = rclcpp::Duration::from_seconds(
    std::chrono::duration<double>(std::chrono::steady_clock::now() - nav_to_pose_start_time_).count());
  feedback.distance_remaining = distance_remaining;

  goal_handle->publish_feedback(std::make_shared<NavigateToPose::Feedback>(feedback));
}

void NetNavigator::answerNavigateToPoseResult(
  std::shared_ptr<rclcpp_action::ServerGoalHandle<NavigateToPose>> goal_handle,
  const rclcpp_action::ResultCode code,
  const NavigateToPose::Result & /*result*/)
{
  if (!goal_handle || !goal_handle->is_active()) {
    return;
  }

  const char * result_str = "unknown";
  if (code == rclcpp_action::ResultCode::SUCCEEDED) result_str = "succeeded";
  else if (code == rclcpp_action::ResultCode::CANCELED) result_str = "canceled";
  else if (code == rclcpp_action::ResultCode::ABORTED) result_str = "aborted";
  publishLog("info", fmt::format("NavigateToPose result={}", result_str));

  auto result_msg = std::make_shared<NavigateToPose::Result>();
  if (code == rclcpp_action::ResultCode::SUCCEEDED) {
    goal_handle->succeed(result_msg);
  } else if (code == rclcpp_action::ResultCode::CANCELED) {
    if (goal_handle->is_canceling()) {
      try {
        goal_handle->canceled(result_msg);
      } catch (const rclcpp::exceptions::RCLError &) {
        goal_handle->abort(result_msg);
      }
    } else {
      goal_handle->abort(result_msg);
    }
  } else {
    goal_handle->abort(result_msg);
  }
}

// ============================================================================
// 事件处理
// ============================================================================

void NetNavigator::onCancelNavigation(std_msgs::msg::Empty::SharedPtr /*msg*/)
{
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  cancelAllActive();
  const auto & last = latest_goal_.pose.position;
  publishLog("info", fmt::format("Goal canceled (x={:.2f} y={:.2f})", last.x, last.y));
  setState(NavigatorState::IDLE);
}

void NetNavigator::onLocalizationStatus(std_msgs::msg::String::ConstSharedPtr message)
{
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  if (message->data == "localization_committed" || message->data == "localized") {
    localization_ready_ = true;
    publishLog("info", "NAVIGATION_READY localization committed");
    return;
  }
  if (message->data != "relocalization_in_progress" &&
      message->data != "localization_failed" &&
      message->data != "waiting_initialpose" &&
      message->data != "waiting_map") {
    return;
  }
  localization_ready_ = false;
  cancelAllActive();
  setState(NavigatorState::IDLE);
  publishLog("warn", "NAVIGATION_NOT_READY localization transition");
}

bool NetNavigator::routeIntersectsKeepout(const nav_msgs::msg::OccupancyGrid & mask) const
{
  if (mission_route_.poses.empty() || mask.info.width == 0 || mask.info.height == 0 ||
    mask.info.resolution <= 0.0 || mask.header.frame_id != global_frame_ ||
    mask.data.size() != static_cast<std::size_t>(mask.info.width) * mask.info.height)
  {
    return false;
  }

  const double resolution = mask.info.resolution;
  const double origin_x = mask.info.origin.position.x;
  const double origin_y = mask.info.origin.position.y;
  const double origin_yaw = tf2::getYaw(mask.info.origin.orientation);
  const double c = std::cos(origin_yaw);
  const double s = std::sin(origin_yaw);
  const int radius_cells = static_cast<int>(std::ceil(keepout_replan_radius_ / resolution));
  const double sample_step = std::max(0.5 * resolution, 0.02);

  const auto blocked_near = [&](double wx, double wy) {
    const double dx = wx - origin_x;
    const double dy = wy - origin_y;
    const double gx = (c * dx + s * dy) / resolution;
    const double gy = (-s * dx + c * dy) / resolution;
    const int cx = static_cast<int>(std::floor(gx));
    const int cy = static_cast<int>(std::floor(gy));
    for (int iy = cy - radius_cells; iy <= cy + radius_cells; ++iy) {
      if (iy < 0 || iy >= static_cast<int>(mask.info.height)) {continue;}
      for (int ix = cx - radius_cells; ix <= cx + radius_cells; ++ix) {
        if (ix < 0 || ix >= static_cast<int>(mask.info.width)) {continue;}
        const double lx = (ix + 0.5) * resolution;
        const double ly = (iy + 0.5) * resolution;
        const double cell_x = origin_x + c * lx - s * ly;
        const double cell_y = origin_y + s * lx + c * ly;
        if (std::hypot(cell_x - wx, cell_y - wy) > keepout_replan_radius_ + 0.5 * resolution) {
          continue;
        }
        if (mask.data[static_cast<std::size_t>(iy) * mask.info.width + ix] >= 100) {
          return true;
        }
      }
    }
    return false;
  };

  for (std::size_t i = 0; i < mission_route_.poses.size(); ++i) {
    const auto & p = mission_route_.poses[i].pose.position;
    if (blocked_near(p.x, p.y)) {return true;}
    if (i == 0) {continue;}
    const auto & prev = mission_route_.poses[i - 1].pose.position;
    const double length = std::hypot(p.x - prev.x, p.y - prev.y);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / sample_step)));
    for (int k = 1; k < steps; ++k) {
      const double t = static_cast<double>(k) / steps;
      if (blocked_near(prev.x + t * (p.x - prev.x), prev.y + t * (p.y - prev.y))) {
        return true;
      }
    }
  }
  return false;
}

void NetNavigator::onKeepoutMask(nav_msgs::msg::OccupancyGrid::ConstSharedPtr message)
{
  if (!message) {return;}
  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  if (state_ != NavigatorState::EXECUTING || mission_route_.poses.empty() ||
    !routeIntersectsKeepout(*message))
  {
    return;
  }
  replanForKeepoutChange();
}

void NetNavigator::replanForKeepoutChange()
{
  // Preserve the parent NavigateToPose goal. Invalidate child callbacks before
  // canceling FollowPath so its cancellation result cannot abort the mission.
  ++generation_;
  follow_pending_ = false;
  if (active_follow_handle_ && follow_client_) {
    follow_client_->async_cancel_goal(active_follow_handle_);
    active_follow_handle_.reset();
  }
  if (active_compute_handle_ && compute_client_) {
    compute_client_->async_cancel_goal(active_compute_handle_);
    active_compute_handle_.reset();
  }
  compute_request_sent_ = false;
  replan_attempts_ = 0;
  clearRoute();
  next_replan_time_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  publishLog("warn", "Active route intersects updated keepout mask; stopping FollowPath and replanning");
  setState(NavigatorState::PLANNING);
}

void NetNavigator::onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  if (require_localization_ready_ && !localization_ready_) {
    publishLog("warn", "Ignoring goal: localization is not committed");
    return;
  }
  // 非激活状态忽略 goal
  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    publishLog("warn", "Ignoring goal: not active");
    return;
  }

  std::lock_guard<std::recursive_mutex> lock(state_mutex_);
  latest_goal_ = *msg;
  cancelAllActive();
  const auto & last = msg->pose.position;
  publishLog("info", fmt::format("Goal received (x={:.2f} y={:.2f})", last.x, last.y));

  {
    const auto & gp = msg->pose.position;
    const auto & go = msg->pose.orientation;
    double gr, gpi, gy;
    tf2::Matrix3x3(tf2::Quaternion(go.x, go.y, go.z, go.w)).getRPY(gr, gpi, gy);
    auto m = std_msgs::msg::String();
    m.data = fmt::format("{:.6f},{},{},{},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f}",
      now().seconds(), "net", "goal", static_cast<int>(exec_status_),
      gp.x, gp.y, gp.z, gr, gpi, gy);
    record_pub_->publish(m);
  }

  setState(NavigatorState::PLANNING);
}

// ============================================================================
// 主循环：分派到各状态处理
// ============================================================================

void NetNavigator::onPlanTick()
{
  // 非激活状态不做任何事
  if (get_current_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    return;
  }

  std::lock_guard<std::recursive_mutex> state_lock(state_mutex_);
  if (active_nav_to_pose_handle_ && active_nav_to_pose_handle_->is_canceling()) {
    cancelAllActive();
    setState(NavigatorState::IDLE);
    return;
  }
  switch (state_) {
    case NavigatorState::IDLE:
      handleIdle();
      break;
    case NavigatorState::PLANNING:
      // PLANNING 需要当前目标（转换到 map 坐标系）
      {
        geometry_msgs::msg::PoseStamped goal_in_map;
        {
          std::lock_guard<std::recursive_mutex> lock(state_mutex_);
          goal_in_map = latest_goal_;
        }
        if (!transformGoalToGlobalFrame(goal_in_map, goal_in_map)) {
          return;
        }
        handlePlanning(goal_in_map);
      }
      break;
    case NavigatorState::EXECUTING:
      handleExecuting();
      break;
  }
}

// ============================================================================
// 各状态处理
// ============================================================================

void NetNavigator::handleIdle()
{
  // IDLE：无事可做
}

void NetNavigator::handlePlanning(const geometry_msgs::msg::PoseStamped & goal)
{
  if (std::chrono::steady_clock::now() < next_replan_time_) {return;}
  // 检查是否有未完成的规划请求
  if (compute_request_sent_) {
    // 检查超时
    auto elapsed = std::chrono::steady_clock::now() - compute_request_sent_time_;
    if (std::chrono::duration<double>(elapsed).count() > planning_timeout_s_) {
      publishLog("warn", fmt::format("planning_timeout ({:.1f}s > {:.1f}s)",
        std::chrono::duration<double>(elapsed).count(), planning_timeout_s_));
      ++generation_;
      if (active_compute_handle_) {compute_client_->async_cancel_goal(active_compute_handle_);}
      active_compute_handle_.reset();
      compute_request_sent_ = false;
      finishNavigation(rclcpp_action::ResultCode::ABORTED);
    }
    return;
  }

  // 检查 action server 就绪
  if (!compute_client_->action_server_is_ready()) {
    publishLog("warn", "compute_path_not_ready");
    return;
  }
  if (!follow_client_->action_server_is_ready()) {
    publishLog("warn", "follow_path_not_ready");
    return;
  }

  const auto generation = generation_;

  // 发送规划请求
  ComputePathToPose::Goal cp_goal;
  cp_goal.use_start = false;              // Planner server obtains the current map-frame pose.
  cp_goal.goal = goal;
  cp_goal.goal.header.stamp = now();
  cp_goal.goal.header.frame_id = global_frame_;

  rclcpp_action::Client<ComputePathToPose>::SendGoalOptions opts;
  opts.goal_response_callback =
    [this, generation](GoalHandleComputePath::SharedPtr handle) {
      std::lock_guard<std::recursive_mutex> lock(state_mutex_);
      if (generation != generation_ || state_ != NavigatorState::PLANNING) {
        if (handle && compute_client_) {compute_client_->async_cancel_goal(handle);}
        return;
      }
      if (!handle) {
        publishLog("warn", "ComputePathToPose rejected");
        compute_request_sent_ = false;
        finishNavigation(rclcpp_action::ResultCode::ABORTED);
        return;
      }
      active_compute_handle_ = handle;
    };

  opts.result_callback =
    [this, generation](const GoalHandleComputePath::WrappedResult & wrapped) {
      std::lock_guard<std::recursive_mutex> lock(state_mutex_);
      if (generation != generation_ || state_ != NavigatorState::PLANNING) {return;}
      active_compute_handle_.reset();
      compute_request_sent_ = false;
      if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || !wrapped.result) {
        publishLog("warn", fmt::format("ComputePathToPose failed ({})", actionResultCodeStr(wrapped.code)));
        finishNavigation(rclcpp_action::ResultCode::ABORTED);
        return;
      }
      const auto & path = wrapped.result->path;
      if (path.poses.empty() || path.header.frame_id != global_frame_ ||
        std::any_of(path.poses.begin(), path.poses.end(), [&path](const auto & pose) {
          return (!pose.header.frame_id.empty() && pose.header.frame_id != path.header.frame_id) ||
            !std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y);
        }))
      {
        publishLog("warn", "ComputePathToPose returned invalid path");
        finishNavigation(rclcpp_action::ResultCode::ABORTED);
        return;
      }

      mission_route_ = path;
      std::vector<RoutePoint> points;
      points.reserve(path.poses.size());
      for (const auto & pose : path.poses) {
        points.push_back({pose.pose.position.x, pose.pose.position.y});
      }
      route_progress_.reset(std::move(points));
      // Publish exactly the planner's returned geometry, not a robot-to-route chord.
      global_path_pub_->publish(mission_route_);
      last_follow_send_time_ = {};
      setState(NavigatorState::EXECUTING);
    };

  compute_client_->async_send_goal(cp_goal, opts);
  compute_request_sent_ = true;
  compute_request_sent_time_ = std::chrono::steady_clock::now();
  publishLog("debug", "Sent ComputePathToPose request");
}

void NetNavigator::handleExecuting()
{
  // =========================================================================
  // 1. 节流
  // =========================================================================
  auto now_time = std::chrono::steady_clock::now();
  auto executing_period = std::chrono::milliseconds(static_cast<int>(1000.0 / executing_freq_hz_));

  if (now_time - last_follow_send_time_ < executing_period) {
    return;
  }
  last_follow_send_time_ = now_time;

  exec_status_ = nav2_common::ExecStatus::OK;

  geometry_msgs::msg::PoseStamped robot;
  if (!getRobotPose(robot)) {
    exec_status_ = nav2_common::ExecStatus::NET_NO_ROBOT_POS;
  }

  float distance_remaining = 0.0f;
  if (exec_status_ == nav2_common::ExecStatus::OK) {
    if (mission_route_.poses.empty()) {
      finishNavigation(rclcpp_action::ResultCode::ABORTED);
      return;
    }
    route_progress_.observe(robot.pose.position.x, robot.pose.position.y);
    // Estimated XY progress is feedback only; never use it to prune the
    // authoritative SE(2) route or skip a same-position rotation.
    const double total = route_progress_.total();
    const auto & goal = mission_route_.poses.back().pose.position;
    const double goal_distance = std::hypot(robot.pose.position.x - goal.x, robot.pose.position.y - goal.y);
    distance_remaining = static_cast<float>(std::max(total - route_progress_.progress(), goal_distance));

    if (active_nav_to_pose_handle_) {
      publishNavigateToPoseFeedback(active_nav_to_pose_handle_, distance_remaining);
    }

    // Submit the immutable full route exactly once per successful planning
    // request. ControllerServer/TEB own local guide selection and progress.
    if (!active_follow_handle_ && !follow_pending_) {
      if (!follow_client_->action_server_is_ready()) {
        publishLog("warn", "FollowPath not ready, waiting to submit full route");
        exec_status_ = nav2_common::ExecStatus::NET_FOLLOW_NOT_READY;
      } else {
        sendFollowPath();
      }
    }
  }

  {
    double rx = 0, ry = 0, rz = 0, rr = 0, rpi = 0, ryaw = 0;
    if (getRobotPose(robot)) {
      rx = robot.pose.position.x;
      ry = robot.pose.position.y;
      rz = robot.pose.position.z;
      const auto & ro = robot.pose.orientation;
      tf2::Matrix3x3(tf2::Quaternion(ro.x, ro.y, ro.z, ro.w)).getRPY(rr, rpi, ryaw);
    }
    double tx = 0, ty = 0, tz = 0, tr = 0, tpi = 0, tyaw = 0;
    if (!mission_route_.poses.empty()) {
      tx = mission_route_.poses.back().pose.position.x;
      ty = mission_route_.poses.back().pose.position.y;
      tz = mission_route_.poses.back().pose.position.z;
      const auto & go = mission_route_.poses.back().pose.orientation;
      tf2::Matrix3x3(tf2::Quaternion(go.x, go.y, go.z, go.w)).getRPY(tr, tpi, tyaw);
    }
    auto m = std_msgs::msg::String();
    m.data = fmt::format("{:.6f},{},{},{},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f},{:.3f}",
      now().seconds(), "net", "exec", static_cast<int>(exec_status_),
      rx, ry, rz, rr, rpi, ryaw,
      distance_remaining,
      tx, ty, tz, tr, tpi, tyaw);
    record_pub_->publish(m);
  }
}

// ============================================================================
// 工具方法
// ============================================================================

bool NetNavigator::getRobotPose(geometry_msgs::msg::PoseStamped & robot_out)
{
  try {
    const auto tf = tf_buffer_->lookupTransform(
      global_frame_, robot_frame_, tf2::TimePointZero);
    robot_out.header.frame_id = global_frame_;
    robot_out.header.stamp = tf.header.stamp;
    robot_out.pose.position.x = tf.transform.translation.x;
    robot_out.pose.position.y = tf.transform.translation.y;
    robot_out.pose.position.z = tf.transform.translation.z;
    robot_out.pose.orientation = tf.transform.rotation;
    return true;
  } catch (const tf2::TransformException & ex) {
    publishLog("warn", fmt::format("tf_lookup_failed error={}", ex.what()));
    return false;
  }
}

bool NetNavigator::transformGoalToGlobalFrame(
  const geometry_msgs::msg::PoseStamped & goal_in,
  geometry_msgs::msg::PoseStamped & goal_out)
{
  if (goal_in.header.frame_id == global_frame_) {
    goal_out = goal_in;
    return true;
  }
  try {
    goal_out = tf_buffer_->transform(goal_in, global_frame_, tf2::durationFromSec(0.2));
    return true;
  } catch (const tf2::TransformException & ex) {
    publishLog("warn", fmt::format("tf_lookup_failed goal={}", ex.what()));
    return false;
  }
}

void NetNavigator::cancelAllActive()
{
  ++generation_;
  compute_request_sent_ = false;
  follow_pending_ = false;
  replan_attempts_ = 0;
  next_replan_time_ = {};
  clearRoute();
  if (active_compute_handle_ && compute_client_) {
    compute_client_->async_cancel_goal(active_compute_handle_);
    active_compute_handle_.reset();
  }

  if (active_follow_handle_ && follow_client_) {
    follow_client_->async_cancel_goal(active_follow_handle_);
    active_follow_handle_.reset();
  }

  if (active_nav_to_pose_handle_) {
    auto result_msg = std::make_shared<NavigateToPose::Result>();
    if (active_nav_to_pose_handle_->is_canceling()) {
      active_nav_to_pose_handle_->canceled(result_msg);
    } else if (active_nav_to_pose_handle_->is_active()) {
      active_nav_to_pose_handle_->abort(result_msg);
    }
    active_nav_to_pose_handle_.reset();
  }
}

void NetNavigator::clearRoute()
{
  mission_route_ = nav_msgs::msg::Path{};
  route_progress_.reset({});
  if (global_path_pub_) {
    nav_msgs::msg::Path empty;
    empty.header.frame_id = global_frame_;
    empty.header.stamp = now();
    global_path_pub_->publish(empty);
  }
}

void NetNavigator::finishNavigation(rclcpp_action::ResultCode code)
{
  clearRoute();
  if (active_nav_to_pose_handle_) {
    answerNavigateToPoseResult(active_nav_to_pose_handle_, code, NavigateToPose::Result{});
    active_nav_to_pose_handle_.reset();
  }
  setState(NavigatorState::IDLE);
}

void NetNavigator::requestReplan(const std::string & reason)
{
  // Called only after the active FollowPath has terminated (or before sending).
  if (replan_attempts_ >= max_replan_attempts_) {
    publishLog("warn", "Replan budget exhausted: " + reason);
    finishNavigation(rclcpp_action::ResultCode::ABORTED);
    return;
  }
  ++replan_attempts_;
  ++generation_;
  clearRoute();
  next_replan_time_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  publishLog("warn", fmt::format("Replan {}/{}: {}", replan_attempts_, max_replan_attempts_, reason));
  setState(NavigatorState::PLANNING);
}

void NetNavigator::sendFollowPath()
{
  FollowPath::Goal goal_msg;
  // Preserve every planner pose, including identical XY with different yaw,
  // and its original header. No slicing, resampling or tangent orientation.
  goal_msg.path = mission_route_;
  goal_msg.controller_id = controller_id_;
  goal_msg.goal_checker_id = goal_checker_id_;
  const auto generation = generation_;
  follow_pending_ = true;

  rclcpp_action::Client<FollowPath>::SendGoalOptions opts;
  opts.goal_response_callback =
    [this, generation](GoalHandleFollowPath::SharedPtr handle) {
      std::lock_guard<std::recursive_mutex> lock(state_mutex_);
      if (generation != generation_ || state_ != NavigatorState::EXECUTING) {
        if (handle && follow_client_) {follow_client_->async_cancel_goal(handle);}
        return;
      }
      follow_pending_ = false;
      if (!handle) {
        requestReplan("FollowPath rejected");
        return;
      }
      active_follow_handle_ = handle;
    };

  opts.result_callback =
    [this, generation](const GoalHandleFollowPath::WrappedResult & result) {
      std::lock_guard<std::recursive_mutex> lock(state_mutex_);
      if (generation != generation_ || state_ != NavigatorState::EXECUTING ||
        !active_follow_handle_ || active_follow_handle_->get_goal_id() != result.goal_id) {return;}
      active_follow_handle_.reset();
      follow_pending_ = false;
      publishLog("debug", fmt::format("FollowPath finished (code={})", actionResultCodeStr(result.code)));
      if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        finishNavigation(rclcpp_action::ResultCode::SUCCEEDED);
      } else if (result.code == rclcpp_action::ResultCode::ABORTED) {
        requestReplan("FollowPath ABORTED");
      } else {
        // An external cancellation must never silently restart robot motion.
        finishNavigation(rclcpp_action::ResultCode::ABORTED);
      }
    };

  follow_client_->async_send_goal(goal_msg, opts);
  const auto & last = goal_msg.path.poses.back().pose.position;
  publishLog("debug", fmt::format("Sent FollowPath full route (poses={} last_x={:.2f} last_y={:.2f})",
    goal_msg.path.poses.size(), last.x, last.y));
}

}  // namespace nav2_net_system
