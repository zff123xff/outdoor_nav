// Copyright 2026
// Author: Wei Wang -> shaxikai@outlook.com

#ifndef NAV2_NET_SYSTEM__NET_NAVIGATOR_HPP_
#define NAV2_NET_SYSTEM__NET_NAVIGATOR_HPP_

#include <atomic>
#include <cstdint>
#include "route_progress.hpp"
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/subscription.hpp"
#include "std_msgs/msg/bool.hpp"

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_net_system/status.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace nav2_net_system
{

/**
 * 导航状态机
 *
 *   IDLE ──(新goal)──► PLANNING ──(规划成功)──► EXECUTING
 *    ▲                     │                         │
 *    │                     │ 规划失败/被取消          │ goal 完成/被取消
 *    │                     ▼                         ▼
 *    └─────────────────── IDLE ◄─────────────────── IDLE
 */
enum class NavigatorState { IDLE, PLANNING, EXECUTING };

/// Subscribes to goal_pose, calls topology ComputePathToPose, then FollowPath on controller_server.
class NetNavigator : public nav2_util::LifecycleNode
{
public:
  explicit NetNavigator(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~NetNavigator() override = default;

  using FollowPath = nav2_msgs::action::FollowPath;
  using GoalHandleFollowPath = rclcpp_action::ClientGoalHandle<FollowPath>;
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
  using GoalHandleComputePath = rclcpp_action::ClientGoalHandle<ComputePathToPose>;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ServerGoalHandle<NavigateToPose>;

protected:
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  nav2_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

private:

  // 状态机核心
  NavigatorState state_{NavigatorState::IDLE};
  void setState(NavigatorState new_state);

  // 事件处理
  void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void onCancelNavigation(std_msgs::msg::Empty::SharedPtr msg);
  void onLocalizationStatus(std_msgs::msg::String::ConstSharedPtr message);
  void onKeepoutMask(nav_msgs::msg::OccupancyGrid::ConstSharedPtr message);
  bool routeIntersectsKeepout(const nav_msgs::msg::OccupancyGrid & mask) const;
  void replanForKeepoutChange();

  // NavigateToPose action callbacks
  rclcpp_action::GoalResponse navToPoseGoalCallback(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const NavigateToPose::Goal> goal);
  rclcpp_action::CancelResponse navToPoseCancelCallback(
    std::shared_ptr<GoalHandleNavigateToPose> goal_handle);
  void navToPoseAcceptedCallback(std::shared_ptr<GoalHandleNavigateToPose> goal_handle);
  void publishNavigateToPoseFeedback(
    std::shared_ptr<GoalHandleNavigateToPose> goal_handle, float distance_remaining);
  void answerNavigateToPoseResult(std::shared_ptr<GoalHandleNavigateToPose> goal_handle,
    const rclcpp_action::ResultCode code, const NavigateToPose::Result & result);
  void onPlanTick();

  // 各状态的处理入口（每帧只执行其中一个）
  void handleIdle();
  void handlePlanning(const geometry_msgs::msg::PoseStamped & goal);
  void handleExecuting();

  // 工具方法
  bool getRobotPose(geometry_msgs::msg::PoseStamped & robot_out);
  bool transformGoalToGlobalFrame(const geometry_msgs::msg::PoseStamped & goal_in,
                                   geometry_msgs::msg::PoseStamped & goal_out);
  void sendFollowPath();
  void requestReplan(const std::string & reason);
  void finishNavigation(rclcpp_action::ResultCode code);
  void clearRoute();
  void cancelAllActive();

  // ============ 参数 ============
  std::string global_frame_;
  std::string robot_frame_;
  double goal_xy_tolerance_;
  double planning_period_s_;
  double goal_match_tolerance_;
  std::string controller_id_;
  std::string goal_checker_id_;
  std::string follow_path_action_;
  std::string compute_path_action_;
  bool require_localization_ready_{false};
  double keepout_replan_radius_{0.45};
  bool localization_ready_{true};
  // ============ ROS 资源 ============
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr cancel_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr localization_status_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr keepout_mask_sub_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_client_;
  rclcpp_action::Client<ComputePathToPose>::SharedPtr compute_client_;
  rclcpp_action::Server<NavigateToPose>::SharedPtr nav_to_pose_action_server_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr global_path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr log_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr record_pub_;

  // ============ 导航数据 ============
  std::recursive_mutex state_mutex_;
  geometry_msgs::msg::PoseStamped latest_goal_;
  nav_msgs::msg::Path mission_route_;              // 缓存的完整规划路径（保留姿态）
  RouteProgress route_progress_;
  uint64_t generation_{0};
  bool follow_pending_{false};
  int replan_attempts_{0};
  int max_replan_attempts_{2};
  std::chrono::steady_clock::time_point next_replan_time_{};

  // ============ EXECUTING 状态下发 FollowPath 的节流控制 ============
  std::chrono::steady_clock::time_point last_follow_send_time_;
  double executing_freq_hz_{1.0};

  // Action handles
  GoalHandleFollowPath::SharedPtr active_follow_handle_;
  GoalHandleComputePath::SharedPtr active_compute_handle_;
  std::shared_ptr<GoalHandleNavigateToPose> active_nav_to_pose_handle_;
  std::chrono::steady_clock::time_point nav_to_pose_start_time_;

  // Planning request flag to avoid duplicate requests
  nav2_common::ExecStatus exec_status_{nav2_common::ExecStatus::OK};
  bool compute_request_sent_{false};
  std::chrono::steady_clock::time_point compute_request_sent_time_;
  double planning_timeout_s_{10.0};

  void publishLog(const std::string& level, const std::string& msg);
};

}  // namespace nav2_net_system

#endif  // NAV2_NET_SYSTEM__NET_NAVIGATOR_HPP_
