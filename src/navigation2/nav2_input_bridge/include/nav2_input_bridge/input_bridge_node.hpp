// Copyright 2026
#ifndef NAV2_INPUT_BRIDGE__INPUT_BRIDGE_NODE_HPP_
#define NAV2_INPUT_BRIDGE__INPUT_BRIDGE_NODE_HPP_

#include <vector>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "geographic_msgs/msg/geo_point_stamped.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "nav2_input_bridge/gps_rebase.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2/LinearMath/Transform.h"

namespace nav2_input_bridge
{

class InputBridgeNode : public rclcpp::Node
{
public:
  explicit InputBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  using FollowPath = nav2_msgs::action::FollowPath;

  // Which subscribed topic the odometry currently comes from.
  //   Primary  - local_odom_topic (the contract topic, e.g. mavros/odom)
  //   Fallback - local_odom_fallback_topic (e.g. odom), used only while the
  //              primary has never delivered a message.
  enum class OdomSource { None, Primary, Fallback };

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg, OdomSource source);
  void onGoalFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg);
  void checkOdomHealth();
  void onFcuOrigin(const geographic_msgs::msg::GeoPointStamped::SharedPtr msg);
  void onFcuState(const mavros_msgs::msg::State::SharedPtr msg);
  void checkGpsOrigin();
  void faultGpsOrigin(const char * reason);
  void publishGpsOriginReady(bool ready);
  void processGoalFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg, const std::string & source);

  void onTargetDetected(const std_msgs::msg::Bool::SharedPtr msg);
  void publishStopGoal();

  void llaToEnu(
    double lat_deg, double lon_deg, double alt_m,
    double lat0_deg, double lon0_deg, double alt0_m,
    double * east_m, double * north_m, double * up_m) const;

  std::string local_odom_topic_;
  std::string local_odom_fallback_topic_;
  std::string goal_input_topic_;
  std::string target_detected_topic_;
  std::string follow_path_action_topic_;
  std::string goal_output_topic_;
  std::string goal_output_frame_;
  bool require_goal_fix_;
  bool goal_yaw_from_bearing_;
  std::string robot_base_frame_;
  std::string tf_imu_frame_id_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_fallback_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr target_detected_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_planner_pub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr nav_run_pub_;
  rclcpp::TimerBase::SharedPtr nav_run_timer_;

  // Broadcasts /{ns}/odom -> /{ns}/base_link from the mavros odom topic.
  // (The installed mavros C++ local_position plugin CAN also broadcast this
  // TF when local_position.tf.send=true, but we do it here so the TF exists
  // independent of mavros build/version quirks, and from the exact same odom
  // that feeds the costmap. Without this TF the costmap/follow_path time out
  // with "unconnected trees".)
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::string tf_frame_id_;
  std::string source_odom_frame_;
  std::string tf_child_frame_id_;
  std::string odom_output_topic_;
  bool publish_base_odometry_{false};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr base_odom_pub_;

  // --- Odometry source selection and watchdog ------------------------------
  // The odom -> base_link TF is broadcast ONLY while odometry arrives. If no
  // odometry reaches this node the TF tree splits into two unconnected trees
  // ({map -> odom} and {base_link -> livox_frame}) and nav2's local_costmap
  // reports "Could not find a connection between map and base_link ... Tf has
  // two or more unconnected trees" — a symptom that points at TF instead of at
  // the missing odometry. The watchdog names the actual cause.
  //
  // Two topics are subscribed:
  //   primary  (local_odom_topic)            - the contract topic, e.g. mavros/odom
  //   fallback (local_odom_fallback_topic)   - e.g. odom, used only while the
  //                                            primary has never delivered a message
  // The primary wins permanently as soon as it delivers data.
  OdomSource active_odom_source_{OdomSource::None};
  rclcpp::TimerBase::SharedPtr odom_watchdog_;
  std::atomic<uint64_t> odom_count_{0};
  std::atomic<int64_t> last_odom_ns_{0};
  int64_t last_odom_log_ns_{0};
  int64_t start_ns_{0};
  double odom_timeout_s_{2.0};
  double odom_max_age_s_{1.0};
  double odom_future_tolerance_s_{0.2};
  double odom_watchdog_period_s_{1.0};

  rclcpp_action::Client<FollowPath>::SharedPtr follow_path_action_client_;

  std::mutex origin_mutex_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr origin_parameters_callback_;
  bool origin_valid_{false};
  double origin_lat_{0.0};
  double origin_lon_{0.0};
  double origin_alt_{0.0};

  std::vector<double> map_from_enu_;
  bool rebase_gps_odom_{false};
  bool fcu_connected_{false};
  bool fcu_origin_valid_{false};
  int64_t fcu_origin_set_ns_{0};  // One write request per GPS navigation session.
  bool gps_origin_fault_{false};
  bool gps_origin_ready_{false};
  bool gps_odom_started_{false};
  GpsReference fcu_origin_{0.0, 0.0, 0.0};
  GpsRebase gps_rebase_{{0.0, 0.0, 0.0}, 0.0};
  // A readback is a candidate until the next local odometry supports it.
  bool pending_fcu_origin_valid_{false};
  GpsReference pending_fcu_origin_{0.0, 0.0, 0.0};
  GpsRebase pending_gps_rebase_{{0.0, 0.0, 0.0}, 0.0};
  int64_t gps_jump_since_ns_{0};
  sensor_msgs::msg::NavSatFix::SharedPtr gps_global_fix_;
  int64_t gps_candidate_last_fix_ns_{0};
  unsigned gps_candidate_fix_count_{0};
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_global_fix_sub_;
  int64_t fcu_state_ns_{0};
  int64_t last_gps_stamp_ns_{0};
  tf2::Vector3 last_gps_position_{0.0, 0.0, 0.0};
  double gps_fcu_timeout_s_{3.0};
  double gps_odom_jump_m_{5.0};
  rclcpp::Subscription<geographic_msgs::msg::GeoPointStamped>::SharedPtr fcu_origin_sub_;
  rclcpp::Publisher<geographic_msgs::msg::GeoPointStamped>::SharedPtr fcu_origin_set_pub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr fcu_state_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gps_origin_ready_pub_;
  rclcpp::TimerBase::SharedPtr gps_origin_timer_;
};

}  // namespace nav2_input_bridge

#endif  // NAV2_INPUT_BRIDGE__INPUT_BRIDGE_NODE_HPP_
