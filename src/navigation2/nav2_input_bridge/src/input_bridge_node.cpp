// Copyright 2026

#include "nav2_input_bridge/input_bridge_node.hpp"

#include <cmath>
#include <algorithm>
#include <array>
#include <stdexcept>
#include <vector>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <rclcpp/qos.hpp>

namespace nav2_input_bridge
{

namespace
{

// Monotonic clock, independent of ROS time (use_sim_time may pause the ROS
// clock, but the odom watchdog must keep running).
int64_t steadyNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

constexpr double kOdomGracePeriodS = 3.0;    // silence before the first complaint
constexpr double kOdomLogPeriodS = 10.0;     // repeat interval of the complaint
constexpr int64_t kOriginWriteWaitNs = 5000000000LL;  // bounded FCU write/readback window
constexpr int64_t kOriginTransitionWaitNs = 3000000000LL;

std::string durabilityName(rclcpp::DurabilityPolicy p)
{
  return p == rclcpp::DurabilityPolicy::TransientLocal ? "TRANSIENT_LOCAL" : "VOLATILE";
}

std::string reliabilityName(rclcpp::ReliabilityPolicy p)
{
  return p == rclcpp::ReliabilityPolicy::Reliable ? "RELIABLE" : "BEST_EFFORT";
}

// Summarise the matched publishers of a topic so the operator can see what
// the middleware knows about it.
std::string describePublishers(
  const rclcpp::Node * node, const std::string & topic)
{
  if (node == nullptr || topic.empty()) {
    return "  (no subscription)";
  }
  const auto pubs = node->get_publishers_info_by_topic(topic);
  if (pubs.empty()) {
    return "  (no publisher connected)";
  }
  std::string out;
  for (const auto & p : pubs) {
    const auto & q = p.qos_profile();
    out += "\n    - " + p.node_name() +
      " [durability=" + durabilityName(q.durability()) +
      ", reliability=" + reliabilityName(q.reliability()) + "]";
  }
  return out;
}

double vector_component(const tf2::Vector3 & vector, int index)
{
  if (index == 0) {return vector.x();}
  if (index == 1) {return vector.y();}
  return vector.z();
}

std::array<double, 9> skew_matrix(const tf2::Vector3 & vector)
{
  return {0.0, -vector.z(), vector.y(),
          vector.z(), 0.0, -vector.x(),
          -vector.y(), vector.x(), 0.0};
}

std::array<double, 36> project_positive_semidefinite(
  std::array<double, 36> covariance)
{
  std::array<double, 36> eigenvectors{};
  for (int index = 0; index < 6; ++index) {
    eigenvectors[index * 6 + index] = 1.0;
  }
  // Jacobi diagonalization is small and deterministic for this fixed 6x6
  // matrix. Clamping its eigenvalues removes negative roundoff or invalid
  // input directions without discarding position/angle cross covariance.
  for (int iteration = 0; iteration < 256; ++iteration) {
    int p = 0, q = 1;
    double largest = 0.0;
    for (int row = 0; row < 6; ++row) {
      for (int col = row + 1; col < 6; ++col) {
        const double value = std::abs(covariance[row * 6 + col]);
        if (value > largest) {
          largest = value;
          p = row;
          q = col;
        }
      }
    }
    if (largest <= 1e-15) break;

    const double app = covariance[p * 6 + p];
    const double aqq = covariance[q * 6 + q];
    const double apq = covariance[p * 6 + q];
    const double tau = (aqq - app) / (2.0 * apq);
    const double tangent = std::copysign(1.0, tau) /
      (std::abs(tau) + std::hypot(1.0, tau));
    const double cosine = 1.0 / std::sqrt(1.0 + tangent * tangent);
    const double sine = tangent * cosine;

    for (int index = 0; index < 6; ++index) {
      if (index == p || index == q) continue;
      const double aip = covariance[index * 6 + p];
      const double aiq = covariance[index * 6 + q];
      const double rotated_p = cosine * aip - sine * aiq;
      const double rotated_q = sine * aip + cosine * aiq;
      covariance[index * 6 + p] = covariance[p * 6 + index] = rotated_p;
      covariance[index * 6 + q] = covariance[q * 6 + index] = rotated_q;
    }
    covariance[p * 6 + p] = app - tangent * apq;
    covariance[q * 6 + q] = aqq + tangent * apq;
    covariance[p * 6 + q] = covariance[q * 6 + p] = 0.0;
    for (int index = 0; index < 6; ++index) {
      const double vip = eigenvectors[index * 6 + p];
      const double viq = eigenvectors[index * 6 + q];
      eigenvectors[index * 6 + p] = cosine * vip - sine * viq;
      eigenvectors[index * 6 + q] = sine * vip + cosine * viq;
    }
  }

  std::array<double, 36> result{};
  for (int row = 0; row < 6; ++row) {
    for (int col = 0; col < 6; ++col) {
      for (int axis = 0; axis < 6; ++axis) {
        result[row * 6 + col] += eigenvectors[row * 6 + axis] *
          std::max(0.0, covariance[axis * 6 + axis]) *
          eigenvectors[col * 6 + axis];
      }
    }
  }
  for (int row = 0; row < 6; ++row) {
    for (int col = row; col < 6; ++col) {
      const double value = 0.5 * (result[row * 6 + col] + result[col * 6 + row]);
      result[row * 6 + col] = value;
      result[col * 6 + row] = value;
    }
  }
  return result;
}

std::array<double, 36> symmetric_or_unknown_covariance(
  const std::array<double, 36> & covariance)
{
  std::array<double, 36> result{};
  bool has_information = false;
  bool finite = true;
  for (double value : covariance) {
    finite = finite && std::isfinite(value);
    has_information = has_information || std::abs(value) > 1e-15;
  }
  if (!finite || !has_information) {
    // ROS messages often leave covariance at its default all-zero value.
    // That means "unknown", not a perfect measurement.
    for (int index = 0; index < 6; ++index) result[index * 6 + index] = 1e6;
    return result;
  }
  for (int row = 0; row < 6; ++row) {
    for (int col = 0; col < 6; ++col) {
      result[row * 6 + col] =
        0.5 * (covariance[row * 6 + col] + covariance[col * 6 + row]);
    }
  }
  return project_positive_semidefinite(result);
}

std::array<double, 36> covariance_transform(
  const std::array<double, 36> & covariance,
  const std::array<double, 36> & jacobian)
{
  const auto symmetric_covariance = symmetric_or_unknown_covariance(covariance);
  std::array<double, 36> intermediate{};
  std::array<double, 36> result{};
  for (int row = 0; row < 6; ++row) {
    for (int col = 0; col < 6; ++col) {
      for (int k = 0; k < 6; ++k) {
        intermediate[row * 6 + col] +=
          jacobian[row * 6 + k] * symmetric_covariance[k * 6 + col];
      }
    }
  }
  for (int row = 0; row < 6; ++row) {
    for (int col = 0; col < 6; ++col) {
      for (int k = 0; k < 6; ++k) {
        result[row * 6 + col] +=
          intermediate[row * 6 + k] * jacobian[col * 6 + k];
      }
    }
  }
  for (int row = 0; row < 6; ++row) {
    for (int col = row; col < 6; ++col) {
      const double value = 0.5 * (result[row * 6 + col] + result[col * 6 + row]);
      result[row * 6 + col] = value;
      result[col * 6 + row] = value;
    }
  }
  return project_positive_semidefinite(result);
}

std::array<double, 9> rotation_matrix(const tf2::Matrix3x3 & rotation)
{
  std::array<double, 9> result{};
  for (int col = 0; col < 3; ++col) {
    tf2::Vector3 axis(0.0, 0.0, 0.0);
    axis[col] = 1.0;
    const auto transformed = rotation * axis;
    for (int row = 0; row < 3; ++row) {
      result[row * 3 + col] = vector_component(transformed, row);
    }
  }
  return result;
}

std::array<double, 36> twist_jacobian(
  const tf2::Matrix3x3 & rotation_base_imu, const tf2::Vector3 & imu_origin_in_base)
{
  std::array<double, 36> result{};
  const auto rotation = rotation_matrix(rotation_base_imu);
  const auto lever = skew_matrix(imu_origin_in_base);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      result[row * 6 + col] = rotation[row * 3 + col];
      result[(row + 3) * 6 + col + 3] = rotation[row * 3 + col];
      for (int k = 0; k < 3; ++k) {
        result[row * 6 + col + 3] +=
          lever[row * 3 + k] * rotation[k * 3 + col];
      }
    }
  }
  return result;
}

std::array<double, 36> pose_jacobian(const tf2::Vector3 & base_origin_in_odom)
{
  std::array<double, 36> result{};
  for (int index = 0; index < 6; ++index) {result[index * 6 + index] = 1.0;}
  const auto lever = skew_matrix(base_origin_in_odom);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      result[row * 6 + col + 3] = -lever[row * 3 + col];
    }
  }
  return result;
}

}  // namespace

InputBridgeNode::InputBridgeNode(const rclcpp::NodeOptions & options)
: Node("nav2_input_bridge", options)
{
  // Topic and action defaults are RELATIVE so the per-robot namespace (set
  // via launch `namespace=robot_namespace`) prefixes them to
  // /{robot_namespace}/... Namespaced endpoints keep multi-robot setups
  // isolated on a shared DDS domain.
  //
  // ROS 2 mavros's local_position plugin publishes ~/odom (relative to the
  // mavros namespace), not ~/local_position/odom — the latter path is
  // ROS 1 legacy.
  local_odom_topic_ = declare_parameter("local_odom_topic", std::string("mavros/odom"));
  // Fallback odometry topic, used ONLY while the primary has never delivered
  // a message. It covers a simulator that publishes straight to /{ns}/odom
  // instead of /{ns}/mavros/odom. Empty string disables the fallback.
  local_odom_fallback_topic_ = declare_parameter("local_odom_fallback_topic", std::string("odom"));
  odom_timeout_s_ = declare_parameter("odom_timeout_s", 2.0);
  odom_max_age_s_ = declare_parameter("odom_max_age_s", 1.0);
  odom_future_tolerance_s_ = declare_parameter("odom_future_tolerance_s", 0.2);
  odom_watchdog_period_s_ = declare_parameter("odom_watchdog_period_s", 1.0);
  goal_input_topic_ = declare_parameter("goal_input_topic", std::string("gp_goal"));
  target_detected_topic_ = declare_parameter("target_detected_topic", std::string("target_detected"));
  goal_output_topic_ = declare_parameter("goal_output_topic", std::string("goal_pose"));
  goal_output_frame_ = declare_parameter("goal_output_frame", std::string("map"));
  require_goal_fix_ = declare_parameter("require_nav_sat_fix", true);
  goal_yaw_from_bearing_ = declare_parameter("goal_yaw_from_bearing", false);
  follow_path_action_topic_ = declare_parameter("follow_path_action_topic", std::string("follow_path"));

  rebase_gps_odom_ = declare_parameter("rebase_gps_odom", false);
  gps_fcu_timeout_s_ = declare_parameter("gps_fcu_timeout_s", 3.0);
  gps_odom_jump_m_ = declare_parameter("gps_odom_jump_m", 5.0);
  if (rebase_gps_odom_ && (!std::isfinite(gps_fcu_timeout_s_) ||
    gps_fcu_timeout_s_ <= 0.0 || !std::isfinite(gps_odom_jump_m_) || gps_odom_jump_m_ <= 0.0))
  {
    throw std::invalid_argument("Invalid GPS odometry safety thresholds");
  }

  map_from_enu_ = declare_parameter<std::vector<double>>("map_from_enu", {0.,0.,0.,0.});
  if (map_from_enu_.size() != 4 || !std::all_of(map_from_enu_.begin(), map_from_enu_.end(),
      [](double x) {return std::isfinite(x);})) throw std::invalid_argument("invalid map_from_enu");
  const double ref_lat = declare_parameter("reference_latitude", 0.0);
  const double ref_lon = declare_parameter("reference_longitude", 0.0);
  const double ref_alt = declare_parameter("reference_altitude", 0.0);
  {
    std::lock_guard<std::mutex> lock(origin_mutex_);
    if (!GpsReference{ref_lat, ref_lon, ref_alt}.valid()) {
      origin_valid_ = false;
      RCLCPP_ERROR(
        get_logger(),
        "Invalid ENU reference: latitude in [-90,90], longitude in [-180,180]");
    } else {
      origin_lat_ = ref_lat;
      origin_lon_ = ref_lon;
      origin_alt_ = ref_alt;
      origin_valid_ = true;
      RCLCPP_INFO(
        get_logger(),
        "ENU origin from parameters: lat=%.8f deg, lon=%.8f deg, alt=%.3f m",
        ref_lat, ref_lon, ref_alt);
    }
  }

  origin_parameters_callback_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      std::lock_guard<std::mutex> lock(origin_mutex_);
      double latitude = origin_lat_, longitude = origin_lon_, altitude = origin_alt_;
      bool touched = false;
      for (const auto & parameter : parameters) {
        const auto & name = parameter.get_name();
        // The published frame and the live parameter must remain identical.
        // Changing the projection frame requires restarting navigation/TF.
        if (name == "goal_output_frame" || name == "map_from_enu" || name == "rebase_gps_odom" ||
          name == "gps_fcu_timeout_s" || name == "gps_odom_jump_m")
        {
          result.successful = false;
          result.reason = "GPS odometry settings are startup-only";
          return result;
        }
        if (name != "reference_latitude" && name != "reference_longitude" &&
          name != "reference_altitude") {continue;}
        touched = true;
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
          result.successful = false;
          result.reason = "GPS reference parameters must be doubles";
          return result;
        }
        if (name == "reference_latitude") {latitude = parameter.as_double();}
        if (name == "reference_longitude") {longitude = parameter.as_double();}
        if (name == "reference_altitude") {altitude = parameter.as_double();}
      }
      if (!touched) {return result;}
      if (rebase_gps_odom_ && (latitude != origin_lat_ || longitude != origin_lon_ ||
        altitude != origin_alt_))
      {
        result.successful = false;
        result.reason = "GPS navigation reference is fixed for the session; stop and restart navigation";
        return result;
      }
      if (!std::isfinite(latitude) || !std::isfinite(longitude) || !std::isfinite(altitude) ||
        std::abs(latitude) > 90.0 || std::abs(longitude) > 180.0)
      {
        result.successful = false;
        result.reason = "GPS reference requires finite coordinates, latitude [-90,90], longitude [-180,180]";
        return result;
      }
      if (!origin_valid_ || latitude != origin_lat_ || longitude != origin_lon_ || altitude != origin_alt_) {
        origin_lat_ = latitude; origin_lon_ = longitude; origin_alt_ = altitude; origin_valid_ = true;
        RCLCPP_INFO(get_logger(), "ENU GPS reference updated: lat=%.9f lon=%.9f alt=%.3f",
          latitude, longitude, altitude);
      }
      return result;
    });

  if (rebase_gps_odom_) {
    if (!origin_valid_ || !local_odom_fallback_topic_.empty()) {
      throw std::invalid_argument("GPS rebase requires a valid navigation origin and no fallback odometry");
    }
    gps_origin_ready_pub_ = create_publisher<std_msgs::msg::Bool>(
      "navigation/gps_origin_ready", rclcpp::QoS(1).reliable().transient_local());
    // Request the YAML reference once, before exposing navigation odometry.
    // Subscribe volatile so a retained pre-start origin is not treated as a
    // readback of the write. The hardware origin poller supplies new reports.
    fcu_origin_set_pub_ = create_publisher<geographic_msgs::msg::GeoPointStamped>(
      "mavros/set_gp_origin", rclcpp::QoS(1).reliable().durability_volatile());
    fcu_origin_sub_ = create_subscription<geographic_msgs::msg::GeoPointStamped>(
      "mavros/gp_origin", rclcpp::QoS(1).reliable().durability_volatile(),
      std::bind(&InputBridgeNode::onFcuOrigin, this, std::placeholders::_1));
    fcu_state_sub_ = create_subscription<mavros_msgs::msg::State>(
      "mavros/state", rclcpp::SensorDataQoS(),
      std::bind(&InputBridgeNode::onFcuState, this, std::placeholders::_1));
    // Optional corroboration for a late origin readback; this never replaces
    // MAVROS odometry as the TF position source.
    gps_global_fix_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      "mavros/global_position/global", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::NavSatFix::SharedPtr msg) {gps_global_fix_ = msg;});
    gps_origin_timer_ = create_wall_timer(
      std::chrono::milliseconds(200), std::bind(&InputBridgeNode::checkGpsOrigin, this));
    publishGpsOriginReady(false);
  }

  rclcpp::QoS odom_qos(10);
  odom_qos.best_effort();
  // Lambdas (not std::bind) because rclcpp only accepts a fixed set of
  // callback signatures — a bound extra argument does not fit.
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    local_odom_topic_, odom_qos,
    [this](nav_msgs::msg::Odometry::SharedPtr msg) {
      onOdom(msg, OdomSource::Primary);
    });

  if (!local_odom_fallback_topic_.empty()) {
    odom_fallback_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      local_odom_fallback_topic_, odom_qos,
      [this](nav_msgs::msg::Odometry::SharedPtr msg) {
        onOdom(msg, OdomSource::Fallback);
      });
  }

  rclcpp::QoS goal_qos(10);
  goal_qos.best_effort();
  goal_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
    goal_input_topic_, goal_qos,
    std::bind(&InputBridgeNode::onGoalFix, this, std::placeholders::_1));

  target_detected_sub_ = create_subscription<std_msgs::msg::Bool>(
    target_detected_topic_, 10,
    std::bind(&InputBridgeNode::onTargetDetected, this, std::placeholders::_1));

  goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(goal_output_topic_, 10);

  stop_planner_pub_ = create_publisher<std_msgs::msg::Bool>("stop_planner", 10);

  // Presence only: publish immediately and every wall-clock second even before
  // odometry/controller activation. Consumers must expire stale heartbeats.
  nav_run_pub_ = create_publisher<std_msgs::msg::Bool>(
    "nav_run", rclcpp::QoS(1).reliable().transient_local());
  auto publish_nav_run = [this]() {
      std_msgs::msg::Bool msg;
      msg.data = true;
      nav_run_pub_->publish(msg);
    };
  publish_nav_run();
  nav_run_timer_ = create_wall_timer(std::chrono::seconds(1), publish_nav_run);

  follow_path_action_client_ = rclcpp_action::create_client<FollowPath>(
    this,
    follow_path_action_topic_);

  // TF broadcaster for odom -> base_link. We broadcast from the mavros odom
  // we already subscribe to (the installed mavros C++ plugin could also do it
  // with local_position.tf.send=true, but doing it here is independent of
  // mavros build/version quirks — see header comment).
  //
  // Frame names must include the namespace prefix WITHOUT a leading slash:
  // get_namespace() returns "/robot_a", and the slash must be stripped so the
  // emitted frame_id is "robot_a/odom". tf2's Buffer strips a leading "/" when
  // RECEIVING (so nav still worked with "/robot_a/odom"), but the slash stays
  // in the raw /tf message — foxglove and other non-tf2 consumers treat
  // "robot_a/odom" and "/robot_a/odom" as DIFFERENT frames, splitting the TF
  // tree (static TF uses slash-less "robot_a/map") and breaking map->base_link.
  // Keep the frames slash-less here to match the static publishers.
  const std::string ns = this->get_namespace();
  const std::string prefix =
    (ns.empty() || ns == "/") ? "" : ns.substr(1);  // strip leading '/'
  tf_frame_id_ = prefix.empty() ? "odom" : prefix + "/odom";
  source_odom_frame_ = declare_parameter("source_odom_frame", tf_frame_id_);
  if (source_odom_frame_.empty()) source_odom_frame_ = tf_frame_id_;
  tf_child_frame_id_ = prefix.empty() ? "base_link" : prefix + "/base_link";
  tf_imu_frame_id_ = prefix.empty() ? "imu_link" : prefix + "/imu_link";
  robot_base_frame_ = declare_parameter("robot_base_frame", tf_child_frame_id_);
  publish_base_odometry_ = declare_parameter("publish_base_odometry", false);
  odom_output_topic_ = declare_parameter("odom_output_topic", std::string("odom"));
  if (rebase_gps_odom_ && !publish_base_odometry_) {
    throw std::invalid_argument("GPS rebase requires aligned odometry publication");
  }
  if (publish_base_odometry_) {
    base_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      odom_output_topic_, rclcpp::QoS(10).reliable());
  }
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  start_ns_ = steadyNowNs();
  last_odom_log_ns_ = start_ns_;
  odom_watchdog_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(odom_watchdog_period_s_)),
    std::bind(&InputBridgeNode::checkOdomHealth, this));

  const std::string primary_topic = odom_sub_->get_topic_name();
  const std::string fallback_topic =
    odom_fallback_sub_ ? odom_fallback_sub_->get_topic_name() : std::string("(disabled)");

  RCLCPP_INFO(
    get_logger(),
    "TF broadcaster: %s -> %s (FAST-LIO frame %s; subscribed to %s, fallback %s)",
    tf_frame_id_.c_str(), tf_child_frame_id_.c_str(),
    tf_imu_frame_id_.c_str(),
    primary_topic.c_str(), fallback_topic.c_str());
  RCLCPP_INFO(
    get_logger(),
    "The %s -> %s TF is published ONLY while odometry arrives. Without it the "
    "TF tree splits and nav2's local_costmap reports \"two or more unconnected "
    "trees\"; this node will say so explicitly if no odometry shows up.",
    tf_frame_id_.c_str(), tf_child_frame_id_.c_str());
}

void InputBridgeNode::onOdom(
  const nav_msgs::msg::Odometry::SharedPtr msg, OdomSource source)
{
  if (!msg) {return;}
  const auto & position = msg->pose.pose.position;
  const auto & orientation = msg->pose.pose.orientation;
  const auto & linear = msg->twist.twist.linear;
  const auto & angular = msg->twist.twist.angular;
  const std::array<double, 13> values = {
    position.x, position.y, position.z,
    orientation.x, orientation.y, orientation.z, orientation.w,
    linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
  if (!std::all_of(values.begin(), values.end(),
      [](double value) {return std::isfinite(value);}) ||
      !std::all_of(msg->pose.covariance.begin(), msg->pose.covariance.end(),
      [](double value) {return std::isfinite(value);}) ||
      !std::all_of(msg->twist.covariance.begin(), msg->twist.covariance.end(),
      [](double value) {return std::isfinite(value);}))
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Rejecting odometry with non-finite pose, twist or covariance");
    return;
  }
  const double q_norm_sq = orientation.x*orientation.x + orientation.y*orientation.y +
    orientation.z*orientation.z + orientation.w*orientation.w;
  if (q_norm_sq < 0.5 || q_norm_sq > 1.5) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Rejecting odometry with invalid quaternion norm %.6f", q_norm_sq);
    return;
  }
  if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Rejecting odometry with zero timestamp");
    return;
  }
  const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
  const double age_s = (now() - stamp).seconds();
  if (!std::isfinite(age_s) || age_s > odom_max_age_s_ ||
      age_s < -odom_future_tolerance_s_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Rejecting stale/future odometry age=%.3f s (max %.3f s)",
      age_s, odom_max_age_s_);
    return;
  }
  auto normalize_frame = [](std::string frame) {
    while (!frame.empty() && frame.front() == '/') frame.erase(frame.begin());
    return frame;
  };
  if (normalize_frame(msg->header.frame_id) != source_odom_frame_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Rejecting odometry parent frame '%s'; expected '%s'",
      msg->header.frame_id.c_str(), source_odom_frame_.c_str());
    return;
  }
  const std::string source_frame = normalize_frame(msg->child_frame_id);
  if (source_frame != tf_child_frame_id_ && source_frame != tf_imu_frame_id_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Rejecting odometry child frame '%s'; expected '%s' or '%s'",
      msg->child_frame_id.c_str(), tf_child_frame_id_.c_str(), tf_imu_frame_id_.c_str());
    return;
  }

  // Source selection: the primary topic (mavros/odom) wins as soon as it
  // delivers a message and keeps winning.
  //
  // The fallback topic (odom) is used ONLY when the primary is really
  // unusable: no publisher connected on the primary topic AND the primary
  // silent for longer than odom_timeout_s. The silence requirement matters
  // because the odom relay republishes the primary data on the fallback
  // topic — without it the fallback would win the race on every start and
  // log a misleading warning.
  if (source == OdomSource::Primary) {
    if (active_odom_source_ != OdomSource::Primary) {
      active_odom_source_ = OdomSource::Primary;
      RCLCPP_INFO(
        get_logger(),
        "Odometry source: primary topic '%s' is live.",
        odom_sub_->get_topic_name());
    }
  } else {
    if (active_odom_source_ == OdomSource::Primary) {
      return;  // the primary already won
    }
    if (active_odom_source_ == OdomSource::None) {
      const std::string primary_topic = odom_sub_->get_topic_name();
      const bool primary_has_publisher =
        !get_publishers_info_by_topic(primary_topic).empty();
      const double primary_silent_s = static_cast<double>(
        steadyNowNs() - start_ns_) / 1e9;
      if (primary_has_publisher || primary_silent_s < odom_timeout_s_) {
        return;  // give the primary its chance
      }
      active_odom_source_ = OdomSource::Fallback;
      RCLCPP_WARN(
        get_logger(),
        "No publisher on the primary odometry topic '%s' and no message for "
        "%.1f s; using the fallback topic '%s' for the %s -> %s TF.",
        primary_topic.c_str(), primary_silent_s,
        odom_fallback_sub_ ? odom_fallback_sub_->get_topic_name() : "",
        tf_frame_id_.c_str(), tf_child_frame_id_.c_str());
    }
    if (active_odom_source_ != OdomSource::Fallback) {
      return;
    }
  }

  if (!tf_broadcaster_) {return;}
  tf2::Quaternion normalized_q(
    orientation.x / std::sqrt(q_norm_sq), orientation.y / std::sqrt(q_norm_sq),
    orientation.z / std::sqrt(q_norm_sq), orientation.w / std::sqrt(q_norm_sq));
  auto normalized_pose = msg->pose.pose;
  normalized_pose.orientation = tf2::toMsg(normalized_q);
  tf2::Transform odom_source;
  tf2::fromMsg(normalized_pose, odom_source);
  tf2::Transform odom_base = odom_source;
  tf2::Transform base_from_imu;
  if (source_frame == tf_imu_frame_id_) {
    try {
      // TF lookup returns T_base_imu. Compose T_odom_imu * inverse(T_base_imu)
      // to publish T_odom_base; no second copy of the sensor calibration lives here.
      const auto transform = tf_buffer_->lookupTransform(
        tf_child_frame_id_, tf_imu_frame_id_, tf2::TimePointZero);
      tf2::fromMsg(transform.transform, base_from_imu);
      odom_base = odom_source * base_from_imu.inverse();
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Cannot transform FAST-LIO odometry %s -> %s from static TF yet: %s",
        tf_imu_frame_id_.c_str(), tf_child_frame_id_.c_str(), error.what());
      return;
    }
  }
  tf2::Matrix3x3 gps_rotation;
  gps_rotation.setIdentity();
  if (rebase_gps_odom_) {
    if (source_frame != tf_child_frame_id_ || gps_origin_fault_ || !fcu_origin_valid_ ||
      !fcu_connected_ || steadyNowNs() - fcu_state_ns_ > gps_fcu_timeout_s_ * 1e9)
    {
      return;
    }
    if (gps_odom_started_) {
      if (stamp.nanoseconds() < last_gps_stamp_ns_) {
        faultGpsOrigin("FCU odometry timestamp moved backwards");
        return;
      }
      if (stamp.nanoseconds() == last_gps_stamp_ns_) {return;}
      const auto raw = odom_source.getOrigin();
      const double dt = (stamp.nanoseconds() - last_gps_stamp_ns_) / 1e9;
      // Allow bounded physical motion while matching an origin transition;
      // never let a candidate introduce a discontinuity above the jump limit.
      const double max_motion = std::min(gps_odom_jump_m_, 0.25 + 2.0 * dt);
      const EnuPoint raw_point{raw.x(), raw.y(), raw.z()};
      const bool continuous_change = pending_fcu_origin_valid_ && confirms_origin_change(
        gps_rebase_, pending_gps_rebase_,
        {last_gps_position_.x(), last_gps_position_.y(), last_gps_position_.z()},
        raw_point, max_motion);
      // A small reset can precede its origin report and have been accepted
      // already. Require distinct, recent global fixes with known horizontal
      // covariance and a clear preference for the candidate before correcting
      // such an existing offset. Never use GPS to excuse an unrelated jump.
      if (pending_fcu_origin_valid_ && !continuous_change && gps_jump_since_ns_ == 0 &&
        (raw - last_gps_position_).length() <= gps_odom_jump_m_ && gps_global_fix_)
      {
        const auto & fix = *gps_global_fix_;
        const auto fix_ns = rclcpp::Time(fix.header.stamp, get_clock()->get_clock_type()).nanoseconds();
        const GpsReference global{fix.latitude, fix.longitude, origin_alt_};
        const double variance = std::max(fix.position_covariance[0], fix.position_covariance[4]);
        const bool valid_fix = fix_ns > 0 && std::abs(fix_ns - stamp.nanoseconds()) <= 300000000LL &&
          fix.status.status >= 0 && fix.position_covariance_type != 0 &&
          std::isfinite(variance) && fix.position_covariance[0] > 0.0 &&
          fix.position_covariance[4] > 0.0 && global.valid();
        if (!valid_fix) {
          gps_candidate_fix_count_ = 0;
          gps_candidate_last_fix_ns_ = 0;
        } else if (fix_ns > gps_candidate_last_fix_ns_ + 200000000LL) {
          if (gps_candidate_last_fix_ns_ != 0 &&
            fix_ns - gps_candidate_last_fix_ns_ > 1000000000LL)
          {
            gps_candidate_fix_count_ = 0;
          }
          gps_candidate_last_fix_ns_ = fix_ns;
          const auto projected = project_gps(global, {origin_lat_, origin_lon_, origin_alt_});
          if (gps_supports_origin_change(
              gps_rebase_, pending_gps_rebase_, raw_point, projected, std::sqrt(variance)))
          {
            ++gps_candidate_fix_count_;
          } else {
            gps_candidate_fix_count_ = 0;
          }
        }
      }
      const bool gps_confirmed = pending_fcu_origin_valid_ && gps_candidate_fix_count_ >= 3;
      if (continuous_change || gps_confirmed) {
        fcu_origin_ = pending_fcu_origin_;
        gps_rebase_ = pending_gps_rebase_;
        pending_fcu_origin_valid_ = false;
        gps_candidate_fix_count_ = 0;
        gps_candidate_last_fix_ns_ = 0;
        gps_jump_since_ns_ = 0;
        const auto & offset = gps_rebase_.translation;
        RCLCPP_INFO(get_logger(),
          "GPS origin alignment updated (%s): FCU [%.8f %.8f %.3f]; "
          "offset [%.3f %.3f %.3f], yaw %.6f",
          continuous_change ? "matching odometry reset" : "corroborated global fix",
          fcu_origin_.latitude, fcu_origin_.longitude, fcu_origin_.altitude,
          offset.east, offset.north, offset.up, gps_rebase_.yaw);
        if (!continuous_change) {
          // An already published offset is being corrected. Revoke readiness
          // and skip this sample; the next fresh odom resumes at the new pose.
          publishGpsOriginReady(false);
          return;
        }
      } else if (gps_jump_since_ns_ != 0 ||
        (raw - last_gps_position_).length() > gps_odom_jump_m_)
      {
        // The local position may reset before the 1 Hz origin readback.
        // Do not publish a wrong pose or release navigation while waiting.
        if (gps_jump_since_ns_ == 0) {
          gps_jump_since_ns_ = steadyNowNs();
          publishGpsOriginReady(false);
          RCLCPP_WARN(get_logger(), "FCU odometry jumped; waiting for matching EKF origin");
        }
        if (steadyNowNs() - gps_jump_since_ns_ >= kOriginTransitionWaitNs) {
          faultGpsOrigin("FCU odometry position jumped without matching origin");
        }
        return;
      }
    }
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, gps_rebase_.yaw);
    gps_rotation.setRotation(q);
    const auto & t = gps_rebase_.translation;
    const tf2::Transform navigation_from_fcu(q, tf2::Vector3(t.east, t.north, t.up));
    odom_base = navigation_from_fcu * odom_source;
    last_gps_stamp_ns_ = stamp.nanoseconds();
    last_gps_position_ = odom_source.getOrigin();
    gps_odom_started_ = true;
  }
  if (base_odom_pub_) {
    nav_msgs::msg::Odometry base_odom = *msg;
    base_odom.header.frame_id = tf_frame_id_;
    base_odom.child_frame_id = tf_child_frame_id_;
    base_odom.pose.pose.orientation = normalized_pose.orientation;
    const auto base_position = odom_base.getOrigin();
    const auto base_orientation = odom_base.getRotation();
    base_odom.pose.pose.position.x = base_position.x();
    base_odom.pose.pose.position.y = base_position.y();
    base_odom.pose.pose.position.z = base_position.z();
    base_odom.pose.pose.orientation.x = base_orientation.x();
    base_odom.pose.pose.orientation.y = base_orientation.y();
    base_odom.pose.pose.orientation.z = base_orientation.z();
    base_odom.pose.pose.orientation.w = base_orientation.w();
    if (source_frame == tf_imu_frame_id_) {
      // Pose covariance is expressed in odom axes. Changing the body origin
      // adds the orientation/lever-arm Jacobian; twist is rotated to base axes
      // and shifted from the IMU origin to the base origin.
      const tf2::Vector3 imu_origin_in_base = base_from_imu.getOrigin();
      const tf2::Vector3 base_origin_in_imu = base_from_imu.inverse().getOrigin();
      const tf2::Vector3 base_origin_in_odom = odom_source.getBasis() * base_origin_in_imu;
      const auto pose_covariance = covariance_transform(
        msg->pose.covariance, pose_jacobian(base_origin_in_odom));
      base_odom.pose.covariance = pose_covariance;

      const auto & rotation_base_imu = base_from_imu.getBasis();
      const tf2::Vector3 omega_imu(
        msg->twist.twist.angular.x, msg->twist.twist.angular.y,
        msg->twist.twist.angular.z);
      const tf2::Vector3 velocity_imu(
        msg->twist.twist.linear.x, msg->twist.twist.linear.y,
        msg->twist.twist.linear.z);
      const tf2::Vector3 omega_base = rotation_base_imu * omega_imu;
      const tf2::Vector3 velocity_base = rotation_base_imu * velocity_imu -
        omega_base.cross(imu_origin_in_base);
      base_odom.twist.twist.linear.x = velocity_base.x();
      base_odom.twist.twist.linear.y = velocity_base.y();
      base_odom.twist.twist.linear.z = velocity_base.z();
      base_odom.twist.twist.angular.x = omega_base.x();
      base_odom.twist.twist.angular.y = omega_base.y();
      base_odom.twist.twist.angular.z = omega_base.z();
      base_odom.twist.covariance = covariance_transform(
        msg->twist.covariance, twist_jacobian(rotation_base_imu, imu_origin_in_base));
    } else {
      // GPS/MAVROS odometry is already in base_link. Preserve its frame
      // semantics, but represent unavailable/default covariance as unknown.
      if (rebase_gps_odom_) {
        // Rotate both position and fixed-axis angle covariance into navigation ENU.
        const auto rotation = rotation_matrix(gps_rotation);
        std::array<double, 36> jacobian{};
        for (int row = 0; row < 3; ++row) {
          for (int col = 0; col < 3; ++col) {
            jacobian[row * 6 + col] = rotation[row * 3 + col];
            jacobian[(row + 3) * 6 + col + 3] = rotation[row * 3 + col];
          }
        }
        base_odom.pose.covariance = covariance_transform(msg->pose.covariance, jacobian);
      } else {
        base_odom.pose.covariance = symmetric_or_unknown_covariance(msg->pose.covariance);
      }
      base_odom.twist.covariance = symmetric_or_unknown_covariance(msg->twist.covariance);
    }
    base_odom_pub_->publish(base_odom);
  }
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = msg->header.stamp;
  t.header.frame_id = tf_frame_id_;
  t.child_frame_id = tf_child_frame_id_;
  t.transform = tf2::toMsg(odom_base);
  tf_broadcaster_->sendTransform(t);
  const uint64_t previous = odom_count_.fetch_add(1, std::memory_order_relaxed);
  last_odom_ns_.store(steadyNowNs(), std::memory_order_relaxed);
  if (rebase_gps_odom_ && !gps_origin_ready_) {publishGpsOriginReady(true);}
  if (previous == 0) {
    RCLCPP_INFO(get_logger(), "Valid odometry is broadcasting %s -> %s",
      tf_frame_id_.c_str(), tf_child_frame_id_.c_str());
  }
}

void InputBridgeNode::publishGpsOriginReady(bool ready)
{
  gps_origin_ready_ = ready;
  std_msgs::msg::Bool msg;
  msg.data = ready;
  gps_origin_ready_pub_->publish(msg);
}

void InputBridgeNode::faultGpsOrigin(const char * reason)
{
  if (!gps_origin_fault_) {
    gps_origin_fault_ = true;
    publishGpsOriginReady(false);
    RCLCPP_ERROR(get_logger(), "GPS navigation origin invalidated: %s; restart navigation", reason);
  }
}

void InputBridgeNode::onFcuState(const mavros_msgs::msg::State::SharedPtr msg)
{
  const auto received_at = steadyNowNs();
  if (fcu_state_ns_ != 0 && received_at - fcu_state_ns_ > gps_fcu_timeout_s_ * 1e9) {
    if (gps_odom_started_) {faultGpsOrigin("FCU state heartbeat gap");}
    else {fcu_origin_valid_ = false;}
  }
  fcu_connected_ = msg->connected;
  fcu_state_ns_ = received_at;
  if (!fcu_connected_) {
    if (gps_odom_started_) {faultGpsOrigin("FCU disconnected");}
    else {fcu_origin_valid_ = false;}
  }
}

void InputBridgeNode::onFcuOrigin(const geographic_msgs::msg::GeoPointStamped::SharedPtr msg)
{
  const GpsReference received{msg->position.latitude, msg->position.longitude, msg->position.altitude};
  if (!received.valid() || !fcu_connected_ || gps_origin_fault_ || fcu_origin_set_ns_ == 0 ||
    steadyNowNs() - fcu_state_ns_ > gps_fcu_timeout_s_ * 1e9) {return;}
  // Origin reports are static geodetic data; timestamps are not a proof
  // of a local-position reset. Stage new references and confirm with odom.
  const GpsReference reference{origin_lat_, origin_lon_, origin_alt_};
  if (fcu_origin_valid_) {
    const auto changed = [](const GpsReference & a, const GpsReference & b) {
        return std::abs(a.latitude - b.latitude) > 1e-7 ||
               std::abs(a.longitude - b.longitude) > 1e-7 ||
               std::abs(a.altitude - b.altitude) > 0.05;
      };
    if (!changed(received, fcu_origin_)) {
      pending_fcu_origin_valid_ = false;
      gps_candidate_fix_count_ = 0;
      gps_candidate_last_fix_ns_ = 0;
      return;
    }
    if (!gps_odom_started_) {
      // No pose is published yet: use the newest actual readback.
      gps_rebase_ = GpsRebase::between(received, reference);
      fcu_origin_ = received;
      pending_fcu_origin_valid_ = false;
      return;
    }
    if (!pending_fcu_origin_valid_ || changed(received, pending_fcu_origin_)) {
      pending_fcu_origin_ = received;
      pending_gps_rebase_ = GpsRebase::between(received, reference);
      pending_fcu_origin_valid_ = true;
      gps_candidate_fix_count_ = 0;
      gps_candidate_last_fix_ns_ = 0;
      RCLCPP_WARN(get_logger(),
        "FCU EKF origin changed: initial [%.8f %.8f %.3f], received [%.8f %.8f %.3f]; "
        "waiting for matching odometry without fault latch",
        fcu_origin_.latitude, fcu_origin_.longitude, fcu_origin_.altitude,
        received.latitude, received.longitude, received.altitude);
    }
    return;
  }
  const auto delta = project_gps(received, reference);
  // MAVLink origin fields are quantized. Allow a small readback tolerance.
  const bool matches = std::hypot(delta.east, delta.north) <= 0.05 &&
    std::abs(delta.up) <= 0.05;
  // Some FCUs refuse to replace an established EKF origin. Allow a complete
  // origin readback window for the write to take effect; then use the actual
  // reported origin rather than falsely assuming the write succeeded.
  if (!matches && steadyNowNs() - fcu_origin_set_ns_ < kOriginWriteWaitNs) {return;}
  if (matches) {
    RCLCPP_INFO(get_logger(), "FCU EKF origin matches requested YAML reference");
  } else {
    RCLCPP_WARN(get_logger(),
      "FCU EKF origin write not confirmed; aligning actual readback (offset ENU [%.3f %.3f %.3f] m)",
      delta.east, delta.north, delta.up);
  }
  try {
    gps_rebase_ = GpsRebase::between(received, reference);
    fcu_origin_ = received;
    fcu_origin_valid_ = true;
    RCLCPP_INFO(get_logger(),
      "GPS origin alignment: FCU [%.8f %.8f %.3f] -> navigation [%.8f %.8f %.3f]; offset [%.3f %.3f %.3f], yaw %.6f",
      received.latitude, received.longitude, received.altitude, origin_lat_, origin_lon_, origin_alt_,
      gps_rebase_.translation.east, gps_rebase_.translation.north, gps_rebase_.translation.up,
      gps_rebase_.yaw);
  } catch (const std::exception & error) {
    faultGpsOrigin(error.what());
  }
}

void InputBridgeNode::checkGpsOrigin()
{
  if (!fcu_connected_ || steadyNowNs() - fcu_state_ns_ > gps_fcu_timeout_s_ * 1e9) {
    if (gps_odom_started_) {faultGpsOrigin("FCU state heartbeat expired");}
    else {fcu_origin_valid_ = false;}
  }
  if (!gps_origin_fault_ && fcu_connected_ &&
    steadyNowNs() - fcu_state_ns_ <= gps_fcu_timeout_s_ * 1e9 &&
    fcu_origin_set_ns_ == 0 && fcu_origin_set_pub_->get_subscription_count() > 0)
  {
    geographic_msgs::msg::GeoPointStamped requested;
    requested.header.stamp = now();
    requested.header.frame_id = goal_output_frame_;
    requested.position.latitude = origin_lat_;
    requested.position.longitude = origin_lon_;
    requested.position.altitude = origin_alt_;
    fcu_origin_set_pub_->publish(requested);
    fcu_origin_set_ns_ = steadyNowNs();
    RCLCPP_INFO(get_logger(),
      "Requested FCU EKF origin from YAML [%.8f %.8f %.3f]; waiting for readback",
      origin_lat_, origin_lon_, origin_alt_);
  }
  const bool fresh = gps_odom_started_ &&
    steadyNowNs() - last_odom_ns_.load(std::memory_order_relaxed) <= odom_max_age_s_ * 1e9;
  if (gps_jump_since_ns_ != 0 &&
    steadyNowNs() - gps_jump_since_ns_ >= kOriginTransitionWaitNs)
  {
    faultGpsOrigin("FCU odometry position jumped without matching origin");
  }
  publishGpsOriginReady(!gps_origin_fault_ && fcu_origin_valid_ && fcu_connected_ &&
    gps_jump_since_ns_ == 0 && fresh);
}

void InputBridgeNode::checkOdomHealth()
{
  const int64_t now = steadyNowNs();
  const uint64_t count = odom_count_.load(std::memory_order_relaxed);
  const int64_t last = last_odom_ns_.load(std::memory_order_relaxed);
  const double since_log_s = static_cast<double>(now - last_odom_log_ns_) / 1e9;

  if (count == 0) {
    // Never received anything: distinguish "nobody publishes" from
    // "a publisher exists but the messages never arrive" (QoS or DDS
    // mismatch between the two sides).
    const double waited_s = static_cast<double>(now - start_ns_) / 1e9;
    if (waited_s < kOdomGracePeriodS || since_log_s < kOdomLogPeriodS) {
      return;
    }
    last_odom_log_ns_ = now;

    const std::string primary_topic = odom_sub_->get_topic_name();
    const auto pubs = get_publishers_info_by_topic(primary_topic);
    // The static half of the tree is {map -> odom}; the map frame is the one
    // the goals are published in (launch sets it to {ns}/map).
    const std::string map_frame =
      goal_output_frame_.empty() ? std::string("map") : goal_output_frame_;
    if (pubs.empty()) {
      const std::string fallback_note =
        odom_fallback_sub_ ?
        std::string(" The fallback topic '") + odom_fallback_sub_->get_topic_name() +
        "' is subscribed as well and is empty too." :
        std::string();
      RCLCPP_ERROR(
        get_logger(),
        "NO ODOMETRY on '%s' after %.1f s and no publisher is connected. The "
        "%s -> %s TF is therefore NOT published: the TF tree splits into "
        "{%s -> %s} and {%s -> livox_frame -> imu_link} and nav2's local_costmap reports "
        "\"Could not find a connection between %s and %s ... Tf has two or more "
        "unconnected trees\". Start the odometry source (mavros/PX4 on the "
        "robot, the simulator in HIL) and make sure it publishes '%s'.%s",
        primary_topic.c_str(), waited_s,
        tf_frame_id_.c_str(), tf_child_frame_id_.c_str(),
        map_frame.c_str(), tf_frame_id_.c_str(),
        tf_child_frame_id_.c_str(),
        map_frame.c_str(), tf_child_frame_id_.c_str(),
        primary_topic.c_str(), fallback_note.c_str());
    } else {
      RCLCPP_ERROR(
        get_logger(),
        "A publisher IS connected on '%s' but no message arrived in %.1f s. The "
        "%s -> %s TF is therefore NOT published and nav2's local_costmap will "
        "report \"two or more unconnected trees\". Publisher(s):%s\n"
        "  Likely causes: the two sides run on a different ROS_DOMAIN_ID or a "
        "different RMW implementation (Cyclone DDS vs Fast DDS cannot talk), "
        "or the publisher uses TRANSIENT_LOCAL durability while this node "
        "subscribes VOLATILE.",
        primary_topic.c_str(), waited_s,
        tf_frame_id_.c_str(), tf_child_frame_id_.c_str(),
        describePublishers(this, primary_topic).c_str());
    }
    return;
  }

  // Odometry was flowing and stopped: the TF will expire from the tf2 buffer
  // and the tree splits again.
  const double age_s = static_cast<double>(now - last) / 1e9;
  if (age_s <= odom_timeout_s_ || since_log_s < kOdomLogPeriodS) {
    return;
  }
  last_odom_log_ns_ = now;
  const std::string topic =
    active_odom_source_ == OdomSource::Fallback && odom_fallback_sub_ ?
    odom_fallback_sub_->get_topic_name() : odom_sub_->get_topic_name();
  RCLCPP_ERROR(
    get_logger(),
    "ODOMETRY STOPPED: no message on '%s' for %.1f s. The %s -> %s TF will "
    "expire from the tf2 buffer, the TF tree splits and nav2's local_costmap "
    "will report \"two or more unconnected trees\". Check the odometry source.",
    topic.c_str(), age_s, tf_frame_id_.c_str(), tf_child_frame_id_.c_str());
}

void InputBridgeNode::llaToEnu(
  double lat_deg, double lon_deg, double alt_m,
  double lat0_deg, double lon0_deg, double alt0_m,
  double * east_m, double * north_m, double * up_m) const
{
  const auto point = project_gps({lat_deg, lon_deg, alt_m}, {lat0_deg, lon0_deg, alt0_m});
  *east_m = point.east;
  *north_m = point.north;
  *up_m = point.up;
}

// 发布目标位置（GPS 坐标投影转换到 局部ENU坐标）
void InputBridgeNode::processGoalFix(
  const sensor_msgs::msg::NavSatFix::SharedPtr msg,
  const std::string & source)
{
  if (rebase_gps_odom_ && !gps_origin_ready_) {
    RCLCPP_WARN(get_logger(), "GPS origin not ready; rejecting GPS goal");
    return;
  }
  if (require_goal_fix_ &&
    msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX)
  {
    // Throttle to 500ms (was 3000ms) so manual-pub failures surface in logs
    // within a second rather than after three.
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 500,
      "%s goal has no GPS fix", source.c_str());
    return;
  }

  bool have_origin = false;
  double lat0 = 0.0, lon0 = 0.0, alt0 = 0.0;
  {
    std::lock_guard<std::mutex> lock(origin_mutex_);
    have_origin = origin_valid_;
    lat0 = origin_lat_;
    lon0 = origin_lon_;
    alt0 = origin_alt_;
  }

  if (!have_origin) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "ENU reference invalid: fix reference_latitude, reference_longitude, reference_altitude");
    return;
  }

  double east = 0.0, north = 0.0, up = 0.0;
  llaToEnu(
    msg->latitude, msg->longitude, msg->altitude,
    lat0, lon0, alt0,
    &east, &north, &up);

  geometry_msgs::msg::PoseStamped out;
  out.header.stamp = msg->header.stamp;
  out.header.frame_id = goal_output_frame_;
  const double c = std::cos(map_from_enu_[3]), s = std::sin(map_from_enu_[3]);
  const double map_x = map_from_enu_[0] + c * east - s * north;
  const double map_y = map_from_enu_[1] + s * east + c * north;
  out.pose.position.x = map_x;
  out.pose.position.y = map_y;
  out.pose.position.z = map_from_enu_[2] + up;

  if (goal_yaw_from_bearing_) {
    // Resolve the robot in the SAME frame as the projected goal. Odometry
    // coordinates alone are insufficient when map -> odom is nonidentity.
    geometry_msgs::msg::TransformStamped robot;
    try {
      robot = tf_buffer_->lookupTransform(
        goal_output_frame_, robot_base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(get_logger(), "Cannot determine goal heading; goal rejected: %s", ex.what());
      return;
    }
    const rclcpp::Time pose_stamp(robot.header.stamp, get_clock()->get_clock_type());
    if (pose_stamp.nanoseconds() != 0 &&
      std::abs((now() - pose_stamp).seconds()) > odom_timeout_s_)
    {
      RCLCPP_WARN(get_logger(), "Cannot determine goal heading from stale TF; goal rejected");
      return;
    }
    const double dx = map_x - robot.transform.translation.x;
    const double dy = map_y - robot.transform.translation.y;
    // ROS ENU yaw: zero along +X/east, positive toward +Y/north.
    // A coincident target has no bearing; keep the current heading.
    const double yaw = std::hypot(dx, dy) > 1e-6 ?
      std::atan2(dy, dx) : tf2::getYaw(robot.transform.rotation);
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    out.pose.orientation = tf2::toMsg(q);
  } else {
    out.pose.orientation.w = 1.0;
  }

  goal_pub_->publish(out);

  RCLCPP_INFO(
    get_logger(),
    "[%s] Goal published: E=%.2f m, N=%.2f m, U=%.2f m",
    source.c_str(), east, north, up);
}

void InputBridgeNode::onGoalFix(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
{
  processGoalFix(msg, "manual");
}

// 发送取消导航任务指令
void InputBridgeNode::publishStopGoal()
{
  RCLCPP_WARN(get_logger(), "[yolo] Target detected! Cancelling current FollowPath tasks...");

  // 先通知 straight_planner 停止发送新目标（不依赖 action server）
  if (stop_planner_pub_) {
    std_msgs::msg::Bool stop_msg;
    stop_msg.data = true;
    stop_planner_pub_->publish(stop_msg);
    RCLCPP_INFO(get_logger(), "[yolo] (1) Sent stop signal to straight_planner.");
  }

  // 再尝试取消 FollowPath action
  if (!follow_path_action_client_->action_server_is_ready()) {
    RCLCPP_WARN(get_logger(), "FollowPath action server not ready yet, skipping cancel.");
    return;
  }
  follow_path_action_client_->async_cancel_all_goals();

  RCLCPP_INFO(get_logger(), "[yolo] (2) Sent cancel request to FollowPath action server.");
}

// 处理目标检测信号
void InputBridgeNode::onTargetDetected(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg->data) {
    return;
  }

  publishStopGoal();
}

}  // namespace nav2_input_bridge
