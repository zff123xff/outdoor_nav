/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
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
 *   * Neither the name of Willow Garage, Inc. nor the names of its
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
 * Author: Eitan Marder-Eppstein
 *         David V. Lu!!
 *         Steve Macenski
 *********************************************************************/
#include "nav2_costmap_2d/obstacle_layer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>

#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "nav2_costmap_2d/costmap_math.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"

PLUGINLIB_EXPORT_CLASS(nav2_costmap_2d::ObstacleLayer, nav2_costmap_2d::Layer)

using nav2_costmap_2d::NO_INFORMATION;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::FREE_SPACE;

using nav2_costmap_2d::ObservationBuffer;
using nav2_costmap_2d::Observation;
using rcl_interfaces::msg::ParameterType;

namespace nav2_costmap_2d
{

ObstacleLayer::~ObstacleLayer()
{
  dyn_params_handler_.reset();
  for (auto & notifier : observation_notifiers_) {
    notifier.reset();
  }
}

void ObstacleLayer::onInitialize()
{
  bool track_unknown_space;
  double transform_tolerance;

  // The topics that we'll subscribe to from the parameter server
  std::string topics_string;

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("footprint_clearing_enabled", rclcpp::ParameterValue(true));
  declareParameter("min_obstacle_height", rclcpp::ParameterValue(0.0));
  declareParameter("max_obstacle_height", rclcpp::ParameterValue(2.0));
  declareParameter("combination_method", rclcpp::ParameterValue(1));
  declareParameter("clear_before_update", rclcpp::ParameterValue(false));
  declareParameter("min_points_per_cell", rclcpp::ParameterValue(1));
  declareParameter("point_count_window_s", rclcpp::ParameterValue(0.0));
  declareParameter("temporal_evidence_enabled", rclcpp::ParameterValue(false));
  declareParameter("evidence_window_ray_clear", rclcpp::ParameterValue(false));
  declareParameter("evidence_window_frames", rclcpp::ParameterValue(0));
  declareParameter("evidence_hit_window_s", rclcpp::ParameterValue(0.5));
  declareParameter("evidence_max_scan_age_s", rclcpp::ParameterValue(0.5));
  declareParameter("evidence_clear_height_tolerance", rclcpp::ParameterValue(0.1));
  declareParameter("evidence_clear_max_gap_s", rclcpp::ParameterValue(1.0));
  declareParameter("evidence_clear_frames", rclcpp::ParameterValue(3));
  declareParameter("evidence_self_filter_enabled", rclcpp::ParameterValue(false));
  declareParameter("evidence_self_min_z", rclcpp::ParameterValue(0.0));
  declareParameter("evidence_self_max_z", rclcpp::ParameterValue(0.0));
  declareParameter("self_crop_enabled", rclcpp::ParameterValue(false));
  declareParameter("self_crop_frame", rclcpp::ParameterValue(std::string("livox_frame")));
  declareParameter("self_crop_min_xyz", rclcpp::ParameterValue(
      std::vector<double>{-0.15, -0.075, -0.15}));
  declareParameter("self_crop_max_xyz", rclcpp::ParameterValue(
      std::vector<double>{0.0, 0.075, 0.15}));
  declareParameter("observation_sources", rclcpp::ParameterValue(std::string("")));

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  enabled_ = node->get_parameter(name_ + "." + "enabled").as_bool();
  node->get_parameter(name_ + "." + "footprint_clearing_enabled", footprint_clearing_enabled_);
  node->get_parameter(name_ + "." + "min_obstacle_height", min_obstacle_height_);
  node->get_parameter(name_ + "." + "max_obstacle_height", max_obstacle_height_);
  node->get_parameter(name_ + "." + "combination_method", combination_method_);
  node->get_parameter(name_ + "." + "clear_before_update", clear_before_update_);
  node->get_parameter(name_ + ".min_points_per_cell", min_points_per_cell_);
  node->get_parameter(name_ + ".point_count_window_s", point_count_window_s_);
  node->get_parameter(name_ + ".temporal_evidence_enabled", temporal_evidence_enabled_);
  node->get_parameter(name_ + ".evidence_window_ray_clear", evidence_window_ray_clear_);
  node->get_parameter(name_ + ".evidence_window_frames", evidence_window_frames_);
  if (evidence_window_frames_ < 0 || evidence_window_frames_ > 100 ||
    (evidence_window_frames_ && !temporal_evidence_enabled_))
  {
    throw std::invalid_argument("evidence_window_frames requires temporal evidence and range 0..100");
  }
  node->get_parameter(name_ + ".evidence_hit_window_s", evidence_hit_window_s_);
  node->get_parameter(name_ + ".evidence_max_scan_age_s", evidence_max_scan_age_s_);
  node->get_parameter(name_ + ".evidence_clear_height_tolerance", evidence_clear_height_tolerance_);
  node->get_parameter(name_ + ".evidence_clear_max_gap_s", evidence_clear_max_gap_s_);
  node->get_parameter(name_ + ".evidence_clear_frames", evidence_clear_frames_);
  node->get_parameter(name_ + ".evidence_self_filter_enabled", evidence_self_filter_enabled_);
  node->get_parameter(name_ + ".evidence_self_min_z", evidence_self_min_z_);
  node->get_parameter(name_ + ".evidence_self_max_z", evidence_self_max_z_);
  node->get_parameter(name_ + ".self_crop_enabled", self_crop_enabled_);
  node->get_parameter(name_ + ".self_crop_frame", self_crop_frame_);
  node->get_parameter(name_ + ".self_crop_min_xyz", self_crop_box_.min);
  node->get_parameter(name_ + ".self_crop_max_xyz", self_crop_box_.max);
  if (self_crop_enabled_ &&
    (!temporal_evidence_enabled_ || self_crop_frame_.empty() || self_crop_frame_.front() == '/' ||
    !self_crop_box_.valid()))
  {
    throw std::invalid_argument("self crop requires temporal evidence, a valid TF frame and finite increasing XYZ bounds");
  }
  const auto valid_positive = [](double v) {return std::isfinite(v) && v > 0.0 && v <= 10.0;};
  if (temporal_evidence_enabled_ &&
    (!valid_positive(evidence_hit_window_s_) || !valid_positive(evidence_max_scan_age_s_) ||
    !valid_positive(evidence_clear_height_tolerance_) ||
    !valid_positive(evidence_clear_max_gap_s_) || evidence_clear_frames_ < 1 ||
    evidence_clear_frames_ > 100 || clear_before_update_ || point_count_window_s_ != 0.0 ||
    (evidence_self_filter_enabled_ && (!std::isfinite(evidence_self_min_z_) ||
    !std::isfinite(evidence_self_max_z_) || evidence_self_max_z_ <= evidence_self_min_z_))))
  {
    throw std::invalid_argument("invalid temporal evidence configuration");
  }
  if (!std::isfinite(point_count_window_s_) || point_count_window_s_ < 0.0) {
    throw std::invalid_argument("point_count_window_s must be finite and nonnegative");
  }
  if (min_points_per_cell_ < 1 || min_points_per_cell_ > 1000000) {
    throw std::invalid_argument("min_points_per_cell must be in 1..1000000");
  }
  node->get_parameter("track_unknown_space", track_unknown_space);
  node->get_parameter("transform_tolerance", transform_tolerance);
  node->get_parameter(name_ + "." + "observation_sources", topics_string);

  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &ObstacleLayer::dynamicParametersCallback,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "Subscribed to Topics: %s", topics_string.c_str());

  rolling_window_ = layered_costmap_->isRolling();
  if (temporal_evidence_enabled_) {
    node->get_parameter("robot_base_frame", evidence_base_frame_);
    if (!rolling_window_ || track_unknown_space || evidence_base_frame_.empty()) {
      throw std::invalid_argument("temporal evidence requires rolling free-default local map and robot_base_frame");
    }
  }

  if (track_unknown_space) {
    default_value_ = NO_INFORMATION;
  } else {
    default_value_ = FREE_SPACE;
  }

  ObstacleLayer::matchSize();
  current_ = true;
  was_reset_ = false;

  global_frame_ = layered_costmap_->getGlobalFrameID();

  auto sub_opt = rclcpp::SubscriptionOptions();
  sub_opt.callback_group = callback_group_;

  // now we need to split the topics based on whitespace which we can use a stringstream for
  std::stringstream ss(topics_string);

  std::string source;
  while (ss >> source) {
    // get the parameters for the specific topic
    double observation_keep_time, expected_update_rate, min_obstacle_height, max_obstacle_height;
    std::string topic, sensor_frame, data_type, height_reference_frame;
    double height_reference_ground_z;
    bool inf_is_valid, clearing, marking;

    declareParameter(source + "." + "topic", rclcpp::ParameterValue(source));
    declareParameter(source + "." + "sensor_frame", rclcpp::ParameterValue(std::string("")));
    declareParameter(source + ".height_reference_frame", rclcpp::ParameterValue(std::string("")));
    declareParameter(source + ".height_reference_ground_z", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "observation_persistence", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "expected_update_rate", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "data_type", rclcpp::ParameterValue(std::string("LaserScan")));
    declareParameter(source + "." + "min_obstacle_height", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "max_obstacle_height", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "inf_is_valid", rclcpp::ParameterValue(false));
    declareParameter(source + "." + "marking", rclcpp::ParameterValue(true));
    declareParameter(source + "." + "clearing", rclcpp::ParameterValue(false));
    declareParameter(source + "." + "obstacle_max_range", rclcpp::ParameterValue(2.5));
    declareParameter(source + "." + "obstacle_min_range", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "raytrace_max_range", rclcpp::ParameterValue(3.0));
    declareParameter(source + "." + "raytrace_min_range", rclcpp::ParameterValue(0.0));

    node->get_parameter(name_ + "." + source + "." + "topic", topic);
    node->get_parameter(name_ + "." + source + "." + "sensor_frame", sensor_frame);
    node->get_parameter(name_ + "." + source + ".height_reference_frame", height_reference_frame);
    node->get_parameter(name_ + "." + source + ".height_reference_ground_z", height_reference_ground_z);
    node->get_parameter(
      name_ + "." + source + "." + "observation_persistence",
      observation_keep_time);
    if (point_count_window_s_ > 0.0 && observation_keep_time < point_count_window_s_) {
      RCLCPP_WARN(logger_,
        "Source %s: observation_persistence (%.3fs) is shorter than point_count_window_s "
        "(%.3fs); increase source persistence to retain the complete counting window.",
        source.c_str(), observation_keep_time, point_count_window_s_);
    }
    node->get_parameter(
      name_ + "." + source + "." + "expected_update_rate",
      expected_update_rate);
    node->get_parameter(name_ + "." + source + "." + "data_type", data_type);
    node->get_parameter(name_ + "." + source + "." + "min_obstacle_height", min_obstacle_height);
    node->get_parameter(name_ + "." + source + "." + "max_obstacle_height", max_obstacle_height);
    node->get_parameter(name_ + "." + source + "." + "inf_is_valid", inf_is_valid);
    node->get_parameter(name_ + "." + source + "." + "marking", marking);
    node->get_parameter(name_ + "." + source + "." + "clearing", clearing);

    if (temporal_evidence_enabled_ &&
      (data_type != "PointCloud2" || !marking || !clearing ||
      observation_keep_time != 0.0 || !observation_buffers_.empty()))
    {
      throw std::invalid_argument("temporal evidence requires one PointCloud2 source with marking, clearing and persistence=0");
    }
    if (!(data_type == "PointCloud2" || data_type == "LaserScan")) {
      RCLCPP_FATAL(
        logger_,
        "Only topics that use point cloud2s or laser scans are currently supported");
      throw std::runtime_error(
              "Only topics that use point cloud2s or laser scans are currently supported");
    }

    // get the obstacle range for the sensor
    double obstacle_max_range, obstacle_min_range;
    node->get_parameter(name_ + "." + source + "." + "obstacle_max_range", obstacle_max_range);
    node->get_parameter(name_ + "." + source + "." + "obstacle_min_range", obstacle_min_range);

    // get the raytrace ranges for the sensor
    double raytrace_max_range, raytrace_min_range;
    node->get_parameter(name_ + "." + source + "." + "raytrace_min_range", raytrace_min_range);
    node->get_parameter(name_ + "." + source + "." + "raytrace_max_range", raytrace_max_range);


    RCLCPP_DEBUG(
      logger_,
      "Creating an observation buffer for source %s, topic %s, frame %s",
      source.c_str(), topic.c_str(),
      sensor_frame.c_str());

    // create an observation buffer
    observation_buffers_.push_back(
      std::shared_ptr<ObservationBuffer
      >(
        new ObservationBuffer(
          node, topic, observation_keep_time, expected_update_rate,
          min_obstacle_height,
          max_obstacle_height, obstacle_max_range, obstacle_min_range, raytrace_max_range,
          raytrace_min_range, *tf_,
          global_frame_,
          sensor_frame, tf2::durationFromSec(transform_tolerance),
          height_reference_frame, height_reference_ground_z,
          self_crop_enabled_ ? self_crop_frame_ : std::string(), self_crop_box_,
          temporal_evidence_enabled_)));

    // check if we'll add this buffer to our marking observation buffers
    if (marking) {
      marking_buffers_.push_back(observation_buffers_.back());
    }

    // check if we'll also add this buffer to our clearing observation buffers
    if (clearing) {
      clearing_buffers_.push_back(observation_buffers_.back());
    }

    RCLCPP_DEBUG(
      logger_,
      "Created an observation buffer for source %s, topic %s, global frame: %s, "
      "expected update rate: %.2f, observation persistence: %.2f",
      source.c_str(), topic.c_str(),
      global_frame_.c_str(), expected_update_rate, observation_keep_time);

    rmw_qos_profile_t custom_qos_profile = rmw_qos_profile_sensor_data;
    custom_qos_profile.depth = 50;

    // create a callback for the topic
    if (data_type == "LaserScan") {
      auto sub = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::LaserScan,
          rclcpp_lifecycle::LifecycleNode>>(node, topic, custom_qos_profile, sub_opt);
      sub->unsubscribe();

      auto filter = std::make_shared<tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>>(
        *sub, *tf_, global_frame_, 50,
        node->get_node_logging_interface(),
        node->get_node_clock_interface(),
        tf2::durationFromSec(transform_tolerance));

      if (inf_is_valid) {
        filter->registerCallback(
          std::bind(
            &ObstacleLayer::laserScanValidInfCallback, this, std::placeholders::_1,
            observation_buffers_.back()));

      } else {
        filter->registerCallback(
          std::bind(
            &ObstacleLayer::laserScanCallback, this, std::placeholders::_1,
            observation_buffers_.back()));
      }

      observation_subscribers_.push_back(sub);

      observation_notifiers_.push_back(filter);
      observation_notifiers_.back()->setTolerance(rclcpp::Duration::from_seconds(0.05));

    } else {
      auto sub = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2,
          rclcpp_lifecycle::LifecycleNode>>(node, topic, custom_qos_profile, sub_opt);
      sub->unsubscribe();

      if (inf_is_valid) {
        RCLCPP_WARN(
          logger_,
          "obstacle_layer: inf_is_valid option is not applicable to PointCloud observations.");
      }

      auto filter = std::make_shared<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>>(
        *sub, *tf_, global_frame_, 50,
        node->get_node_logging_interface(),
        node->get_node_clock_interface(),
        tf2::durationFromSec(transform_tolerance));

      filter->registerCallback(
        std::bind(
          &ObstacleLayer::pointCloud2Callback, this, std::placeholders::_1,
          observation_buffers_.back()));

      observation_subscribers_.push_back(sub);
      observation_notifiers_.push_back(filter);
    }

    std::vector<std::string> target_frames{global_frame_};
    if (!sensor_frame.empty()) {
      target_frames.push_back(sensor_frame);
    }
    if (!height_reference_frame.empty() && height_reference_frame != global_frame_) {
      target_frames.push_back(height_reference_frame);
    }
    if (self_crop_enabled_ &&
      std::find(target_frames.begin(), target_frames.end(), self_crop_frame_) == target_frames.end())
    {
      target_frames.push_back(self_crop_frame_);
    }
    observation_notifiers_.back()->setTargetFrames(target_frames);
  }
  if (temporal_evidence_enabled_ && observation_buffers_.size() != 1) {
    throw std::invalid_argument("temporal evidence requires exactly one observation source");
  }
  if (temporal_evidence_enabled_) {
    observation_freshness_.configure(static_cast<int64_t>(evidence_max_scan_age_s_ * 1e9));
    current_ = false;
  }
}

rcl_interfaces::msg::SetParametersResult
ObstacleLayer::dynamicParametersCallback(
  std::vector<rclcpp::Parameter> parameters)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  rcl_interfaces::msg::SetParametersResult result;

  // Validate the entire request before mutating any layer settings.
  for (const auto & parameter : parameters) {
    const auto param = parameter.get_name();
    if (param == name_ + ".temporal_evidence_enabled" ||
      param.rfind(name_ + ".evidence_", 0) == 0 ||
      param.rfind(name_ + ".self_crop_", 0) == 0 ||
      (temporal_evidence_enabled_ &&
      (param == name_ + ".point_count_window_s" || param == name_ + ".clear_before_update")))
    {
      result.successful = false;
      result.reason = "temporal evidence mode/settings require lifecycle reconfiguration";
      return result;
    }
    if (parameter.get_name() == name_ + ".point_count_window_s" &&
      (parameter.get_type() != ParameterType::PARAMETER_DOUBLE ||
      !std::isfinite(parameter.as_double()) || parameter.as_double() < 0.0))
    {
      result.successful = false;
      result.reason = "point_count_window_s must be a finite nonnegative double";
      return result;
    }
    if (parameter.get_name() == name_ + ".min_points_per_cell" &&
      (parameter.get_type() != ParameterType::PARAMETER_INTEGER ||
      parameter.as_int() < 1 || parameter.as_int() > 1000000))
    {
      result.successful = false;
      result.reason = "min_points_per_cell must be an integer in 1..1000000";
      return result;
    }
  }

  for (auto parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();

    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (param_name == name_ + ".point_count_window_s") {
        point_count_window_s_ = parameter.as_double();
      } else if (param_name == name_ + "." + "min_obstacle_height") {
        min_obstacle_height_ = parameter.as_double();
      } else if (param_name == name_ + "." + "max_obstacle_height") {
        max_obstacle_height_ = parameter.as_double();
      }
    } else if (param_type == ParameterType::PARAMETER_BOOL) {
      if (param_name == name_ + "." + "enabled" && enabled_ != parameter.as_bool()) {
        if (parameter.as_bool()) {
          current_ = false;
          pending_evidence_current_ = false;
          observation_freshness_.invalidate();
        }
        enabled_ = parameter.as_bool();
      } else if (param_name == name_ + "." + "footprint_clearing_enabled") {
        footprint_clearing_enabled_ = parameter.as_bool();
      } else if (param_name == name_ + "." + "clear_before_update") {
        clear_before_update_ = parameter.as_bool();
      }
    } else if (param_type == ParameterType::PARAMETER_INTEGER) {
      if (param_name == name_ + ".min_points_per_cell") {
        min_points_per_cell_ = parameter.as_int();
      } else if (param_name == name_ + "." + "combination_method") {
        combination_method_ = parameter.as_int();
      }
    }
  }

  result.successful = true;
  return result;
}

void
ObstacleLayer::laserScanCallback(
  sensor_msgs::msg::LaserScan::ConstSharedPtr message,
  const std::shared_ptr<nav2_costmap_2d::ObservationBuffer> & buffer)
{
  RCLCPP_INFO(
    rclcpp::get_logger("laser_debug"),
    "LaserScan stamp: %.9f",
    rclcpp::Time(message->header.stamp).seconds()
  );

  // 打印 LaserScan 时间戳
  RCLCPP_INFO(
    rclcpp::get_logger("laser_debug"),
    "LaserScan stamp: %.9f",
    rclcpp::Time(message->header.stamp).seconds()
  );

  try {
      // 取得最新能拿到的 base_link -> livox_frame 的 TF
      geometry_msgs::msg::TransformStamped tf_msg =
          tf_->lookupTransform("map", "livox_frame_flat", tf2::TimePointZero);

      rclcpp::Time latest(tf_msg.header.stamp);

      // TF 缓存长度（默认 10 秒）
      rclcpp::Duration cache_len = tf_->getCacheLength();

      rclcpp::Time earliest = latest - cache_len;

      RCLCPP_INFO(
          rclcpp::get_logger("laser_debug"),
          "TF latest: %.9f, TF earliest: %.9f",
          latest.seconds(),
          earliest.seconds()
      );

  } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(
          rclcpp::get_logger("laser_debug"),
          "TF query failed: %s", ex.what());
  }


  // project the laser into a point cloud
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = message->header;

  // project the scan into a point cloud
  try {
    projector_.transformLaserScanToPointCloud(message->header.frame_id, *message, cloud, *tf_);
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      logger_,
      "High fidelity enabled, but TF returned a transform exception to frame %s: %s",
      global_frame_.c_str(),
      ex.what());
    projector_.projectLaser(*message, cloud);
  } catch (std::runtime_error & ex) {
    RCLCPP_WARN(
      logger_,
      "transformLaserScanToPointCloud error, it seems the message from laser is malformed."
      " Ignore this message. what(): %s",
      ex.what());
    return;
  }

  // buffer the point cloud
  buffer->lock();
  buffer->bufferCloud(cloud);
  buffer->unlock();
}

void
ObstacleLayer::laserScanValidInfCallback(
  sensor_msgs::msg::LaserScan::ConstSharedPtr raw_message,
  const std::shared_ptr<nav2_costmap_2d::ObservationBuffer> & buffer)
{
  RCLCPP_INFO(
    rclcpp::get_logger("laser_debug"),
    "LaserScan stamp: %.9f",
    rclcpp::Time(raw_message->header.stamp).seconds()
  );

  // 打印 LaserScan 时间戳
  RCLCPP_INFO(
    rclcpp::get_logger("laser_debug"),
    "LaserScan stamp: %.9f",
    rclcpp::Time(raw_message->header.stamp).seconds()
  );

  try {
      // 取得最新能拿到的 base_link -> livox_frame 的 TF
      geometry_msgs::msg::TransformStamped tf_msg =
          tf_->lookupTransform("map", "livox_frame_flat", tf2::TimePointZero);

      rclcpp::Time latest(tf_msg.header.stamp);

      // TF 缓存长度（默认 10 秒）
      rclcpp::Duration cache_len = tf_->getCacheLength();

      rclcpp::Time earliest = latest - cache_len;

      RCLCPP_INFO(
          rclcpp::get_logger("laser_debug"),
          "TF latest: %.9f, TF earliest: %.9f",
          latest.seconds(),
          earliest.seconds()
      );

  } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(
          rclcpp::get_logger("laser_debug"),
          "TF query failed: %s", ex.what());
  }


  // Filter positive infinities ("Inf"s) to max_range.
  float epsilon = 0.0001;  // a tenth of a millimeter
  sensor_msgs::msg::LaserScan message = *raw_message;
  for (size_t i = 0; i < message.ranges.size(); i++) {
    float range = message.ranges[i];
    if (!std::isfinite(range) && range > 0) {
      message.ranges[i] = message.range_max - epsilon;
    }
  }

  // project the laser into a point cloud
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = message.header;

  // project the scan into a point cloud
  try {
    projector_.transformLaserScanToPointCloud(message.header.frame_id, message, cloud, *tf_);
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      logger_,
      "High fidelity enabled, but TF returned a transform exception to frame %s: %s",
      global_frame_.c_str(), ex.what());
    projector_.projectLaser(message, cloud);
  } catch (std::runtime_error & ex) {
    RCLCPP_WARN(
      logger_,
      "transformLaserScanToPointCloud error, it seems the message from laser is malformed."
      " Ignore this message. what(): %s",
      ex.what());
    return;
  }

  // buffer the point cloud
  buffer->lock();
  buffer->bufferCloud(cloud);
  buffer->unlock();
}

void
ObstacleLayer::pointCloud2Callback(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr message,
  const std::shared_ptr<ObservationBuffer> & buffer)
{
  // buffer the point cloud
  buffer->lock();
  buffer->bufferCloud(*message);
  buffer->unlock();
}

bool ObstacleLayer::copyCurrentObstacleSnapshot(CurrentObstacleSnapshot &out)
{
  // Caller may hold the master grid mutex: same master -> layer order
  // used by LayeredCostmap::updateMap. No estimator or buffer locks here.
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (!temporal_evidence_enabled_ || !enabled_ || !evidence_ready_ ||
    pending_evidence_current_ || !isCurrent() ||
    current_obstacle_snapshot_.stamp_ns != last_evidence_stamp_ ||
    current_obstacle_snapshot_.stamp_ns <= 0)
  {
    return false;
  }
  out = current_obstacle_snapshot_;
  return true;
}

void ObstacleLayer::matchSize()
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  CostmapLayer::matchSize();
  if (temporal_evidence_enabled_) {
    evidence_cells_.clear();
    scan_window_.clear();
    current_obstacle_snapshot_ = CurrentObstacleSnapshot{};
    evidence_ready_ = false;
    pending_evidence_current_ = false;
    current_ = false;
    observation_freshness_.invalidate();
  }
}

void ObstacleLayer::updateOrigin(double new_origin_x, double new_origin_y)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  const double old_x = origin_x_, old_y = origin_y_;
  Costmap2D::updateOrigin(new_origin_x, new_origin_y);
  if (temporal_evidence_enabled_ && resolution_ > 0.0) {
    temporal_evidence::shift(evidence_cells_, static_cast<int>(size_x_),
      static_cast<int>(size_y_), static_cast<int>(std::llround((origin_x_ - old_x) / resolution_)),
      static_cast<int>(std::llround((origin_y_ - old_y) / resolution_)));
  }
}

void ObstacleLayer::clearArea(int start_x, int start_y, int end_x, int end_y, bool invert)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  CostmapLayer::clearArea(start_x, start_y, end_x, end_y, invert);
  if (!temporal_evidence_enabled_) {return;}
  for (auto it = evidence_cells_.begin(); it != evidence_cells_.end();) {
    const int x = static_cast<int>(it->first % size_x_);
    const int y = static_cast<int>(it->first / size_x_);
    const bool inside = x > start_x && x < end_x && y > start_y && y < end_y;
    if (inside != invert) {it = evidence_cells_.erase(it);} else {++it;}
  }
  current_obstacle_snapshot_ = CurrentObstacleSnapshot{};
  evidence_ready_ = false;
  pending_evidence_current_ = false;
  current_ = false;
  observation_freshness_.invalidate();
}

void ObstacleLayer::updateTemporalEvidence(
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  const auto started = std::chrono::steady_clock::now();
  pending_evidence_current_ = false;
  // Keep the previous committed scan until its original timestamp expires.
  const auto invalidate = [this]() {
      current_ = false;
      observation_freshness_.invalidate();
    };
  // One snapshot of the newest buffered scan, shared by marking and clearing.
  // A costmap tick without a new sensor timestamp never counts another hit/miss.
  std::vector<Observation> observations;
  auto & buffer = observation_buffers_.front();
  buffer->lock();
  buffer->getObservations(observations);
  const bool buffer_current = buffer->isCurrent();
  const size_t cropped = buffer->lastSelfCropped();
  const auto clearing_cloud = buffer->latestClearingCloud();
  buffer->unlock();
  const int64_t now = clock_->now().nanoseconds();
  const auto ns = [](double seconds) {return static_cast<int64_t>(seconds * 1e9);};
  if (!buffer_current || observations.empty()) {
    invalidate();
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "[TEMPORAL_OBSTACLE_NOT_CURRENT] reason=observation_missing_or_buffer_stale");
    return;
  }
  const auto & obs = observations.front();
  const auto & cloud = *obs.cloud_;
  const rclcpp::Time stamp(cloud.header.stamp, clock_->get_clock_type());
  const int64_t key = stamp.nanoseconds();
  if (!temporal_evidence::fresh(key, now, ns(evidence_max_scan_age_s_)) ||
    key < last_evidence_stamp_ || cloud.header.frame_id != global_frame_ ||
    !clearing_cloud || clearing_cloud->header.stamp != cloud.header.stamp ||
    clearing_cloud->header.frame_id != global_frame_ ||
    !std::isfinite(obs.origin_.x) || !std::isfinite(obs.origin_.y) ||
    !std::isfinite(obs.origin_.z))
  {
    invalidate();
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "[TEMPORAL_OBSTACLE_NOT_CURRENT] reason=invalid_or_stale_scan age_s=%.3f stamp_ns=%lld last_ns=%lld",
      static_cast<double>((static_cast<long double>(now) - key) * 1e-9L),
      static_cast<long long>(key), static_cast<long long>(last_evidence_stamp_));
    return;
  }
  if (key == last_evidence_stamp_) {
    pending_evidence_current_ = evidence_ready_;
    if (!evidence_ready_) {invalidate();}
    return;
  }
  unsigned int sx, sy;
  if (!worldToMap(obs.origin_.x, obs.origin_.y, sx, sy)) {
    invalidate();
    return;
  }

  // A physical self mask is optional and requires measured vertical bounds.
  // XY footprint alone is NOT sufficient: a high obstacle over the robot
  // must not be mistaken for a reflection. Default is to preserve all
  // returns surviving the existing source height/range filters.
  std::vector<geometry_msgs::msg::Point> body;
  tf2::Quaternion odom_to_body(0.0, 0.0, 0.0, 1.0);
  tf2::Vector3 body_origin(0.0, 0.0, 0.0);
  if (evidence_self_filter_enabled_) {
    try {
      const auto tf = tf_->lookupTransform(global_frame_, evidence_base_frame_,
        stamp, rclcpp::Duration::from_seconds(0.0));
      const auto & q = tf.transform.rotation;
      const auto & p = tf.transform.translation;
      tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
      auto physical = getFootprint();
      double padding = 0.0;
      auto node = node_.lock();
      if (!node || !node->get_parameter("footprint_padding", padding) ||
        !std::isfinite(padding) || padding < 0.0 || physical.size() < 3 ||
        !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(rotation.length2()) || rotation.length2() < 1e-12)
      {invalidate(); return;}
      padFootprint(physical, -padding);
      body = std::move(physical);
      rotation.normalize();
      odom_to_body = rotation.inverse();
      body_origin = tf2::Vector3(p.x, p.y, p.z);
    } catch (const tf2::TransformException &) {
      invalidate();
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
        "[TEMPORAL_OBSTACLE_NOT_CURRENT] reason=self_mask_tf_unavailable");
      return;
    }
  }
  const auto self_return = [&](double x, double y, double z) {
      if (body.size() < 3) {return false;}
      const auto local = tf2::quatRotate(odom_to_body, tf2::Vector3(x, y, z) - body_origin);
      if (local.z() < evidence_self_min_z_ || local.z() > evidence_self_max_z_) {return false;}
      bool inside = false;
      for (size_t i = 0, j = body.size() - 1; i < body.size(); j = i++) {
        const auto & a = body[j];
        const auto & b = body[i];
        if ((a.y > local.y()) != (b.y > local.y()) &&
          local.x() < a.x + (local.y() - a.y) * (b.x - a.x) / (b.y - a.y))
        {inside = !inside;}
      }
      return inside;
    };

  // Sensor-fixed self crop has already run before the height filter in
  // ObservationBuffer. Do not transform/crop the same scan again here.
  struct Point {double x, y, z;};
  using Hit = temporal_evidence::WindowHit;
  std::vector<Point> rays;
  std::unordered_map<unsigned int, Hit> hits;
  // Clearing uses the full sensor-fixed self-cropped scan, NOT the height
  // filtered marking cloud. In particular ground returns can be endpoints.
  const auto & ray_cloud = *clearing_cloud;
  if ((!evidence_window_frames_ || evidence_window_ray_clear_) &&
    ray_cloud.width != 0 && ray_cloud.height != 0 && !ray_cloud.data.empty()) {
    rays.reserve(static_cast<size_t>(ray_cloud.width) * ray_cloud.height);
    sensor_msgs::PointCloud2ConstIterator<float> x(ray_cloud, "x"),
      y(ray_cloud, "y"), z(ray_cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      const double px = *x, py = *y, pz = *z;
      if (std::isfinite(px) && std::isfinite(py) && std::isfinite(pz) &&
        !self_return(px, py, pz))
      {rays.push_back({px, py, pz});}
    }
  }
  if (cloud.width != 0 && cloud.height != 0 && !cloud.data.empty()) {
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      const double px = *x, py = *y, pz = *z;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz) ||
        self_return(px, py, pz))
      {continue;}
      if (pz < min_obstacle_height_ || pz > max_obstacle_height_) {continue;}
      const double range = std::hypot(std::hypot(px - obs.origin_.x, py - obs.origin_.y),
        pz - obs.origin_.z);
      unsigned int mx, my;
      if (range < obs.obstacle_min_range_ || range >= obs.obstacle_max_range_ ||
        !worldToMap(px, py, mx, my))
      {continue;}
      auto & hit = hits[getIndex(mx, my)];
      if (evidence_window_frames_ && evidence_window_ray_clear_) {
        hit.add(temporal_evidence::heightBand(pz), min_points_per_cell_);
      } else if (!evidence_window_frames_) {
        temporal_evidence::addHeightBand(hit.bins, temporal_evidence::heightBand(pz));
      }
      if (hit.count < min_points_per_cell_) {++hit.count;}
    }
  }

  const auto touch_cell = [&](unsigned int index) {
      double wx, wy;
      mapToWorld(index % size_x_, index / size_x_, wx, wy);
      touch(wx, wy, min_x, min_y, max_x, max_y);
    };
  const auto hit_window = ns(evidence_hit_window_s_);
  size_t cleared = 0, occupied_bands = 0;
  const auto trace_rays = [&]() {
    // Dense pointer lookup is temporary and bounded by the rolling map. No
    // repeated hash lookup per ray cell, no retained historical clouds.
    if (!evidence_cells_.empty()) {
      std::vector<temporal_evidence::Cell *> lookup(
        static_cast<size_t>(size_x_) * size_y_, nullptr);
      for (auto & entry : evidence_cells_) {
        if (entry.second.occupied || entry.second.last_hit != key) {
          lookup[entry.first] = &entry.second;
        }
      }
      const double ox = obs.origin_.x, oy = obs.origin_.y, oz = obs.origin_.z;
      const double right = std::nextafter(origin_x_ + size_x_ * resolution_, origin_x_);
      const double top = std::nextafter(origin_y_ + size_y_ * resolution_, origin_y_);
      const double margin = std::sqrt(2.0) * resolution_;
      for (const auto & p : rays) {
        const double dx = p.x - ox, dy = p.y - oy, dz = p.z - oz;
        const double length = std::hypot(dx, dy);
        if (length <= margin || obs.raytrace_max_range_ <= 0.0) {continue;}
        const double ux = dx / length, uy = dy / length;
        // Shorten the ray before the physical return, even if it failed
        // marking thresholds; never clear an endpoint or its adjacent cell.
        double end = std::min(length - margin, obs.raytrace_max_range_);
        if (ux > 0.0) {end = std::min(end, (right - ox) / ux);}
        else if (ux < 0.0) {end = std::min(end, (origin_x_ - ox) / ux);}
        if (uy > 0.0) {end = std::min(end, (top - oy) / uy);}
        else if (uy < 0.0) {end = std::min(end, (origin_y_ - oy) / uy);}
        if (end <= obs.raytrace_min_range_) {continue;}
        temporal_evidence::traceXY(ox - origin_x_, oy - origin_y_, ux, uy, end,
          resolution_, size_x_, size_y_,
          [&](unsigned int index, double entry, double exit) {
            auto * c = lookup[index];
            if (!c || c->allFreeThisFrame()) {return;}
            entry = std::max(entry, obs.raytrace_min_range_);
            if (exit - entry <= 1e-9) {return;}
            c->freeSegment(oz + dz * entry / length, oz + dz * exit / length,
              evidence_clear_height_tolerance_);
          });
      }
    }
  };
  if (evidence_window_frames_ > 0) {
    scan_window_.update(evidence_cells_, hits, key, evidence_window_frames_, hit_window,
      min_points_per_cell_, [&](unsigned int index, bool occupied) {
        costmap_[index] = occupied ? LETHAL_OBSTACLE : FREE_SPACE;
        touch_cell(index);  // Include expired cells in the master reset bounds.
        if (!occupied) {++cleared;}
      }, evidence_window_ray_clear_ ? evidence_clear_frames_ : 0,
      ns(evidence_clear_max_gap_s_), trace_rays);
    for (const auto & entry : evidence_cells_) {
      if (entry.second.occupied) {occupied_bands += entry.second.bands.size();}
    }
  } else {
    for (auto it = evidence_cells_.begin(); it != evidence_cells_.end();) {
      auto & c = it->second;
      c.resetFrame();
      if (!c.occupied) {
        c.expire(key, hit_window);
        if (c.pending.empty()) {it = evidence_cells_.erase(it); continue;}
      }
      ++it;
    }
    // A valid hit vetoes clearing in the corresponding occupied Z band.
    for (const auto & entry : hits) {
      auto & c = evidence_cells_[entry.first];
      c.hit(key, entry.second.count, entry.second.bins, min_points_per_cell_, hit_window);
      if (c.occupied && costmap_[entry.first] != LETHAL_OBSTACLE) {
        costmap_[entry.first] = LETHAL_OBSTACLE;
        touch_cell(entry.first);
      }
    }

    trace_rays();
    for (auto it = evidence_cells_.begin(); it != evidence_cells_.end();) {
      auto & c = it->second;
      double wx, wy;
      mapToWorld(it->first % size_x_, it->first / size_x_, wx, wy);
      const double range = std::hypot(wx - obs.origin_.x, wy - obs.origin_.y);
      const auto gap = ns(temporal_evidence::clearGap(range, evidence_clear_max_gap_s_));
      if (c.applyFree(key, evidence_clear_frames_, gap)) {
        if (c.occupied) {
          costmap_[it->first] = FREE_SPACE;
          touch_cell(it->first);
          ++cleared;
        }
        it = evidence_cells_.erase(it);
      } else {
        if (c.occupied) {occupied_bands += c.bands.size();}
        ++it;
      }
    }
  }
  // Export only cells hit by THIS acquisition, never iterate retained
  // history to populate the optimizer. Keep confirmed lethal evidence and
  // existing clearing semantics in the master grid unchanged.
  CurrentObstacleSnapshot snapshot;
  snapshot.stamp_ns = key;
  snapshot.cells.reserve(hits.size());
  std::vector<unsigned int> current_indices;
  current_indices.reserve(hits.size());
  for (const auto &entry : hits) {
    if (costmap_[entry.first] == LETHAL_OBSTACLE) current_indices.push_back(entry.first);
  }
  std::sort(current_indices.begin(), current_indices.end());
  for (auto idx : current_indices) {
    double wx, wy;
    mapToWorld(idx % size_x_, idx / size_x_, wx, wy);
    snapshot.cells.push_back({wx, wy});
  }
  current_obstacle_snapshot_ = std::move(snapshot);
  last_evidence_stamp_ = key;
  evidence_ready_ = true;
  pending_evidence_current_ = true;
  RCLCPP_DEBUG_THROTTLE(logger_, *clock_, 1000,
    "[TEMPORAL_OBSTACLE_UPDATE] stamp_ns=%lld rays=%zu self_cropped=%zu hit_cells=%zu tracked_cells=%zu occupied_bands=%zu cleared=%zu elapsed_ms=%.2f",
    static_cast<long long>(key), rays.size(), cropped, hits.size(), evidence_cells_.size(), occupied_bands, cleared,
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count());
}

void
ObstacleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw, double * min_x,
  double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (rolling_window_) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }
  if (!enabled_) {
    return;
  }

  if (temporal_evidence_enabled_) {
    useExtraBounds(min_x, min_y, max_x, max_y);
    updateTemporalEvidence(min_x, min_y, max_x, max_y);
    // An empty but fresh scan must still allow the rolling master map to
    // initialize/update; touching the robot position does not clear a cell.
    touch(robot_x, robot_y, min_x, min_y, max_x, max_y);
    // A calibrated optional 3-D self mask uses acquisition-time pose.
    // Never blindly erase confirmed obstacles beneath the current footprint.
    return;
  }

  if (clear_before_update_) {
    // Expiration can leave no new points to touch bounds. Include last cycle's
    // marked region so the master grid and inflation also erase expired obstacles.
    if (have_marking_bounds_) {
      touch(marking_min_x_, marking_min_y_, min_x, min_y, max_x, max_y);
      touch(marking_max_x_, marking_max_y_, min_x, min_y, max_x, max_y);
    }
    resetMaps();
  }
  have_marking_bounds_ = false;

  useExtraBounds(min_x, min_y, max_x, max_y);

  bool current = true;
  std::vector<Observation> observations, clearing_observations;

  // get the marking observations
  current = current && getMarkingObservations(observations);

  // get the clearing observations
  current = current && getClearingObservations(clearing_observations);

  // update the global current status
  current_ = current;

  // raytrace freespace
  for (unsigned int i = 0; i < clearing_observations.size(); ++i) {
    raytraceFreespace(clearing_observations[i], min_x, min_y, max_x, max_y);
  }

  // Recompute evidence from cached observations each cycle, never add hits to a
  // counter retained across cycles. Map/world conversion handles a rolling origin.
  std::unordered_map<unsigned int, int> cell_hits;
  const auto now = clock_->now();
  for (std::vector<Observation>::const_iterator it = observations.begin();
    it != observations.end(); ++it)
  {
    const Observation & obs = *it;

    const sensor_msgs::msg::PointCloud2 & cloud = *(obs.cloud_);

    if (point_count_window_s_ > 0.0) {
      const double age = (now-rclcpp::Time(cloud.header.stamp, now.get_clock_type())).seconds();
      if (age < 0.0 || age > point_count_window_s_) {continue;}
    } else {
      cell_hits.clear();  // Compatibility mode: independent per-cloud thresholds.
    }

    double sq_obstacle_max_range = obs.obstacle_max_range_ * obs.obstacle_max_range_;
    double sq_obstacle_min_range = obs.obstacle_min_range_ * obs.obstacle_min_range_;

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      double px = *iter_x, py = *iter_y, pz = *iter_z;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {continue;}

      // if the obstacle is too low, we won't add it
      if (pz < min_obstacle_height_) {
        RCLCPP_DEBUG(logger_, "The point is too low");
        continue;
      }

      // if the obstacle is too high or too far away from the robot we won't add it
      if (pz > max_obstacle_height_) {
        RCLCPP_DEBUG(logger_, "The point is too high");
        continue;
      }

      // compute the squared distance from the hitpoint to the pointcloud's origin
      double sq_dist =
        (px -
        obs.origin_.x) * (px - obs.origin_.x) + (py - obs.origin_.y) * (py - obs.origin_.y) +
        (pz - obs.origin_.z) * (pz - obs.origin_.z);

      // if the point is far enough away... we won't consider it
      if (sq_dist >= sq_obstacle_max_range) {
        RCLCPP_DEBUG(logger_, "The point is too far away");
        continue;
      }

      // if the point is too close, do not conisder it
      if (sq_dist < sq_obstacle_min_range) {
        RCLCPP_DEBUG(logger_, "The point is too close");
        continue;
      }

      // now we need to compute the map coordinates for the observation
      unsigned int mx, my;
      if (!worldToMap(px, py, mx, my)) {
        RCLCPP_DEBUG(logger_, "Computing map coords failed");
        continue;
      }

      unsigned int index = getIndex(mx, my);
      if (min_points_per_cell_ > 1 && ++cell_hits[index] < min_points_per_cell_) {continue;}
      costmap_[index] = LETHAL_OBSTACLE;
      touch(px, py, min_x, min_y, max_x, max_y);
      if (!have_marking_bounds_) {
        marking_min_x_ = marking_max_x_ = px;
        marking_min_y_ = marking_max_y_ = py;
        have_marking_bounds_ = true;
      } else {
        marking_min_x_ = std::min(marking_min_x_, px);
        marking_min_y_ = std::min(marking_min_y_, py);
        marking_max_x_ = std::max(marking_max_x_, px);
        marking_max_y_ = std::max(marking_max_y_, py);
      }
    }
  }

  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
}

void
ObstacleLayer::updateFootprint(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y,
  double * max_x,
  double * max_y)
{
  if (!footprint_clearing_enabled_) {return;}
  transformFootprint(robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);

  for (unsigned int i = 0; i < transformed_footprint_.size(); i++) {
    touch(transformed_footprint_[i].x, transformed_footprint_[i].y, min_x, min_y, max_x, max_y);
  }
}

void
ObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j,
  int max_i,
  int max_j)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (!enabled_) {
    return;
  }

  // if not current due to reset, set current now after clearing
  if (!temporal_evidence_enabled_ && !current_ && was_reset_) {
    was_reset_ = false;
    current_ = true;
  }

  if (!temporal_evidence_enabled_ && footprint_clearing_enabled_) {
    setConvexPolygonCost(transformed_footprint_, nav2_costmap_2d::FREE_SPACE);
  }

  switch (combination_method_) {
    case 0:  // Overwrite
      updateWithOverwrite(master_grid, min_i, min_j, max_i, max_j);
      break;
    case 1:  // Maximum
      updateWithMax(master_grid, min_i, min_j, max_i, max_j);
      break;
    default:  // Nothing
      if (temporal_evidence_enabled_) {
        pending_evidence_current_ = false;
        current_ = false;
        observation_freshness_.invalidate();
      }
      break;
  }
  // The master mutex is held by LayeredCostmap. Only advertise a scan
  // after its obstacle changes have been merged into the master grid.
  if (temporal_evidence_enabled_ && pending_evidence_current_ && evidence_ready_) {
    observation_freshness_.commit(last_evidence_stamp_);
    current_ = observation_freshness_.validAt(clock_->now().nanoseconds());
    pending_evidence_current_ = false;
  }
}

void
ObstacleLayer::addStaticObservation(
  nav2_costmap_2d::Observation & obs,
  bool marking, bool clearing)
{
  if (marking) {
    static_marking_observations_.push_back(obs);
  }
  if (clearing) {
    static_clearing_observations_.push_back(obs);
  }
}

void
ObstacleLayer::clearStaticObservations(bool marking, bool clearing)
{
  if (marking) {
    static_marking_observations_.clear();
  }
  if (clearing) {
    static_clearing_observations_.clear();
  }
}

bool
ObstacleLayer::getMarkingObservations(std::vector<Observation> & marking_observations) const
{
  bool current = true;
  // get the marking observations
  for (unsigned int i = 0; i < marking_buffers_.size(); ++i) {
    marking_buffers_[i]->lock();
    marking_buffers_[i]->getObservations(marking_observations);
    current = marking_buffers_[i]->isCurrent() && current;
    marking_buffers_[i]->unlock();
  }
  marking_observations.insert(
    marking_observations.end(),
    static_marking_observations_.begin(), static_marking_observations_.end());
  return current;
}

bool
ObstacleLayer::getClearingObservations(std::vector<Observation> & clearing_observations) const
{
  bool current = true;
  // get the clearing observations
  for (unsigned int i = 0; i < clearing_buffers_.size(); ++i) {
    clearing_buffers_[i]->lock();
    clearing_buffers_[i]->getObservations(clearing_observations);
    current = clearing_buffers_[i]->isCurrent() && current;
    clearing_buffers_[i]->unlock();
  }
  clearing_observations.insert(
    clearing_observations.end(),
    static_clearing_observations_.begin(), static_clearing_observations_.end());
  return current;
}

void
ObstacleLayer::raytraceFreespace(
  const Observation & clearing_observation, double * min_x,
  double * min_y,
  double * max_x,
  double * max_y)
{
  double ox = clearing_observation.origin_.x;
  double oy = clearing_observation.origin_.y;
  const sensor_msgs::msg::PointCloud2 & cloud = *(clearing_observation.cloud_);

  // get the map coordinates of the origin of the sensor
  unsigned int x0, y0;
  if (!worldToMap(ox, oy, x0, y0)) {
    RCLCPP_WARN(
      logger_,
      "Sensor origin at (%.2f, %.2f) is out of map bounds (%.2f, %.2f) to (%.2f, %.2f). "
      "The costmap cannot raytrace for it.",
      ox, oy,
      origin_x_, origin_y_,
      origin_x_ + getSizeInMetersX(), origin_y_ + getSizeInMetersY());
    return;
  }

  // we can pre-compute the enpoints of the map outside of the inner loop... we'll need these later
  double origin_x = origin_x_, origin_y = origin_y_;
  double map_end_x = origin_x + size_x_ * resolution_;
  double map_end_y = origin_y + size_y_ * resolution_;


  touch(ox, oy, min_x, min_y, max_x, max_y);

  // for each point in the cloud, we want to trace a line from the origin
  // and clear obstacles along it
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");

  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
    double wx = *iter_x;
    double wy = *iter_y;

    // now we also need to make sure that the enpoint we're raytracing
    // to isn't off the costmap and scale if necessary
    double a = wx - ox;
    double b = wy - oy;

    // the minimum value to raytrace from is the origin
    if (wx < origin_x) {
      double t = (origin_x - ox) / a;
      wx = origin_x;
      wy = oy + b * t;
    }
    if (wy < origin_y) {
      double t = (origin_y - oy) / b;
      wx = ox + a * t;
      wy = origin_y;
    }

    // the maximum value to raytrace to is the end of the map
    if (wx > map_end_x) {
      double t = (map_end_x - ox) / a;
      wx = map_end_x - .001;
      wy = oy + b * t;
    }
    if (wy > map_end_y) {
      double t = (map_end_y - oy) / b;
      wx = ox + a * t;
      wy = map_end_y - .001;
    }

    // now that the vector is scaled correctly... we'll get the map coordinates of its endpoint
    unsigned int x1, y1;

    // check for legality just in case
    if (!worldToMap(wx, wy, x1, y1)) {
      continue;
    }

    unsigned int cell_raytrace_max_range = cellDistance(clearing_observation.raytrace_max_range_);
    unsigned int cell_raytrace_min_range = cellDistance(clearing_observation.raytrace_min_range_);
    MarkCell marker(costmap_, FREE_SPACE);
    // and finally... we can execute our trace to clear obstacles along that line
    raytraceLine(marker, x0, y0, x1, y1, cell_raytrace_max_range, cell_raytrace_min_range);

    updateRaytraceBounds(
      ox, oy, wx, wy, clearing_observation.raytrace_max_range_,
      clearing_observation.raytrace_min_range_, min_x, min_y, max_x,
      max_y);
  }
}

void
ObstacleLayer::activate()
{
  for (auto & notifier : observation_notifiers_) {
    notifier->clear();
  }

  // if we're stopped we need to re-subscribe to topics
  for (unsigned int i = 0; i < observation_subscribers_.size(); ++i) {
    if (observation_subscribers_[i] != NULL) {
      observation_subscribers_[i]->subscribe();
    }
  }
  resetBuffersLastUpdated();
}

void
ObstacleLayer::deactivate()
{
  for (unsigned int i = 0; i < observation_subscribers_.size(); ++i) {
    if (observation_subscribers_[i] != NULL) {
      observation_subscribers_[i]->unsubscribe();
    }
  }
}

void
ObstacleLayer::updateRaytraceBounds(
  double ox, double oy, double wx, double wy, double max_range, double min_range,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  double dx = wx - ox, dy = wy - oy;
  double full_distance = hypot(dx, dy);
  if (full_distance < min_range) {
    return;
  }
  double scale = std::min(1.0, max_range / full_distance);
  double ex = ox + dx * scale, ey = oy + dy * scale;
  touch(ex, ey, min_x, min_y, max_x, max_y);
}

void
ObstacleLayer::reset()
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (temporal_evidence_enabled_) {
    evidence_cells_.clear();
    scan_window_.clear();
    current_obstacle_snapshot_ = CurrentObstacleSnapshot{};
    evidence_ready_ = false;
    pending_evidence_current_ = false;
    observation_freshness_.invalidate();
    addExtraBounds(origin_x_, origin_y_, origin_x_ + getSizeInMetersX(),
      origin_y_ + getSizeInMetersY());
  }
  resetMaps();
  resetBuffersLastUpdated();
  current_ = false;
  was_reset_ = true;
}

void
ObstacleLayer::resetBuffersLastUpdated()
{
  for (unsigned int i = 0; i < observation_buffers_.size(); ++i) {
    if (observation_buffers_[i]) {
      observation_buffers_[i]->resetLastUpdated();
    }
  }
}

}  // namespace nav2_costmap_2d
