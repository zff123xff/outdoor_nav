// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#ifndef NAV2_UTIL__PLANAR_FRAME_UTILS_HPP_
#define NAV2_UTIL__PLANAR_FRAME_UTILS_HPP_

#include <cmath>
#include <string>
#include <utility>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/time.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_util::planar_frame_utils
{
inline bool finitePose(const geometry_msgs::msg::PoseStamped & pose)
{
  const auto & p = pose.pose.position;
  const auto & q = pose.pose.orientation;
  const double q_norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w) && q_norm > 1e-12;
}

inline bool finiteTransform(const geometry_msgs::msg::TransformStamped & transform)
{
  const auto & t = transform.transform.translation;
  const auto & q = transform.transform.rotation;
  const double q_norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
  return std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(t.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w) && q_norm > 1e-12;
}

// Transform a robot pose with the complete TF, retaining its true transformed
// position. Its planar heading is the transformed +X direction projected onto
// the target XY plane; roll and pitch remain represented only in the source TF.
inline bool transformRobotPose(
  const geometry_msgs::msg::PoseStamped & input,
  const geometry_msgs::msg::TransformStamped & target_from_source,
  const std::string & target_frame,
  geometry_msgs::msg::PoseStamped & output)
{
  if (input.header.frame_id.empty() || target_frame.empty() ||
    input.header.frame_id != target_from_source.child_frame_id ||
    target_frame != target_from_source.header.frame_id || !finitePose(input) ||
    !finiteTransform(target_from_source))
  {
    return false;
  }
  tf2::Transform transform;
  tf2::fromMsg(target_from_source.transform, transform);
  tf2::Quaternion orientation;
  tf2::fromMsg(input.pose.orientation, orientation);
  orientation.normalize();
  const tf2::Vector3 position(input.pose.position.x, input.pose.position.y, input.pose.position.z);
  const tf2::Vector3 transformed_position = transform * position;
  const tf2::Vector3 heading = transform.getBasis() *
    tf2::quatRotate(orientation, tf2::Vector3(1.0, 0.0, 0.0));
  if (!std::isfinite(heading.x()) || !std::isfinite(heading.y()) ||
    std::hypot(heading.x(), heading.y()) < 1e-9)
  {
    return false;
  }
  output = input;
  output.header.frame_id = target_frame;
  output.pose.position.x = transformed_position.x();
  output.pose.position.y = transformed_position.y();
  output.pose.position.z = transformed_position.z();
  tf2::Quaternion planar;
  planar.setRPY(0.0, 0.0, std::atan2(heading.y(), heading.x()));
  output.pose.orientation = tf2::toMsg(planar);
  return finitePose(output);
}

// Lift XY from the fixed source navigation plane z=0. Output height is display only.
inline bool transformPathToPlane(
  const nav_msgs::msg::Path & input,
  const geometry_msgs::msg::TransformStamped & target_from_source,
  const std::string & target_frame,
  double target_plane_z,
  const rclcpp::Time & control_stamp,
  nav_msgs::msg::Path & output)
{
  if (input.header.frame_id.empty() || target_frame.empty() ||
    input.header.frame_id != target_from_source.child_frame_id ||
    target_frame != target_from_source.header.frame_id || input.poses.empty() ||
    !std::isfinite(target_plane_z) || !finiteTransform(target_from_source))
  {
    return false;
  }
  tf2::Transform transform;
  tf2::fromMsg(target_from_source.transform, transform);
  const auto & rotation = transform.getBasis();
  if (std::abs(rotation[2][2]) < 1e-8) {
    return false;
  }
  output = nav_msgs::msg::Path{};
  output.header.frame_id = target_frame;
  output.header.stamp = control_stamp;
  output.poses.reserve(input.poses.size());
  for (const auto & source : input.poses) {
    if ((!source.header.frame_id.empty() && source.header.frame_id != input.header.frame_id) ||
      !finitePose(source))
    {
      output.poses.clear();
      return false;
    }
    tf2::Quaternion source_orientation;
    tf2::fromMsg(source.pose.orientation, source_orientation);
    source_orientation.normalize();
    const tf2::Vector3 source_heading = tf2::quatRotate(
      source_orientation, tf2::Vector3(1.0, 0.0, 0.0));
    const tf2::Vector3 target_heading = rotation * tf2::Vector3(source_heading.x(), source_heading.y(), 0.);
    if (!std::isfinite(target_heading.x()) || !std::isfinite(target_heading.y()) ||
      std::hypot(target_heading.x(), target_heading.y()) < 1e-9)
    {
      output.poses.clear();
      return false;
    }
    const tf2::Vector3 transformed = transform *
      tf2::Vector3(source.pose.position.x, source.pose.position.y, 0.0);
    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = target_frame;
    target.header.stamp = control_stamp;
    target.pose.position.x = transformed.x();
    target.pose.position.y = transformed.y();
    target.pose.position.z = target_plane_z;
    tf2::Quaternion planar;
    planar.setRPY(0.0, 0.0, std::atan2(target_heading.y(), target_heading.x()));
    target.pose.orientation = tf2::toMsg(planar);
    if (!finitePose(target)) {
      output.poses.clear();
      return false;
    }
    output.poses.push_back(std::move(target));
  }
  return true;
}
}  // namespace nav2_util::planar_frame_utils
#endif
