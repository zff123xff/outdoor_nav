// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#include <cmath>
#include <limits>
#include <string>
#include <cstdint>
#include "tf2/utils.h"
#include "gtest/gtest.h"
#include "nav2_regulated_pure_pursuit_controller/planar_frame_utils.hpp"

namespace frame_utils = nav2_regulated_pure_pursuit_controller::planar_frame_utils;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::TransformStamped;
using nav_msgs::msg::Path;

static PoseStamped makePose(const std::string & frame, double x, double y, double z, double yaw)
{
  PoseStamped pose;
  pose.header.frame_id = frame;
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.position.z = z;
  tf2::Quaternion q; q.setRPY(0., 0., yaw);
  pose.pose.orientation = tf2::toMsg(q);
  return pose;
}

static TransformStamped makeTransform(
  const std::string & target, const std::string & source,
  double x, double y, double z, double roll, double pitch, double yaw)
{
  TransformStamped transform;
  transform.header.frame_id = target;
  transform.child_frame_id = source;
  transform.transform.translation.x = x;
  transform.transform.translation.y = y;
  transform.transform.translation.z = z;
  tf2::Quaternion q; q.setRPY(roll, pitch, yaw);
  transform.transform.rotation = tf2::toMsg(q);
  return transform;
}

TEST(PlanarFrameTransform, PureTranslationAndNinetyDegreeRotation)
{
  auto transform = makeTransform("odom", "map", 10., -4., 0., 0., 0., M_PI_2);
  Path input; input.header.frame_id = "map";
  input.poses = {makePose("map", 1., 0., 0., 0.), makePose("map", 2., 0., 0., 0.)};
  Path output;
  ASSERT_TRUE(frame_utils::transformPathToPlane(input, transform, "odom", 0.,
      rclcpp::Time(int64_t{12}, RCL_ROS_TIME), output));
  ASSERT_EQ(output.poses.size(), 2u);
  EXPECT_NEAR(output.poses[0].pose.position.x, 10., 1e-9);
  EXPECT_NEAR(output.poses[0].pose.position.y, -3., 1e-9);
  EXPECT_NEAR(tf2::getYaw(output.poses[0].pose.orientation), M_PI_2, 1e-9);
  EXPECT_EQ(output.header.frame_id, "odom");
  EXPECT_EQ(output.poses[0].header.frame_id, "odom");
}

TEST(PlanarFrameTransform, CombinedRotationProjectsHeightWithoutHorizontalDrift)
{
  auto transform = makeTransform("odom", "map", 2., -3., 4., .23, -.31, .71);
  Path low; low.header.frame_id = "map";
  low.poses = {makePose("map", 4., 5., -10., .2)};
  Path high = low; high.poses[0].pose.position.z = 30.;
  Path low_out, high_out;
  const rclcpp::Time stamp(int64_t{42}, RCL_ROS_TIME);
  ASSERT_TRUE(frame_utils::transformPathToPlane(low, transform, "odom", 1.25, stamp, low_out));
  ASSERT_TRUE(frame_utils::transformPathToPlane(high, transform, "odom", 8.25, stamp, high_out));
  EXPECT_NEAR(low_out.poses[0].pose.position.x, high_out.poses[0].pose.position.x, 1e-9);
  EXPECT_NEAR(low_out.poses[0].pose.position.y, high_out.poses[0].pose.position.y, 1e-9);
  EXPECT_DOUBLE_EQ(low_out.poses[0].pose.position.z, 1.25);
  EXPECT_EQ(low_out.header.stamp.nanosec, 42u);
}

TEST(PlanarFrameTransform, RobotPoseUsesFullRigidTransformAndPlanarHeading)
{
  auto transform = makeTransform("odom", "base_link", 1., 2., 3., .2, -.1, M_PI_2);
  PoseStamped input = makePose("base_link", 1., 0., .5, 0.);
  PoseStamped output;
  ASSERT_TRUE(frame_utils::transformRobotPose(input, transform, "odom", output));
  tf2::Transform tf;
  tf2::fromMsg(transform.transform, tf);
  const auto expected = tf * tf2::Vector3(1., 0., .5);
  EXPECT_NEAR(output.pose.position.x, expected.x(), 1e-9);
  EXPECT_NEAR(output.pose.position.y, expected.y(), 1e-9);
  EXPECT_NEAR(output.pose.position.z, expected.z(), 1e-9);
  tf2::Quaternion full_orientation;
  tf2::fromMsg(input.pose.orientation, full_orientation);
  const auto heading = tf.getBasis() * tf2::quatRotate(full_orientation, tf2::Vector3(1., 0., 0.));
  EXPECT_NEAR(tf2::getYaw(output.pose.orientation), std::atan2(heading.y(), heading.x()), 1e-9);
}

TEST(PlanarFrameTransform, RejectsFrameConflictAndInvalidPose)
{
  auto transform = makeTransform("odom", "map", 0., 0., 0., 0., 0., 0.);
  Path input; input.header.frame_id = "map";
  input.poses = {makePose("other", 1., 2., 0., 0.)};
  Path output;
  EXPECT_FALSE(frame_utils::transformPathToPlane(input, transform, "odom", 0.,
      rclcpp::Time(int64_t{1}, RCL_ROS_TIME), output));
  input.poses[0] = makePose("map", 1., 2., 0., 0.);
  input.poses[0].pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(frame_utils::transformPathToPlane(input, transform, "odom", 0.,
      rclcpp::Time(int64_t{1}, RCL_ROS_TIME), output));
}

TEST(PlanarFrameTransform, RejectsSingularPlaneAndVerticalHeading)
{
  Path path, output;
  path.header.frame_id = "world";
  path.poses = {makePose("world", 1., 2., 0., 0.)};
  auto tf = makeTransform("local", "world", 0., 0., 0., M_PI_2 - 1e-10, 0., 0.);
  const rclcpp::Time stamp(10, 0);
  EXPECT_FALSE(frame_utils::transformPathToPlane(path, tf, "local", 0., stamp, output));
  tf = makeTransform("local", "world", 0., 0., 0., .1, .2, 0.);
  tf2::Quaternion q;
  q.setRPY(0., M_PI_2 - 1e-12, 0.);
  path.poses.front().pose.orientation = tf2::toMsg(q);
  EXPECT_FALSE(frame_utils::transformPathToPlane(path, tf, "local", 0., stamp, output));
  PoseStamped robot;
  tf = makeTransform("local", "world", 0., 0., 0., 0., 0., 0.);
  EXPECT_FALSE(frame_utils::transformRobotPose(path.poses.front(), tf, "local", robot));
}
