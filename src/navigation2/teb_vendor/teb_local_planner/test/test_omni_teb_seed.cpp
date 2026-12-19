// Copyright 2026 outdoor_nav contributors. BSD-3-Clause
#include <gtest/gtest.h>
#include "teb_local_planner/timed_elastic_band.h"
#include "teb_local_planner/recovery_behaviors.h"

TEST(OmniTebSeed, UsesLateralVelocityLimitWithoutOverwritingYaw)
{
  std::vector<geometry_msgs::msg::PoseStamped> poses(3);
  for (std::size_t i=0;i<poses.size();++i) {
    poses[i].pose.position.y=.2*i;
    poses[i].pose.orientation.w=1.;
  }
  teb_local_planner::TimedElasticBand band;
  ASSERT_TRUE(band.initTrajectoryToGoal(poses,1.5,.4,false,3,true,.4,.3));
  ASSERT_EQ(band.sizePoses(),3);
  for (int i=0;i<3;++i) {EXPECT_NEAR(band.Pose(i).theta(),0.,1e-9);}
  for (int i=0;i<2;++i) {EXPECT_NEAR(band.TimeDiff(i),.5,1e-9);}
}

TEST(OmniTebSeed, InPlaceRotationHasPositiveTime)
{
  std::vector<geometry_msgs::msg::PoseStamped> poses(2);
  poses[0].pose.orientation.w=1.;
  poses[1].pose.orientation.z=std::sin(.2);
  poses[1].pose.orientation.w=std::cos(.2);
  teb_local_planner::TimedElasticBand band;
  ASSERT_TRUE(band.initTrajectoryToGoal(poses,1.5,.4,false,3,true,.4,.3));
  ASSERT_EQ(band.sizePoses(),3);
  EXPECT_NEAR(band.TimeDiff(0),.5,1e-9);
  EXPECT_NEAR(band.TimeDiff(1),.5,1e-9);
  EXPECT_NEAR(band.BackPose().theta(),.4,1e-9);
}

TEST(OmniTebSeed, SteadyLateralMotionIsNotStalled)
{
  teb_local_planner::FailureDetector detector;
  detector.setBufferLength(10);
  geometry_msgs::msg::Twist v;
  v.linear.y=.3;
  for (int i=0;i<10;++i) {
    v.angular.z=(i%2==0 ? -.02 : .02);
    detector.update(v,1.5,.3,.4,.1,.1,.4);
  }
  EXPECT_FALSE(detector.isOscillating());
}
