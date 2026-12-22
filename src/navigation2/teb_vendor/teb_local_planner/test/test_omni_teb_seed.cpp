// Copyright 2026 outdoor_nav contributors. BSD-3-Clause
#include <gtest/gtest.h>
#include "teb_local_planner/timed_elastic_band.h"
#include "teb_local_planner/recovery_behaviors.h"
#include "teb_local_planner/g2o_types/edge_guide_yaw.h"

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

TEST(OmniTebSeed, WarmStartPrunesElapsedHeadingSamples)
{
  std::vector<geometry_msgs::msg::PoseStamped> poses(6);
  for (std::size_t i=0; i<poses.size(); ++i) {
    poses[i].pose.orientation.z=std::sin(.1*i);
    poses[i].pose.orientation.w=std::cos(.1*i);
  }
  teb_local_planner::TimedElasticBand band;
  ASSERT_TRUE(band.initTrajectoryToGoal(poses,1.5,.4,false,3,true,.4,.3));
  const teb_local_planner::PoseSE2 start(0,0,.45), goal(0,0,1.);
  band.updateAndPruneTEB(start,goal,3,true);
  EXPECT_EQ(band.sizePoses(),4);
  EXPECT_NEAR(band.Pose(0).theta(),.45,1e-9);
  EXPECT_NEAR(band.Pose(1).theta(),.6,1e-9);
  EXPECT_EQ(band.sizeTimeDiffs(),band.sizePoses()-1);
}

TEST(OmniTebSeed, HeadingEdgeUsesShortestAngularError)
{
  using namespace teb_local_planner;
  VertexPose vertex(0,0,3.1);
  EdgeGuideYaw edge;
  edge.setVertex(0,&vertex);
  edge.setMeasurement(-3.1);
  EXPECT_NEAR(edge.getError()[0],6.2-2.*std::acos(-1.),1e-9);
}
