#include <gtest/gtest.h>
#include "teb_local_planner/lethal_footprint_checker.h"
using namespace teb_local_planner;
TEST(LethalFootprint, FullPolygonUnknownAndBounds)
{
  nav2_costmap_2d::Costmap2D map(50,50,.1,-2.5,-2.5,0);
  LethalFootprintChecker checker(&map);
  std::vector<geometry_msgs::msg::Point> fp;
  for (auto v : std::vector<lethal_geometry::Point>{{-.4,-.265},{.4,-.265},{.4,.265},{-.4,.265}}) {
    geometry_msgs::msg::Point p; p.x=v.x;p.y=v.y;fp.push_back(p);
  }
  geometry_msgs::msg::Pose2D pose;
  unsigned int mx,my;
  ASSERT_TRUE(map.worldToMap(.15,.05,mx,my));
  map.setCost(mx,my,255);
  EXPECT_TRUE(checker.isFree(pose,fp));
  map.setCost(mx,my,253);
  EXPECT_TRUE(checker.isFree(pose,fp));
  map.setCost(mx,my,254);
  LethalFootprintChecker::Failure hit;
  EXPECT_FALSE(checker.isFree(pose,fp,&hit)); // lethal cell strictly inside polygon
  EXPECT_STREQ(hit.reason, "lethal_cell");
  EXPECT_EQ(hit.cell_x, static_cast<int>(mx));
  EXPECT_EQ(hit.cell_y, static_cast<int>(my));
  map.setCost(mx,my,0);
  ASSERT_TRUE(map.worldToMap(0.,.5,mx,my));
  map.setCost(mx,my,254);
  EXPECT_TRUE(checker.isFree(pose,fp)); // positive physical clearance
  pose.x=2.4;
  EXPECT_FALSE(checker.isFree(pose,fp,&hit)); // map boundary
  EXPECT_STREQ(hit.reason, "outside_map");
}
