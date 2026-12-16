#include <gtest/gtest.h>
#include "teb_local_planner/g2o_types/edge_segment_obstacle.h"
#include "teb_local_planner/grid_cell_obstacle.h"
using namespace teb_local_planner;

TEST(SegmentObstacleEdge, BothVerticesAffectInteriorResidual)
{
  TebConfig cfg;
  cfg.obstacles.min_obstacle_dist=.2;
  cfg.obstacles.inflation_dist=.35;
  cfg.optim.penalty_epsilon=.05;
  cfg.optim.obstacle_cost_exponent=1.;
  Point2dContainer points;
  points.emplace_back(-.4,-.265);
  points.emplace_back(.4,-.265);
  points.emplace_back(.4,.265);
  points.emplace_back(-.4,.265);
  PolygonRobotFootprint model(points);
  GridCellObstacle cell(Eigen::Vector2d(0.,0.),.05);
  VertexPose a(PoseSE2(-1.,0.,0.)), b(PoseSE2(1.,0.,0.));
  EdgeSegmentObstacle edge;
  edge.setVertex(0,&a);
  edge.setVertex(1,&b);
  edge.setParameters(cfg,&model,&cell,.5);
  const double collision=edge.getError()[0];
  EXPECT_GT(collision,.2);
  a.pose().y()=2.;
  EXPECT_DOUBLE_EQ(edge.getError()[0],0.);
  a.pose().y()=0.;
  b.pose().y()=2.;
  EXPECT_DOUBLE_EQ(edge.getError()[0],0.);
}
