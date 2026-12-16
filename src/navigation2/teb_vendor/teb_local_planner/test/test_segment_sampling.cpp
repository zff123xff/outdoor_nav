#include <gtest/gtest.h>
#include "teb_local_planner/segment_sampling.h"
#include "teb_local_planner/lethal_geometry.h"
using namespace teb_local_planner;
using namespace segment_sampling;

TEST(SegmentSampling, RotationAndTranslation)
{
  const double r=std::hypot(.4,.265);
  EXPECT_EQ(intervals({0.,0.,0.},{0.,0.,pi/2},r,.05),
    static_cast<int>(std::ceil(r*pi/2/.05)));
  EXPECT_EQ(intervals({0.,0.,0.},{.25,0.,0.},r,.05),5);
  EXPECT_EQ(intervals({0.,0.,0.},{.01,0.,0.},r,.05),2);
  EXPECT_EQ(intervals({0.,0.,0.},{0.,0.,0.},r,.05),1);
  EXPECT_LT(intervals({0.,0.,0.},{100.,0.,0.},r,.05),0);
  EXPECT_NEAR(std::abs(interpolate({0.,0.,pi-.1},{1.,0.,-pi+.1},.5).theta),pi,1e-12);
}

TEST(SegmentSampling, InteriorCollisionDespiteFreeEndpoints)
{
  const Pose a{-1.,0.,0.}, b{1.,0.,0.};
  const std::vector<lethal_geometry::Point> shape{{-.4,-.265},{.4,-.265},{.4,.265},{-.4,.265}};
  const auto distance=[&](Pose p){
    return lethal_geometry::signedCellDistance(shape.size(),[&](std::size_t i){
      const auto &v=shape[i];
      return lethal_geometry::Point{p.x+std::cos(p.theta)*v.x-std::sin(p.theta)*v.y,
        p.y+std::sin(p.theta)*v.x+std::cos(p.theta)*v.y};
    },0.,0.,.05);
  };
  EXPECT_GT(distance(a),0.);
  EXPECT_GT(distance(b),0.);
  const auto hit=worstInterior(a,b,intervals(a,b,std::hypot(.4,.265),.05),distance);
  EXPECT_LT(hit.distance,0.);
  EXPECT_GT(hit.alpha,0.);
  EXPECT_LT(hit.alpha,1.);
}

TEST(SegmentSampling, PureRotationCornerSweep)
{
  const Pose a{0.,0.,0.}, b{0.,0.,pi/2};
  const std::vector<lethal_geometry::Point> shape{{-.4,-.265},{.4,-.265},{.4,.265},{-.4,.265}};
  const auto distance=[&](Pose p){
    return lethal_geometry::signedCellDistance(shape.size(),[&](std::size_t i){
      const auto &v=shape[i];
      return lethal_geometry::Point{std::cos(p.theta)*v.x-std::sin(p.theta)*v.y,
        std::sin(p.theta)*v.x+std::cos(p.theta)*v.y};
    },.33,.33,.05);
  };
  EXPECT_GT(distance(a),0.);
  EXPECT_GT(distance(b),0.);
  EXPECT_LT(worstInterior(a,b,intervals(a,b,std::hypot(.4,.265),.05),distance).distance,0.);
}
