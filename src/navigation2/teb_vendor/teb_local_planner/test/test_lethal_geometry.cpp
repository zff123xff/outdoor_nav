#include <gtest/gtest.h>
#include "teb_local_planner/lethal_geometry.h"
using namespace teb_local_planner::lethal_geometry;
TEST(LethalGeometry, InteriorAndEdgeContact)
{
  std::vector<Point> p{{-.40,-.265},{.40,-.265},{.40,.265},{-.40,.265}};
  ASSERT_TRUE(convex(p));
  EXPECT_TRUE(intersectsCell(p, 0.,0.,.05));
  EXPECT_TRUE(intersectsCell(p, .45,0.,.05));
  EXPECT_FALSE(intersectsCell(p, .55,0.,.05));
  EXPECT_FALSE(intersectsCell(p, 0.,.415,.05));
  for (auto & v:p) {const double x=v.x; v.x=(x-v.y)*std::sqrt(.5); v.y=(x+v.y)*std::sqrt(.5);}
  EXPECT_TRUE(convex(p));
  EXPECT_TRUE(intersectsCell(p, 0.,0.,.05));
  EXPECT_FALSE(intersectsCell(p, .47,.47,.05));
  EXPECT_FALSE(convex({{0.,0.},{1.,1.},{0.,1.},{1.,0.}}));
}
TEST(LethalGeometry, UnknownAndSoftAllowed)
{
  for (int i=0;i<256;++i) EXPECT_EQ(lethal(static_cast<unsigned char>(i)), i==254);
}

TEST(LethalGeometry, SignedSquareDistance)
{
  const std::vector<Point> p{{-.35,-.215},{.35,-.215},{.35,.215},{-.35,.215}};
  const auto d = [&](double x, double y, double half) {
      return signedCellDistance(p.size(), [&](size_t i) {return p[i];}, x,y,half);
    };
  EXPECT_NEAR(d(0.,0.,0.), -.215, 1e-12);
  EXPECT_NEAR(d(0.,0.,.05), -.265, 1e-12);
  EXPECT_NEAR(d(.40,0.,.05), 0., 1e-12);
  EXPECT_NEAR(d(.50,0.,.05), .10, 1e-12);
  EXPECT_NEAR(d(.50,.365,.05), std::sqrt(.02), 1e-12);
  for (double x=-.6; x<=.6; x+=.017) {
    for (double y=-.6; y<=.6; y+=.019) {
      EXPECT_EQ(d(x,y,.05)<=1e-10, intersectsCell(p,x,y,.05));
    }
  }
}
