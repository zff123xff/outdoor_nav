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
