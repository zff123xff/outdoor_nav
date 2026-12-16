#include "teb_local_planner/obstacle_candidates.h"
#include <random>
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

TEST(ObstacleCandidates, ConservativeOrderedSuperset)
{
  using namespace teb_local_planner::obstacle_candidates;
  std::mt19937 rng(421);
  std::uniform_real_distribution<double> xy(-15.,15.);
  std::vector<Center> centers;
  for (std::size_t i=0;i<2000;++i) centers.push_back({xy(rng),xy(rng),i});
  Index index;
  ASSERT_TRUE(index.build(centers));
  std::vector<std::size_t> out;
  for (int i=0;i<100;++i) {
    const double x=xy(rng),y=xy(rng),r=.9;
    index.query(x,y,r,out);
    EXPECT_TRUE(std::is_sorted(out.begin(),out.end()));
    for (const auto &p:centers)
      if (std::hypot(p.x-x,p.y-y)<=r)
        EXPECT_TRUE(std::binary_search(out.begin(),out.end(),p.index));
  }
  index.query(0.,0.,std::numeric_limits<double>::quiet_NaN(),out);
  EXPECT_EQ(out.size(),centers.size());
}

TEST(ObstacleCandidates, SignedDistanceAssociationEquivalence)
{
  namespace lg = teb_local_planner::lethal_geometry;
  namespace oc = teb_local_planner::obstacle_candidates;
  std::vector<oc::Center> centers;
  for (int x=-30;x<=30;++x) for(int y=-30;y<=30;++y)
    centers.push_back({x*.1,y*.1,centers.size()});
  oc::Index index;
  ASSERT_TRUE(index.build(centers));
  const double half=.05, force=.3, cutoff=1., radius=std::hypot(.35,.215)+std::sqrt(2.)*half+cutoff;
  for (double theta : {0.,.3,1.57,-2.2}) {
    const double x=.03,y=-.07;
    std::vector<lg::Point> polygon;
    for (const auto &p:std::vector<lg::Point>{{.35,.215},{.35,-.215},{-.35,-.215},{-.35,.215}})
      polygon.push_back({x+std::cos(theta)*p.x-std::sin(theta)*p.y,y+std::sin(theta)*p.x+std::cos(theta)*p.y});
    const auto select = [&](const std::vector<std::size_t>& ids) {
      std::vector<std::size_t> selected;
      double left=1e99,right=1e99;
      std::size_t li=centers.size(),ri=centers.size();
      for (auto j:ids) {
        const auto &p=centers[j];
        const double d=lg::signedCellDistance(polygon.size(),[&](std::size_t k){return polygon[k];},p.x,p.y,half);
        if (d<force) {selected.push_back(j);continue;}
        if (d>cutoff) continue;
        if (std::cos(theta)*(p.y-y)-std::sin(theta)*(p.x-x)>0) {
          if (d<left) {left=d;li=j;}
        } else if (d<right) {right=d;ri=j;}
      }
      if(li<centers.size()) selected.push_back(li);
      if(ri<centers.size()) selected.push_back(ri);
      return selected;
    };
    std::vector<std::size_t> all(centers.size()), candidates;
    std::iota(all.begin(),all.end(),0);
    index.query(x,y,radius,candidates);
    EXPECT_LT(candidates.size(),all.size());
    EXPECT_EQ(select(all),select(candidates));
  }
}
