#include <gtest/gtest.h>
#include "teb_local_planner/segment_association.h"
using namespace teb_local_planner::segment_association;

TEST(SegmentAssociation, DenseOrdinaryCellsBounded)
{
  Selection s;
  for (std::size_t j=0;j<800;++j)
    s.add({j,.5,.1+double(j)/10000.,double(j)*.01,false});
  EXPECT_EQ(s.relevant(),800u);
  EXPECT_EQ(s.selected().size(),8u);
}

TEST(SegmentAssociation, PreserveEveryContactAndFeedback)
{
  Selection s;
  for (std::size_t j=0;j<40;++j) s.add({j,.5,-.01,0.,j==0});
  s.add({40,.5,0.,0.,false});
  s.add({41,.5,.3,0.,true});
  s.add({42,.5,.2,0.,false});
  s.add({43,.5,.1,0.,false});
  auto a=s.selected();
  ASSERT_EQ(a.size(),43u);
  EXPECT_EQ(s.contacts(),41u);
  EXPECT_EQ(s.feedbackOnly(),1u);
  EXPECT_EQ(a[41].index,41u);
  EXPECT_EQ(a.back().index,43u);
}

TEST(SegmentAssociation, DirectionWrapAndTie)
{
  constexpr double pi=3.14159265358979323846;
  EXPECT_EQ(sector(pi),sector(-pi));
  EXPECT_EQ(sector(-.001),sector(.001));
  EXPECT_EQ(sector(0.),0u);
  EXPECT_NE(sector(0.),sector(pi/2));
  Selection s;
  s.add({7,.25,.1,0.,false});
  s.add({2,.75,.1,0.,false});
  s.add({3,.5,.2,pi,false});
  auto a=s.selected();
  ASSERT_EQ(a.size(),2u);
  EXPECT_EQ(a.front().index,2u);
  EXPECT_DOUBLE_EQ(a.front().alpha,.75);
}
