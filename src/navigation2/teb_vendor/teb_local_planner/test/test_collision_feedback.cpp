#include <gtest/gtest.h>
#include <limits>
#include "teb_local_planner/collision_feedback.h"
using teb_local_planner::CollisionFeedback;

TEST(CollisionFeedback, DedupAndBoundedRecency)
{
  CollisionFeedback c;
  EXPECT_TRUE(c.remember({0.,0.}));
  EXPECT_FALSE(c.remember({1e-8,0.}));
  EXPECT_EQ(c.size(),1u);
  for (std::size_t i=1;i<CollisionFeedback::capacity;++i) c.remember({double(i),0.});
  EXPECT_FALSE(c.remember({0.,0.}));
  EXPECT_TRUE(c.remember({100.,0.}));
  EXPECT_EQ(c.size(),CollisionFeedback::capacity);
  EXPECT_DOUBLE_EQ(c[0].x,2.);
  EXPECT_DOUBLE_EQ(c[c.size()-2].x,0.);
  EXPECT_FALSE(c.remember({std::numeric_limits<double>::quiet_NaN(),0.}));
}

TEST(CollisionFeedback, RevalidateAndCanonicalize)
{
  CollisionFeedback c;
  c.remember({.35,-1.45});
  c.remember({.45,-1.45});
  c.remember({.55,-1.45});
  c.remember({.65,-1.45});
  c.retain([](auto &cell) {
    if (cell.x>.6) return false;  // outside map
    if (cell.x>.4 && cell.x<.5) return false;  // no longer lethal
    cell.x=.35;  // two stored points remap to one grid center
    return true;
  });
  ASSERT_EQ(c.size(),1u);
  EXPECT_DOUBLE_EQ(c[0].x,.35);
  EXPECT_DOUBLE_EQ(c[0].y,-1.45);
  c.retain([](auto &){return false;});
  EXPECT_EQ(c.size(),0u);
  c.remember({.35,-1.45});
  c.clear();
  EXPECT_EQ(c.size(),0u);
}
