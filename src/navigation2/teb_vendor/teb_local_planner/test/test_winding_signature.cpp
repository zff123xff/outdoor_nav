// Copyright 2026 outdoor_nav contributors. BSD-3-Clause.
#include <gtest/gtest.h>
#include "teb_local_planner/winding_signature.h"

using namespace teb_local_planner::winding;

TEST(Winding, ThreePassagesAndRepeatedVertex)
{
  auto basis = std::make_shared<Points>(Points{{-1.,0.},{1.,0.}});
  auto path = [](double x) {return Points{{0.,-3.},{x,-1.},{x,0.},{x,0.},{x,1.},{0.,3.}};};
  Signature left(basis,path(-2)), middle(basis,path(0)), right(basis,path(2));
  EXPECT_TRUE(left.isValid() && middle.isValid() && right.isValid());
  EXPECT_FALSE(left.isEqual(middle));
  EXPECT_FALSE(right.isEqual(middle));
  EXPECT_FALSE(left.isEqual(right));
  EXPECT_TRUE(left.isEqual(Signature(basis,path(-2.5))));
  EXPECT_FALSE(left.isEqual(Signature(std::make_shared<Points>(*basis),path(-2))));
  EXPECT_FALSE(Signature(basis,path(-1)).isValid());
}

TEST(Winding, ConcaveAndDiagonal)
{
  Points cells{{.05,.05},{.05,.15},{.05,.25},{.15,.05},{.25,.05},{.35,-.05},{1.05,1.05}};
  const auto reps = components(cells,.1);
  EXPECT_EQ(reps.size(),2u);
  for (auto p : reps) {
    EXPECT_TRUE(std::any_of(cells.begin(),cells.end(),[&](Point c){return p.x==c.x && p.y==c.y;}));
  }
}

TEST(Winding, ReclassifyAfterRemoval)
{
  auto basis = std::make_shared<Points>(components({{0.,0.},{0.,2.}},1.));
  Points above{{-3.,1.},{0.,3.},{3.,1.}}, center{{-3.,1.},{3.,1.}};
  EXPECT_FALSE(Signature(basis,above).isEqual(Signature(basis,center)));
  auto empty = std::make_shared<Points>();
  EXPECT_TRUE(Signature(empty,above).isEqual(Signature(empty,center)));
}

TEST(Winding, SearchLimits)
{
  SearchBudget b;
  b.start(200,12,15.);
  b.paths = 12;
  EXPECT_TRUE(b.exhausted());
  b.start(200,12,15.);
  b.expansions = 200;
  EXPECT_TRUE(b.exhausted());
  b.start(200,12,15.);
  b.deadline = SearchBudget::Clock::now();
  EXPECT_TRUE(b.exhausted());
}

TEST(Winding, OffsetGridAndRayVertex)
{
  const auto reps = components({{-.15,.05},{-.05,.15},{.55,.05}},.1);
  EXPECT_EQ(reps.size(),2u);
  auto basis = std::make_shared<Points>(Points{{0.,0.}});
  Signature line(basis,{{1.,-2.},{1.,2.}});
  EXPECT_TRUE(line.isEqual(Signature(basis,{{1.,-2.},{1.,0.},{1.,2.}})));
  EXPECT_FALSE(line.isEqual(Signature(basis,{{1.,-2.},{-1.,0.},{1.,2.}})));
  EXPECT_FALSE(Signature(basis,{}).isValid());
}
