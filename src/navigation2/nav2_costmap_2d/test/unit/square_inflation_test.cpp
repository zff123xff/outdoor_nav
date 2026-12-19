// Copyright 2026 outdoor_nav contributors. Apache-2.0
#include <gtest/gtest.h>
#include <random>
#include "nav2_costmap_2d/square_inflation.hpp"

namespace sq = nav2_costmap_2d::square_inflation;

TEST(SquareInflation, Geometry)
{
  EXPECT_DOUBLE_EQ(sq::distance(0, 0), 0.);
  EXPECT_DOUBLE_EQ(sq::distance(3, 0), 2.5);
  EXPECT_NEAR(sq::distance(-2, 2), std::sqrt(4.5), 1e-12);
  EXPECT_TRUE(sq::distance(3, 1) * 0.1 <= 0.265);
  EXPECT_TRUE(sq::distance(3, 2) * 0.1 > 0.265);
  EXPECT_TRUE(sq::distance(10, 3) <= 10.);
  EXPECT_TRUE(sq::distance(10, 4) > 10.);
}

TEST(SquareInflation, MatchesExhaustiveSquareProjection)
{
  constexpr int w = 29, h = 22;
  std::mt19937 rng(173);
  for (int trial = 0; trial < 100; ++trial) {
    const int x0 = trial % 6, y0 = trial % 5, x1 = w - trial % 7, y1 = h - trial % 4;
    const double radius = 0.55 + trial % 12;
    std::vector<int> sources;
    std::vector<unsigned char> map(w*h, 0);
    for (int i = 0; i < w*h; ++i) {
      if (rng() % 30 == 0) {sources.push_back(i); map[i] = 254;}
    }
    const auto value = [&](double d) {
        return static_cast<unsigned char>(d > radius ? 0 : 254 - int(d * 10));
      };
    const auto original = map;
    sq::apply(w, h, x0, y0, x1, y1, int(std::ceil(radius)),
      [&](size_t i) {return map[i] == 254;},
      [&](int x, int y) {return value(sq::distance(x, y));},
      [&](size_t i, unsigned char cost) {map[i] = cost;});
    for (int i = 0; i < w*h; ++i) {
      const int x = i % w, y = i / w;
      auto expected = original[i];
      if (x >= x0 && x < x1 && y >= y0 && y < y1) {
        for (int src : sources) {
          const double cx = src % w, cy = src / w;
          const double qx = std::min(cx + .5, std::max(cx - .5, double(x)));
          const double qy = std::min(cy + .5, std::max(cy - .5, double(y)));
          expected = std::max(expected, value(std::hypot(x - qx, y - qy)));
        }
      }
      EXPECT_EQ(map[i], expected);
    }
  }
}

namespace
{
int middle(const std::vector<std::pair<int, int>> & walls, double weight = .5, double angle = 135.)
{
  std::vector<unsigned char> map(25 * 25, 0);
  for (auto p : walls) {map[25 * (12 + p.second) + 12 + p.first] = 254;}
  sq::apply(25, 25, 12, 12, 13, 13, 10,
    [&](size_t i) {return map[i] == 254;},
    [](int x, int y) -> unsigned char {
      const auto d = sq::distance(x, y) * .1;
      if (d == 0.) {return 254;}
      if (d <= .265) {return 253;}
      return d > 1. ? 0 : static_cast<unsigned char>(252 * std::exp(-3 * (d - .265)));
    },
    [&](size_t i, unsigned char value) {map[i] = value;}, weight, angle);
  return map[312];
}
}  // namespace

TEST(SquareInflation, TwoWallsOnly)
{
  const int single = middle({{6,0}});
  EXPECT_EQ(middle({{6,0},{6,1},{6,-1}}), single);
  EXPECT_EQ(middle({{6,0},{0,6}}), single);
  EXPECT_EQ(middle({{6,0},{-6,0}}), single + single / 2);
  EXPECT_EQ(middle({{6,0},{-6,0},{-7,0}}), single + single / 2);
  EXPECT_EQ(middle({{6,0},{-6,0}}, 0.), single);
  EXPECT_EQ(middle({{6,0},{-11,0}}), single);
  EXPECT_EQ(middle({{6,0},{-8,0}}), single + middle({{-8,0}}) / 2);
  EXPECT_TRUE(middle({{6,0},{-6,6}}) > single);
  EXPECT_EQ(middle({{6,0},{-6,6}}, .5, 136.), single);
}

TEST(SquareInflation, NoNewHardCosts)
{
  EXPECT_EQ(middle({{4,0},{-4,0}}), 252);
  EXPECT_EQ(middle({{3,0},{-4,0}}), 253);
  EXPECT_EQ(middle({{0,0}}), 254);
  EXPECT_EQ(middle({}), 0);
  EXPECT_TRUE(sq::validCorridor(135., .5));
  EXPECT_FALSE(sq::validCorridor(90., .5));
  EXPECT_FALSE(sq::validCorridor(180., -1.));
}
