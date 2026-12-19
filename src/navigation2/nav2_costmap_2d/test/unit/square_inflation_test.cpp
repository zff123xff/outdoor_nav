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
