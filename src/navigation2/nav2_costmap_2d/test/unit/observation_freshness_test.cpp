// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>
#include "nav2_costmap_2d/observation_freshness.hpp"

using nav2_costmap_2d::ObservationFreshness;

TEST(ObservationFreshness, LegacyAndUncommitted)
{
  ObservationFreshness state;
  EXPECT_TRUE(state.validAt(1000));
  state.configure(500);
  EXPECT_FALSE(state.validAt(1000));
}

TEST(ObservationFreshness, RetainOnlyUnexpiredCommittedScan)
{
  ObservationFreshness state;
  state.configure(500);
  state.commit(1000);
  EXPECT_TRUE(state.validAt(1200));
  // Processing a new scan does not invalidate or extend the previous scan.
  EXPECT_TRUE(state.validAt(1500));
  EXPECT_FALSE(state.validAt(1501));
  EXPECT_FALSE(state.validAt(999));
  state.commit(1400);
  EXPECT_TRUE(state.validAt(1501));
  EXPECT_FALSE(state.validAt(1901));
  state.invalidate();
  EXPECT_FALSE(state.validAt(1501));
}
