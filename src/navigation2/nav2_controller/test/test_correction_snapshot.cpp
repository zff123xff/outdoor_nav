// Copyright 2026 outdoor_nav contributors
// Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>
#include <limits>
#include "nav2_controller/correction_snapshot.hpp"

using nav2_controller::correction_snapshot::fresh;
constexpr int64_t sec = 1000000000LL;

TEST(CorrectionSnapshot, IndependentOfLocalPoseTime)
{
  EXPECT_TRUE(fresh(true, 10 * sec, 12 * sec, 11 * sec, 2.0));
  EXPECT_TRUE(fresh(true, 10 * sec, 12 * sec, 12 * sec, 2.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 12 * sec, 12 * sec + 1, 2.0));
}

TEST(CorrectionSnapshot, DeadlineCannotBeExtendedByConsumer)
{
  EXPECT_FALSE(fresh(true, 10 * sec, 11 * sec, 11 * sec + 1, 100.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 12 * sec, 11 * sec, 0.5));
}

TEST(CorrectionSnapshot, CommittedCorrectionWithoutTimeout)
{
  EXPECT_TRUE(fresh(true, 10 * sec, 0, 3600 * sec, 0.0));
  EXPECT_FALSE(fresh(false, 10 * sec, 0, 3600 * sec, 0.0));
  EXPECT_FALSE(fresh(true, 0, 0, 3600 * sec, 0.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 0, 9 * sec, 0.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 12 * sec, 13 * sec, 0.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 0, 13 * sec, 2.0));
  EXPECT_FALSE(fresh(true, 10 * sec, -1, 10 * sec, 0.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 0, 10 * sec, -1.0));
}

TEST(CorrectionSnapshot, RevocationAndInvalidTimesFailClosed)
{
  EXPECT_FALSE(fresh(false, 10 * sec, 12 * sec, 10 * sec, 2.0));
  EXPECT_FALSE(fresh(true, 0, 12 * sec, 10 * sec, 2.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 10 * sec, 10 * sec, 2.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 12 * sec, 9 * sec, 2.0));
  EXPECT_TRUE(fresh(true, 10 * sec, 12 * sec, 10 * sec - 50000000, 2.0));
  EXPECT_FALSE(fresh(true, 10 * sec, 12 * sec, 10 * sec,
      std::numeric_limits<double>::quiet_NaN()));
}
