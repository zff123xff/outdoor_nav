#include <gtest/gtest.h>
#include "teb_local_planner/latest_visual_batch.h"
#include <future>
#include <thread>
#include <memory>
using teb_local_planner::LatestVisualBatch;

TEST(LatestVisualBatch, ReplacementAndClose)
{
  LatestVisualBatch<std::unique_ptr<int>> q;
  EXPECT_FALSE(q.submit(std::make_unique<int>(0)));
  q.open();
  EXPECT_TRUE(q.submit(std::make_unique<int>(1)));
  EXPECT_TRUE(q.submit(std::make_unique<int>(2)));
  std::unique_ptr<int> out;
  std::size_t replaced=0;
  ASSERT_TRUE(q.waitTake(out,replaced));
  EXPECT_EQ(*out,2);
  EXPECT_EQ(replaced,1u);
  EXPECT_TRUE(q.submit(std::make_unique<int>(3)));
  q.close(true);
  ASSERT_TRUE(q.waitTake(out,replaced));
  EXPECT_EQ(*out,3);
  EXPECT_FALSE(q.waitTake(out,replaced));
  q.open();
  q.submit(std::make_unique<int>(4));
  q.close(false);
  EXPECT_FALSE(q.waitTake(out,replaced));
}

TEST(LatestVisualBatch, ProducerDoesNotWaitForBlockedConsumer)
{
  LatestVisualBatch<int> q;
  q.open();
  std::promise<void> entered, release;
  auto ready=entered.get_future();
  auto unblock=release.get_future();
  q.submit(1);
  int first=-1, last=-1;
  std::size_t replaced=0;
  std::thread worker([&] {
    if (q.waitTake(first,replaced)) {
      entered.set_value();
      unblock.wait();
      q.waitTake(last,replaced);
    }
  });
  ready.wait();
  for (int i=2;i<=1000;++i) EXPECT_TRUE(q.submit(i));
  q.close(true);
  release.set_value();
  worker.join();
  EXPECT_EQ(first,1);
  EXPECT_EQ(last,1000);
  EXPECT_EQ(replaced,998u);
}

TEST(LatestVisualBatch, CloseWakesEmptyConsumer)
{
  LatestVisualBatch<int> q;
  q.open();
  std::thread worker([&]{int out=0; std::size_t n=0; EXPECT_FALSE(q.waitTake(out,n));});
  q.close(false);
  worker.join();
}
