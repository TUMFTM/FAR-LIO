// Copyright 2026 Technical University of Munich.
// SPDX-License-Identifier: Apache-2.0
#include "tum_turbo_base/pipeline.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>
#include <vector>

namespace
{

// Every index of every call runs exactly once, and only during its own call.
TEST(WorkerPool, EveryIndexOnceAndOnlyInItsCall)
{
  tum_turbo::WorkerPool pool(7U, "test_pool");
  std::vector<std::atomic<int>> runs(64);
  std::atomic<int> call{0};
  for (int iteration = 0; iteration < 20000; ++iteration) {
    const unsigned count = 1U + static_cast<unsigned>(iteration % 40);
    for (auto & run : runs) run.store(0);
    call.store(iteration);
    pool.Run(count, [&](unsigned index) {
      ASSERT_EQ(call.load(), iteration);
      runs[index].fetch_add(1);
    });
    for (unsigned index = 0; index < runs.size(); ++index) {
      ASSERT_EQ(runs[index].load(), index < count ? 1 : 0) << "call " << iteration << " index " << index;
    }
  }
}

// Helpers that sleep between frames (longer than their spin) still take part, and a call never
// waits for a helper that has not woken: the caller alone can finish it.
TEST(WorkerPool, CallerFinishesWithoutSleepingHelpers)
{
  tum_turbo::WorkerPool pool(3U, "test_pool", 0U);
  for (int frame = 0; frame < 50; ++frame) {
    std::this_thread::sleep_for(std::chrono::microseconds(200));
    std::atomic<unsigned> sum{0};
    pool.Run(100U, [&](unsigned index) { sum.fetch_add(index); });
    ASSERT_EQ(sum.load(), 4950U);
  }
}

TEST(WorkerPool, NoHelpersRunsOnTheCaller)
{
  tum_turbo::WorkerPool pool(0U, "test_pool");
  const auto caller = std::this_thread::get_id();
  unsigned runs = 0;
  pool.Run(5U, [&](unsigned) {
    EXPECT_EQ(std::this_thread::get_id(), caller);
    ++runs;
  });
  EXPECT_EQ(runs, 5U);
}

// The function-pointer form used by the C-style pools (DOGM, ground filter).
TEST(WorkerPool, FunctionPointerTask)
{
  tum_turbo::WorkerPool pool(2U, "test_pool");
  std::vector<std::atomic<int>> runs(9);
  pool.Run(
    9U, [](void * context, unsigned index) { (*static_cast<std::vector<std::atomic<int>> *>(context))[index]++; },
    &runs);
  for (auto & run : runs) EXPECT_EQ(run.load(), 1);
}

// Two caller threads share one pool: a call that finds it busy runs inline, every index runs once.
TEST(WorkerPool, ConcurrentCallersShareOnePool)
{
  tum_turbo::WorkerPool pool(3U, "test_pool");
  constexpr int CALL_COUNT = 2000;
  std::atomic<long long> sums[2] = {0, 0};
  auto caller = [&](int caller_index) {
    for (int call = 0; call < CALL_COUNT; ++call) {
      pool.Run(32U, [&](unsigned index) { sums[caller_index].fetch_add(index); });
    }
  };
  std::thread first(caller, 0);
  std::thread second(caller, 1);
  first.join();
  second.join();
  EXPECT_EQ(sums[0].load(), 496LL * CALL_COUNT);
  EXPECT_EQ(sums[1].load(), 496LL * CALL_COUNT);
}

// A Run() from inside a task runs inline on that thread.
TEST(WorkerPool, NestedRunRunsInline)
{
  tum_turbo::WorkerPool pool(3U, "test_pool");
  std::atomic<int> inner_runs{0};
  pool.Run(8U, [&](unsigned) {
    const auto thread = std::this_thread::get_id();
    pool.Run(4U, [&](unsigned) {
      EXPECT_EQ(std::this_thread::get_id(), thread);
      inner_runs.fetch_add(1);
    });
  });
  EXPECT_EQ(inner_runs.load(), 32);
}

}  // namespace
