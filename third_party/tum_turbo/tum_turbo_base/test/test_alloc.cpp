// Copyright 2026 Technical University of Munich.
// SPDX-License-Identifier: Apache-2.0
// alloc.hpp: cache-line alignment of every push, the two-pass sizing against a real arena block, huge-page blocks.
#include "tum_turbo_base/alloc.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace
{

struct Layout
{
  f32 * heights_m;
  u8 * flags;
  u64 * keys;
  s16 * offsets;
};

// The same pushes for the sizing pass (arena == nullptr) and the commit pass.
void LayoutPush(memory_arena * arena, uptr * total_bytes, uptr count, Layout * layout)
{
  if (arena == nullptr) {
    ArenaMeasurePush<f32>(total_bytes, count);
    ArenaMeasurePush<u8>(total_bytes, count + 3U);
    ArenaMeasurePush<u64>(total_bytes, count / 2U + 1U);
    ArenaMeasurePush<s16>(total_bytes, 7U, 16U);
    return;
  }
  layout->heights_m = PushArray(arena, count, f32);
  layout->flags = PushArray(arena, count + 3U, u8);
  layout->keys = PushArray(arena, count / 2U + 1U, u64);
  layout->offsets = static_cast<s16 *>(ArenaPushSize(arena, 7U * sizeof(s16), 16U));
}

TEST(Alloc, PushesAreCacheLineAligned)
{
  memory_arena arena;
  ArenaInit(&arena, Kilobytes(64));
  for (uptr count = 1U; count < 40U; ++count) {
    const uptr address = reinterpret_cast<uptr>(PushArray(&arena, count, u8));
    EXPECT_EQ(address % CACHE_LINE_BYTES, 0U) << "count " << count;
  }
  ArenaClear(&arena);
}

TEST(Alloc, MeasureMatchesCommittedBlock)
{
  for (const uptr count : {uptr{1}, uptr{7}, uptr{63}, uptr{64}, uptr{1000}}) {
    uptr total_bytes = 0U;
    LayoutPush(nullptr, &total_bytes, count, nullptr);
    void * memory = nullptr;
    ASSERT_EQ(posix_memalign(&memory, CACHE_LINE_BYTES, total_bytes), 0);
    memory_arena arena;
    ArenaInitWithBlock(&arena, memory, total_bytes);
    Layout layout{};
    LayoutPush(&arena, nullptr, count, &layout);
    // every push fits the measured block exactly: no second block was taken
    EXPECT_EQ(arena.CurrentBlock->Base, memory);
    EXPECT_EQ(arena.CurrentBlock->Used, total_bytes) << "count " << count;
    EXPECT_EQ(reinterpret_cast<uptr>(layout.keys) % CACHE_LINE_BYTES, 0U);
    ArenaClear(&arena);
    free(memory);
  }
}

TEST(Alloc, HugeBlocksStartOnHugePages)
{
  memory_arena arena;
  ArenaInit(&arena, Megabytes(1));
  const u8 * small = PushArray(&arena, 100U, u8);
  const u8 * large = PushArray(&arena, HUGE_PAGE_BYTES + 1U, u8);
  EXPECT_EQ(reinterpret_cast<uptr>(small) % CACHE_LINE_BYTES, 0U);
  EXPECT_EQ(reinterpret_cast<uptr>(large) % HUGE_PAGE_BYTES, 0U);
  std::vector<u8> copy(HUGE_PAGE_BYTES + 1U, 5U);
  memcpy(const_cast<u8 *>(large), copy.data(), copy.size());
  EXPECT_EQ(large[HUGE_PAGE_BYTES], 5U);
  ArenaClear(&arena);
}

}  // namespace
