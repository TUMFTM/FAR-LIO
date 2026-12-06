#pragma once

#include "tum_turbo_base/types.hpp"

#include <algorithm>
#include <array>
#include <stdio.h>
#include <sys/time.h>
#include <x86intrin.h>

static inline u64 ReadCPUTimer() {
  return __rdtsc();
}

/**
 * @brief Read the CPU timestamp counter before a measured region.
 * @return Serialized timestamp-counter value in CPU ticks.
 * @note Thread-safety: safe; the caller must keep both readings on one logical CPU.
 */
static inline u64 ReadCPUTimerStart() {
  _mm_lfence();
  return __rdtsc();
}

/**
 * @brief Read the CPU timestamp counter after a measured region.
 * @return Serialized timestamp-counter value in CPU ticks.
 * @note Thread-safety: safe; the caller must keep both readings on one logical CPU.
 */
static inline u64 ReadCPUTimerEnd() {
  unsigned int auxiliary = 0;
  const u64 result = __rdtscp(&auxiliary);
  _mm_lfence();
  return result;
}

/**
 * @brief Fixed-capacity timing samples for allocation-free interval statistics.
 * @tparam Capacity Maximum number of retained samples.
 * @note Samples beyond Capacity are counted as dropped and do not affect summaries.
 * @note Thread-safety: none; one writer owns each instance.
 */
template <uptr Capacity>
struct fixed_timing_samples {
  static_assert(Capacity > 0);

  std::array<u64, Capacity> Values{};
  uptr Count{0};
  u64 Dropped{0};

  /** @brief Retain one duration expressed in CPU ticks. */
  void Add(u64 ticks) {
    if (Count < Capacity) Values[Count++] = ticks;
    else ++Dropped;
  }

  /** @brief Remove all retained samples and reset the dropped count. */
  void Clear() {
    Count = 0;
    Dropped = 0;
  }

  /** @return Arithmetic mean in CPU ticks, or zero when empty. Complexity O(n). */
  [[nodiscard]] u64 Mean() const {
    u64 total = 0;
    for (uptr index = 0; index < Count; ++index) total += Values[index];
    return Count ? total / Count : 0;
  }

  /** @return Maximum duration in CPU ticks, or zero when empty. Complexity O(n). */
  [[nodiscard]] u64 Maximum() const {
    u64 maximum = 0;
    for (uptr index = 0; index < Count; ++index) maximum = std::max(maximum, Values[index]);
    return maximum;
  }

  /**
   * @brief Calculate a nearest-rank percentile without modifying retained samples.
   * @param numerator Quantile numerator.
   * @param denominator Quantile denominator; must be non-zero and numerator <= denominator.
   * @return Duration in CPU ticks, or zero when empty.
   * @complexity O(n log n), using Capacity * sizeof(u64) bytes of stack storage.
   */
  [[nodiscard]] u64 Percentile(uptr numerator, uptr denominator) const {
    Assert(denominator != 0 && numerator <= denominator);
    if (Count == 0) return 0;
    std::array<u64, Capacity> ordered{};
    std::copy_n(Values.begin(), Count, ordered.begin());
    std::sort(ordered.begin(), ordered.begin() + Count);
    const uptr index = ((Count - 1) * numerator) / denominator;
    return ordered[index];
  }
};

static inline u64 ReadOSTimer() {
  timeval current_time{};
  gettimeofday(&current_time, 0);
  return 1000000ULL * (u64)current_time.tv_sec + (u64)current_time.tv_usec;
}

static inline u64 EstimateCPUTimerFrequency() {
  const u64 OS_TIMER_FREQUENCY = 1000000ULL;
  const u64 WAIT_TICKS = OS_TIMER_FREQUENCY / 10ULL;
  const u64 cpu_start = ReadCPUTimer();
  const u64 os_start = ReadOSTimer();
  u64 os_elapsed = 0;
  while (os_elapsed < WAIT_TICKS) {
    os_elapsed = ReadOSTimer() - os_start;
  }
  return (ReadCPUTimer() - cpu_start) * OS_TIMER_FREQUENCY / os_elapsed;
}

#ifndef PROFILER
#define PROFILER 0
#endif

#if PROFILER
struct profile_anchor {
  u64 ExclusiveTicks;
  u64 InclusiveTicks;
  u64 HitCount;
  u64 ByteCount;
  const char* Label;
};

inline profile_anchor GlobalProfileAnchors[256];
inline u32 GlobalProfileParent = 0;

struct profile_block {
  profile_block(const char* label, u32 anchor_index, u64 byte_count)
      : ParentIndex(GlobalProfileParent), AnchorIndex(anchor_index), StartTicks(ReadCPUTimer()) {
    profile_anchor* anchor = GlobalProfileAnchors + AnchorIndex;
    PreviousInclusiveTicks = anchor->InclusiveTicks;
    anchor->ByteCount += byte_count;
    anchor->Label = label;
    GlobalProfileParent = AnchorIndex;
  }

  ~profile_block() {
    const u64 elapsed_ticks = ReadCPUTimer() - StartTicks;
    profile_anchor* parent = GlobalProfileAnchors + ParentIndex;
    profile_anchor* anchor = GlobalProfileAnchors + AnchorIndex;
    parent->ExclusiveTicks -= elapsed_ticks;
    anchor->ExclusiveTicks += elapsed_ticks;
    anchor->InclusiveTicks = PreviousInclusiveTicks + elapsed_ticks;
    ++anchor->HitCount;
    GlobalProfileParent = ParentIndex;
  }

  u64 PreviousInclusiveTicks;
  u64 StartTicks;
  u32 ParentIndex;
  u32 AnchorIndex;
};

#define TIMER_CONCATENATE2(First, Second) First##Second
#define TIMER_CONCATENATE(First, Second) TIMER_CONCATENATE2(First, Second)
#define TimeBandwidth(Label, ByteCount) profile_block TIMER_CONCATENATE(ProfileBlock, __LINE__)(Label, __COUNTER__ + 1, ByteCount)
#else
#define TimeBandwidth(...)
#endif

#define TimeBlock(Label) TimeBandwidth(Label, 0)
#define TimeFunction TimeBlock(__func__)
