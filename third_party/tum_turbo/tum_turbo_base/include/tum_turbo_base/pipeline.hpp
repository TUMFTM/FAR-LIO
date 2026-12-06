#pragma once
// Thread hand-off primitives that keep a node's algorithm off the ROS executor: subscription
// callbacks only Put() into a slot, a dedicated algorithm thread Take()s and computes, and a
// publisher thread does every publish(). No side ever waits for the other's work, so DDS,
// serialization or a slow subscriber cannot stall the algorithm. ROS-free; used by the
// tum_turbo nodes (lidar merge, bloom filter, ground filter) and the DOGM node.

#include <pthread.h>

#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace tum_turbo
{

/**
 * @brief Single-value mailbox between two threads; an unread value is replaced by the newer one.
 *
 * Latest-only on purpose: a perception stage that falls behind must skip to the newest frame
 * instead of working through a backlog (queue depth 1 end to end).
 */
template <typename T>
class LatestSlot
{
public:
  /** @return true when an unread value was dropped. */
  bool Put(T value)
  {
    bool dropped = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      dropped = value_.has_value();
      value_ = std::move(value);
      if (dropped) ++dropped_count_;
    }
    condition_.notify_one();
    return dropped;
  }

  /** @brief Blocks until a value is available; empty after Stop(). */
  std::optional<T> Take()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait(lock, [this] { return value_.has_value() || stopped_; });
    return TakeLocked();
  }

  /** @brief Wakes every waiting Take(); later calls return empty at once. */
  void Stop()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
    }
    condition_.notify_all();
  }

  /** @brief Number of values replaced before they were taken, since construction. */
  unsigned long long DroppedCount()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return dropped_count_;
  }

private:
  std::optional<T> TakeLocked()
  {
    if (stopped_ || !value_.has_value()) return std::nullopt;
    std::optional<T> value = std::move(value_);
    value_.reset();
    return value;
  }

  std::mutex mutex_;
  std::condition_variable condition_;
  std::optional<T> value_;
  bool stopped_ = false;
  unsigned long long dropped_count_ = 0;
};

/**
 * @brief Unbounded FIFO from several producer threads to one consumer, with a timed wait.
 *
 * The lidar merge thread uses it to receive every lidar's processed cloud (none may be dropped,
 * each belongs to a sweep) while sleeping until the sweep deadline.
 */
template <typename T>
class WorkQueue
{
public:
  void Push(T value)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      items_.push_back(std::move(value));
    }
    condition_.notify_one();
  }

  /** @brief Waits until an item arrives, the deadline passes (empty result) or Stop(). */
  template <typename Clock, typename Duration>
  std::optional<T> PopUntil(const std::chrono::time_point<Clock, Duration> & deadline)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait_until(lock, deadline, [this] { return !items_.empty() || stopped_; });
    return PopLocked();
  }

  /** @brief Waits without a deadline. */
  std::optional<T> Pop()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait(lock, [this] { return !items_.empty() || stopped_; });
    return PopLocked();
  }

  void Stop()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
    }
    condition_.notify_all();
  }

  bool Stopped()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return stopped_;
  }

private:
  std::optional<T> PopLocked()
  {
    if (stopped_ || items_.empty()) return std::nullopt;
    std::optional<T> value = std::move(items_.front());
    items_.pop_front();
    return value;
  }

  std::mutex mutex_;
  std::condition_variable condition_;
  std::deque<T> items_;
  bool stopped_ = false;
};

/**
 * @brief Names the calling thread (at most 15 characters, kernel limit), as shown by top -H or
 * pidstat -t. Called first thing inside each algorithm and publisher thread.
 */
inline void NameCurrentThread(const std::string & name)
{
  pthread_setname_np(pthread_self(), name.substr(0, 15).c_str());
}

/**
 * @brief Three reusable instances of T between one writer and one reader thread, latest wins.
 *
 * The writer fills Back() and Submit()s it; the reader Acquire()s the newest submitted instance and
 * owns it until its next Acquire(). Nothing is allocated or copied per frame: messages that leave
 * the process (published by const reference from a publisher without intra-process) keep their
 * vector capacity across frames. A submitted instance the reader never took is overwritten.
 */
template <typename T>
class TripleBuffer
{
public:
  /** @brief The instance the writer fills next; only the writer may touch it. */
  T & Back() { return slots_[back_]; }

  /** @brief Hands Back() to the reader and gives the writer the instance it replaced. */
  void Submit()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::swap(back_, ready_);
      fresh_ = true;
    }
    condition_.notify_one();
  }

  /** @brief Blocks for a newly submitted instance; nullptr after Stop(). */
  T * Acquire()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait(lock, [this] { return fresh_ || stopped_; });
    if (stopped_) return nullptr;
    std::swap(front_, ready_);
    fresh_ = false;
    return &slots_[front_];
  }

  void Stop()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
    }
    condition_.notify_all();
  }

  /** @brief All three instances, for reserving capacity before the threads start. */
  std::array<T, 3> & Slots() { return slots_; }

private:
  std::array<T, 3> slots_{};
  int back_ = 0;
  int ready_ = 1;
  int front_ = 2;
  bool fresh_ = false;
  bool stopped_ = false;
  std::mutex mutex_;
  std::condition_variable condition_;
};

/**
 * @brief Fixed set of threads that run task(index) for index in [0, count), the caller included.
 *
 * Used where one frame splits into independent parts (the lidars of a sweep, the shares of a ground
 * filter or DOGM phase). Threads are created once; a Run() costs at most a wake-up.
 *
 * Built for a loaded machine (the car runs at about 1.6 runnable threads per core): completion
 * counts finished indices, not threads. Every running thread, the caller first, claims the next
 * index from one atomic word that also carries the call's epoch and index count, so a helper the
 * scheduler has not woken yet (or that wakes after the call is over) takes nothing and holds up
 * nobody; its indices are run by the threads that are on a core. With a fork-join that waited for
 * every helper, each phase cost a scheduler slice per sleeping helper (DOGM 121 ms instead of 9 ms
 * per frame under load). Which thread runs an index changes nothing: task(index) sees the same
 * index range as before, so per-index scratch and the results stay identical.
 *
 * Between calls the helpers spin for spin_us before they sleep, so the phases of one frame, which
 * follow each other within microseconds, do not each need a wake-up.
 *
 * One pool may be shared by several modules: a Run() that finds the pool busy (another caller thread,
 * or a call from inside a task) runs all its indices on its own thread instead of waiting.
 */
class WorkerPool
{
public:
  /** @param helpers threads besides the caller; spin_us busy wait for the next call before sleeping */
  WorkerPool(unsigned helpers, const std::string & name, unsigned spin_us = 20)
  : spin_(std::chrono::microseconds(spin_us))
  {
    for (unsigned helper = 0; helper < helpers; ++helper) {
      threads_.emplace_back([this, name, helper] {
        NameCurrentThread(name + std::to_string(helper));
        Loop();
      });
    }
  }

  ~WorkerPool()
  {
    stopping_.store(true, std::memory_order_release);
    epoch_.fetch_add(1U, std::memory_order_release);
    epoch_.notify_all();
    for (auto & thread : threads_) thread.join();
  }

  WorkerPool(const WorkerPool &) = delete;
  WorkerPool & operator=(const WorkerPool &) = delete;

  unsigned Helpers() const { return static_cast<unsigned>(threads_.size()); }

  /**
   * @brief Runs task(context, index) once for every index in [0, count) and returns when all are
   * done. A call that finds the pool busy runs every index on the calling thread.
   */
  void Run(unsigned count, void (*task)(void * context, unsigned index), void * context)
  {
    if (count == 0U) return;
    if (threads_.empty() || count == 1U || busy_.exchange(true, std::memory_order_acquire)) {
      for (unsigned index = 0; index < count; ++index) task(context, index);
      return;
    }
    assert(count <= 0xffffU);
    task_ = task;
    context_ = context;
    done_.store(0U, std::memory_order_relaxed);
    const std::uint32_t epoch = static_cast<std::uint32_t>(epoch_.load(std::memory_order_relaxed)) + 1U;
    // Release: the task, its context and the reset done count are visible to every claimer.
    claim_.store(Pack(epoch, count, 0U), std::memory_order_release);
    // seq_cst store and load pair with Loop(): a helper either sees this epoch or is counted as sleeping
    epoch_.store(epoch, std::memory_order_seq_cst);
    if (sleeping_helpers_.load(std::memory_order_seq_cst) != 0U) epoch_.notify_all();
    Work(epoch);
    // Spin a little for the indices still running on helpers, then sleep until the last one ends.
    const auto spin_end = std::chrono::steady_clock::now() + spin_;
    std::uint32_t done = done_.load(std::memory_order_acquire);
    while (done != count && std::chrono::steady_clock::now() < spin_end) {
      for (int pause = 0; pause < 32 && done != count; ++pause) {
        Pause();
        done = done_.load(std::memory_order_acquire);
      }
    }
    while (done != count) {
      done_.wait(done, std::memory_order_acquire);
      done = done_.load(std::memory_order_acquire);
    }
    busy_.store(false, std::memory_order_release);
  }

  /** @brief Same for any callable task(index). */
  template <typename Task>
  void Run(unsigned count, Task && task)
  {
    using Callable = std::remove_reference_t<Task>;
    Run(
      count, [](void * context, unsigned index) { (*static_cast<Callable *>(context))(index); },
      const_cast<void *>(static_cast<const void *>(&task)));
  }

private:
  // claim_ = epoch (32 bits) | index count (16) | next index (16): one CAS decides that an index of
  // this very call is still free, so a late helper can never take an index of a later call.
  static std::uint64_t Pack(std::uint32_t epoch, unsigned count, unsigned next)
  {
    return (static_cast<std::uint64_t>(epoch) << 32U) | (static_cast<std::uint64_t>(count & 0xffffU) << 16U) |
           (next & 0xffffU);
  }

  static void Pause()
  {
#if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
  }

  void Work(std::uint32_t epoch)
  {
    std::uint64_t word = claim_.load(std::memory_order_acquire);
    while (true) {
      const unsigned count = static_cast<unsigned>((word >> 16U) & 0xffffU);
      const unsigned index = static_cast<unsigned>(word & 0xffffU);
      if (static_cast<std::uint32_t>(word >> 32U) != epoch || index >= count) return;
      if (!claim_.compare_exchange_weak(word, word + 1U, std::memory_order_acq_rel, std::memory_order_acquire)) {
        continue;
      }
      // The call cannot end before this index is done, so task_ and context_ are still its own.
      task_(context_, index);
      if (done_.fetch_add(1U, std::memory_order_acq_rel) + 1U == count) done_.notify_one();
      word = claim_.load(std::memory_order_acquire);
    }
  }

  void Loop()
  {
    std::uint64_t seen = 0;
    while (true) {
      std::uint64_t epoch = epoch_.load(std::memory_order_acquire);
      const auto spin_end = std::chrono::steady_clock::now() + spin_;
      while (epoch == seen && std::chrono::steady_clock::now() < spin_end) {
        for (int pause = 0; pause < 32 && epoch == seen; ++pause) {
          Pause();
          epoch = epoch_.load(std::memory_order_acquire);
        }
      }
      if (epoch == seen) {
        sleeping_helpers_.fetch_add(1U, std::memory_order_seq_cst);
        epoch = epoch_.load(std::memory_order_seq_cst);
        while (epoch == seen) {
          epoch_.wait(seen, std::memory_order_acquire);
          epoch = epoch_.load(std::memory_order_acquire);
        }
        sleeping_helpers_.fetch_sub(1U, std::memory_order_relaxed);
      }
      if (stopping_.load(std::memory_order_acquire)) return;
      seen = epoch;
      Work(static_cast<std::uint32_t>(epoch));
    }
  }

  static constexpr std::size_t CACHE_LINE_BYTES = 64U;

  std::vector<std::thread> threads_;
  std::chrono::microseconds spin_;
  // Written by the caller once per Run(), read by every claimer: kept off the atomics' lines.
  alignas(CACHE_LINE_BYTES) void (*task_)(void *, unsigned) = nullptr;
  void * context_ = nullptr;
  alignas(CACHE_LINE_BYTES) std::atomic<std::uint64_t> epoch_{0};
  alignas(CACHE_LINE_BYTES) std::atomic<std::uint64_t> claim_{0};
  alignas(CACHE_LINE_BYTES) std::atomic<std::uint32_t> done_{0};
  alignas(CACHE_LINE_BYTES) std::atomic<std::uint32_t> sleeping_helpers_{0};
  alignas(CACHE_LINE_BYTES) std::atomic<bool> stopping_{false};
  alignas(CACHE_LINE_BYTES) std::atomic<bool> busy_{false};
};

static_assert(alignof(WorkerPool) == 64U, "WorkerPool atomics sit on their own cache lines");
static_assert(sizeof(WorkerPool) % 64U == 0U, "WorkerPool ends on a cache line boundary");

}  // namespace tum_turbo
