/**
 * @file turbo_voxel_store.hpp
 * @brief Brick-indexed voxel point store of TurboVoxelHashMap: hash of 4x4x4 bricks, AoSoA-8 point chunks.
 */
#pragma once

#include <tum_turbo_base/alloc.hpp>
#include <tum_turbo_base/morton.hpp>
#include <tum_turbo_base/pipeline.hpp>
#include <tum_turbo_base/simd.hpp>
#include <tum_turbo_base/types.hpp>

#include <algorithm>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstring>

namespace tam::core::state::turbo
{
// ---- structural constants ----

constexpr s32 BRICK_SIDE_SHIFT = 2;
constexpr s32 BRICK_LOCAL_MASK = 3;
constexpr u32 BRICK_VOXEL_COUNT = 64U;
constexpr u32 CHUNK_POINT_COUNT = 8U;
constexpr u32 CHUNK_POINT_SHIFT = 3U;
constexpr u32 VOXEL_CHUNK_COUNT_MAX = 6U;
constexpr u32 VOXEL_POINT_COUNT_MAX = VOXEL_CHUNK_COUNT_MAX * CHUNK_POINT_COUNT;
constexpr u32 NEIGHBOR_COUNT_MAX = 16U;
constexpr u32 NEIGHBORHOOD_VOXEL_COUNT = 27U;
constexpr u32 INVALID_INDEX = 0xFFFFFFFFU;
constexpr u32 UNKNOWN_INDEX = 0xFFFFFFFEU;
constexpr u64 EMPTY_BRICK_KEY = ~0ULL;
constexpr u32 BRICK_KEY_FIELD_BITS = 21U;
constexpr u64 BRICK_KEY_FIELD_MASK = (1ULL << BRICK_KEY_FIELD_BITS) - 1ULL;
constexpr u64 BRICK_HASH_MULTIPLIER = 0x9E3779B97F4A7C15ULL;
/// Unused chunk lanes hold this coordinate: their squared distance is +inf, never a candidate.
constexpr f32 CHUNK_PAD_COORDINATE = 1.0e30F;
/// Voxel box lower bounds are scaled by this before pruning to absorb f32 rounding.
constexpr f32 PRUNE_BOUND_SCALE = 0.99999F;
constexpr f32 FROBENIUS_LAMBDA = 1.0e-3F;
/// Max |entry| of a covariance treated as zero (Eigen isZero(1e-6) of FAR-LIO's GICPFactor).
constexpr f32 COVARIANCE_ZERO_THRESHOLD = 1.0e-6F;
/// Insertion buckets = brick table stripes, selected by the top hash bits of the brick key.
constexpr u32 INSERT_BUCKET_SHIFT = 6U;
constexpr u32 INSERT_BUCKET_COUNT = 1U << INSERT_BUCKET_SHIFT;
/// Sub-buckets order the points of one bucket so that each brick's points are consecutive.
constexpr u32 INSERT_SUB_BUCKET_SHIFT = 6U;
constexpr u32 INSERT_SUB_BUCKET_COUNT = 1U << INSERT_SUB_BUCKET_SHIFT;
constexpr u32 INSERT_TASK_POINT_COUNT = 2048U;
constexpr u32 INDEX_BLOCK_CAPACITY = 16U;
constexpr u32 INDEX_POOL_CAS_ATTEMPT_MAX = 1U << 16U;
/// Brick AABB distance classification margin [m]; covers f32 rounding of stored positions.
constexpr f64 BRICK_DISTANCE_MARGIN_M = 1.0e-2;

static_assert(CHUNK_POINT_COUNT == (1U << CHUNK_POINT_SHIFT), "chunk is a power of two");
static_assert(CHUNK_POINT_COUNT % LANES == 0U, "chunk holds whole SIMD batches");
static_assert(NEIGHBOR_COUNT_MAX <= 32U, "neighbor slot bitmasks fit u32");
static_assert(INSERT_TASK_POINT_COUNT % 8U == 0U, "insertion tasks hold whole SIMD batches");

// ---- storage records ----

/// One linear-probing slot of the brick table.
struct BrickSlot
{
  u64 key;           ///< packed brick coordinates, EMPTY_BRICK_KEY when free
  u32 brick_index;   ///< index into VoxelStore::bricks
  u32 reserved;
};
static_assert(sizeof(BrickSlot) == 16U, "four slots per cache line");

/// 4x4x4 voxel brick; bit (lz << 4) | (ly << 2) | lx of occupancy is voxel (lx, ly, lz).
struct Brick
{
  u64 occupancy;
  u64 key;
  u32 point_count;   ///< points stored in all voxels of the brick
  u32 reserved;
  u32 voxel_index[BRICK_VOXEL_COUNT];
};
static_assert(sizeof(Brick) == 280U, "brick record size");

/// Voxel of up to VOXEL_POINT_COUNT_MAX points in chunks of CHUNK_POINT_COUNT.
struct Voxel
{
  u32 chunk_index[VOXEL_CHUNK_COUNT_MAX];
  u32 brick_index;   ///< INVALID_INDEX when the voxel record is free
  u16 point_count;
  u8 local_index;    ///< bit index inside the brick
  u8 reserved;
};
static_assert(sizeof(Voxel) == 32U, "two voxels per cache line");

/// Positions of eight points (SoA); pad lanes hold CHUNK_PAD_COORDINATE.
struct alignas(64) PositionChunk
{
  f32 x[CHUNK_POINT_COUNT];
  f32 y[CHUNK_POINT_COUNT];
  f32 z[CHUNK_POINT_COUNT];
  f32 reserved[CHUNK_POINT_COUNT];
};
static_assert(sizeof(PositionChunk) == 128U, "two cache lines");

/// Unique entries of eight symmetric 3x3 covariances (SoA); all zero means no covariance.
struct alignas(64) CovarianceChunk
{
  f32 xx[CHUNK_POINT_COUNT];
  f32 xy[CHUNK_POINT_COUNT];
  f32 xz[CHUNK_POINT_COUNT];
  f32 yy[CHUNK_POINT_COUNT];
  f32 yz[CHUNK_POINT_COUNT];
  f32 zz[CHUNK_POINT_COUNT];
};
static_assert(sizeof(CovarianceChunk) == 192U, "three cache lines");

enum class CovarianceRegularization : u8 { SVD = 0, FROBENIUS = 1, MIN_EIGENVALUE = 2 };

/// Fixed capacities of one store; slot_count must be a power of two.
struct VoxelStoreCapacity
{
  u32 point_count_max;   ///< points accepted by one insertion call
  u32 voxel_count_max;
  u32 chunk_count_max;
  u32 brick_count_max;
  u32 slot_count;
  u64 prefault_bytes_max;  ///< bytes touched at init; the rest faults on first use
};

/// Per-point voxel capacity rule of FAR-LIO's add_points (fixed or AdaptiveMapDensity).
struct VoxelDensityRule
{
  f32 origin_x;
  f32 origin_y;
  f32 origin_z;
  f32 range_m;
  f32 max_points_scale;
  s16 max_points;
  s16 min_points;
  bool adaptive;
};

/// Input point after transform and key computation, ordered by insertion bucket.
struct StagedPoint
{
  u64 brick_key;
  f32 x;
  f32 y;
  f32 z;
  u32 hash_high;     ///< top 32 bits of the brick hash: bucket, then sub-bucket
  u32 local_index;   ///< voxel bit inside the brick
  u32 reserved;
};
static_assert(sizeof(StagedPoint) == 32U, "two staged points per cache line");

/// Up to INDEX_BLOCK_CAPACITY record indices claimed by one bucket from a shared pool.
struct IndexBlock
{
  u32 index[INDEX_BLOCK_CAPACITY];
  u32 count;
};

/// Per-bucket insertion state; one bucket is owned by one task, its stripe by that bucket.
struct alignas(64) InsertBucket
{
  IndexBlock brick_block;
  IndexBlock voxel_block;
  IndexBlock chunk_block;
  u32 begin_index;          ///< first point of the bucket in the bucket-major order
  u32 end_index;
  u32 accepted_count;       ///< refs written at new_point_refs[begin_index ...]
  u32 new_brick_count;
  u32 new_voxel_count;
  u32 dropped_count;
};
static_assert(sizeof(InsertBucket) % 64U == 0U, "buckets never share cache lines");

/// Live brick in spatial (Morton) order with its first point offset.
struct BrickOrderEntry
{
  u64 morton;
  u32 brick_index;
  u32 point_offset;
};
static_assert(sizeof(BrickOrderEntry) == 16U, "brick order entry size");

/// Brick-hashed voxel store with free lists; immovable, owned by TurboVoxelHashMap.
struct VoxelStore
{
  memory_arena arena;
  BrickSlot * slots;
  Brick * bricks;
  Voxel * voxels;
  PositionChunk * positions;
  CovarianceChunk * covariances;
  u32 * brick_free_list;
  u32 * voxel_free_list;
  u32 * chunk_free_list;
  u32 * new_point_refs;       ///< refs (chunk << 3 | lane) of points accepted by the last insertion
  StagedPoint * staged_points;    ///< insertion scratch in input order, then in sub-bucket order
  StagedPoint * sorted_points;    ///< insertion scratch in bucket-major order
  u32 * task_bucket_offsets;      ///< [task][bucket] counts, then scatter offsets
  InsertBucket * buckets;         ///< [INSERT_BUCKET_COUNT]
  BrickOrderEntry * brick_order;  ///< [brick_count_max]
  VoxelStoreCapacity capacity;
  f64 voxel_size_m;
  u64 live_point_count;
  u64 dropped_point_count;    ///< points rejected because a capacity was exhausted
  u32 slot_mask;
  u32 slot_shift;
  u32 stripe_mask;            ///< slots per stripe - 1
  u32 insert_task_count_max;
  u32 brick_order_count;
  u32 brick_high_water;
  u32 voxel_high_water;
  u32 chunk_high_water;
  u32 brick_free_count;
  u32 voxel_free_count;
  u32 chunk_free_count;
  u32 live_brick_count;
  u32 live_voxel_count;
  u32 new_point_count;
  f32 voxel_size_f32;
  /// d2 < threshold  <=>  (double)sqrtf(d2) < resolution, FAR-LIO's duplicate test.
  f32 duplicate_distance_squared_threshold;
  bool initialized;
};

/// SoA destination of per-point positions and covariances (registration source), indexed like new_point_refs.
struct PointSink
{
  f32 * x;
  f32 * y;
  f32 * z;
  f32 * covariance[6];
  u32 capacity;
};

// ---- small helpers ----

inline s32 voxel_coordinate_from_position(const f32 position_m, const f64 voxel_size_m)
{
  return static_cast<s32>(std::floor(static_cast<f64>(position_m) / voxel_size_m));
}

inline u64 brick_key_pack(const s32 brick_x, const s32 brick_y, const s32 brick_z)
{
  return (static_cast<u64>(static_cast<u32>(brick_x)) & BRICK_KEY_FIELD_MASK) |
         ((static_cast<u64>(static_cast<u32>(brick_y)) & BRICK_KEY_FIELD_MASK) << BRICK_KEY_FIELD_BITS) |
         ((static_cast<u64>(static_cast<u32>(brick_z)) & BRICK_KEY_FIELD_MASK) << (2U * BRICK_KEY_FIELD_BITS));
}

inline u32 brick_local_index(const s32 voxel_x, const s32 voxel_y, const s32 voxel_z)
{
  return static_cast<u32>((voxel_x & BRICK_LOCAL_MASK) | ((voxel_y & BRICK_LOCAL_MASK) << 2) |
                          ((voxel_z & BRICK_LOCAL_MASK) << 4));
}

inline u32 brick_slot_home(const VoxelStore & store, const u64 key)
{
  return static_cast<u32>((key * BRICK_HASH_MULTIPLIER) >> store.slot_shift);
}

/// Linear probing wraps inside the stripe of the slot (stripes are the insertion buckets).
inline u32 brick_slot_next(const VoxelStore & store, const u32 slot_index)
{
  return (slot_index & ~store.stripe_mask) | ((slot_index + 1U) & store.stripe_mask);
}

inline u32 brick_hash_high(const u64 key) { return static_cast<u32>((key * BRICK_HASH_MULTIPLIER) >> 32U); }

inline u32 insert_bucket_from_hash(const u32 hash_high) { return hash_high >> (32U - INSERT_BUCKET_SHIFT); }

inline u32 insert_sub_bucket_from_hash(const u32 hash_high)
{
  return (hash_high >> (32U - INSERT_BUCKET_SHIFT - INSERT_SUB_BUCKET_SHIFT)) & (INSERT_SUB_BUCKET_COUNT - 1U);
}

inline s32 brick_key_field(const u64 key, const u32 field_index)
{
  const u32 field = static_cast<u32>((key >> (field_index * BRICK_KEY_FIELD_BITS)) & BRICK_KEY_FIELD_MASK);
  return static_cast<s32>(field << (32U - BRICK_KEY_FIELD_BITS)) >> (32 - static_cast<s32>(BRICK_KEY_FIELD_BITS));
}

inline u32 point_ref_chunk(const u32 point_ref) { return point_ref >> CHUNK_POINT_SHIFT; }
inline u32 point_ref_lane(const u32 point_ref) { return point_ref & (CHUNK_POINT_COUNT - 1U); }

/// Smallest f32 t with (double)sqrtf(t) >= resolution: d2 < t matches FAR-LIO's norm() < resolution.
inline f32 duplicate_threshold_from_resolution(const f64 resolution_m)
{
  f32 threshold = static_cast<f32>(resolution_m * resolution_m);
  for (u32 step = 0; step < 64U && static_cast<f64>(std::sqrt(threshold)) >= resolution_m; ++step) {
    threshold = std::nextafter(threshold, 0.0F);
  }
  for (u32 step = 0; step < 64U && static_cast<f64>(std::sqrt(threshold)) < resolution_m; ++step) {
    threshold = std::nextafter(threshold, F32Max);
  }
  return threshold;
}

// ---- lifetime ----

inline u32 insert_task_count_max_from(const VoxelStoreCapacity & capacity)
{
  return (capacity.point_count_max + INSERT_TASK_POINT_COUNT - 1U) / INSERT_TASK_POINT_COUNT;
}

inline uptr voxel_store_measure_bytes(const VoxelStoreCapacity & capacity)
{
  uptr total_bytes = 0U;
  ArenaMeasurePush<StagedPoint>(&total_bytes, capacity.point_count_max);
  ArenaMeasurePush<StagedPoint>(&total_bytes, capacity.point_count_max);
  ArenaMeasurePush<u32>(&total_bytes, static_cast<uptr>(insert_task_count_max_from(capacity)) * INSERT_BUCKET_COUNT);
  ArenaMeasurePush<InsertBucket>(&total_bytes, INSERT_BUCKET_COUNT);
  ArenaMeasurePush<BrickOrderEntry>(&total_bytes, capacity.brick_count_max);
  ArenaMeasurePush<BrickSlot>(&total_bytes, capacity.slot_count);
  ArenaMeasurePush<Brick>(&total_bytes, capacity.brick_count_max);
  ArenaMeasurePush<Voxel>(&total_bytes, capacity.voxel_count_max);
  ArenaMeasurePush<u32>(&total_bytes, capacity.brick_count_max);
  ArenaMeasurePush<u32>(&total_bytes, capacity.voxel_count_max);
  ArenaMeasurePush<u32>(&total_bytes, capacity.chunk_count_max);
  ArenaMeasurePush<u32>(&total_bytes, capacity.point_count_max);
  ArenaMeasurePush<PositionChunk>(&total_bytes, capacity.chunk_count_max);
  ArenaMeasurePush<CovarianceChunk>(&total_bytes, capacity.chunk_count_max);
  return total_bytes;
}

inline void voxel_store_reset_counters(VoxelStore * store)
{
  store->live_point_count = 0U;
  store->dropped_point_count = 0U;
  store->brick_high_water = 0U;
  store->voxel_high_water = 0U;
  store->chunk_high_water = 0U;
  store->brick_free_count = 0U;
  store->voxel_free_count = 0U;
  store->chunk_free_count = 0U;
  store->live_brick_count = 0U;
  store->live_voxel_count = 0U;
  store->new_point_count = 0U;
}

/// Touch [base, base + size_bytes) up to the remaining prefault budget.
inline void voxel_store_prefault(void * base, uptr size_bytes, u64 * budget_bytes)
{
  const uptr touch_bytes = size_bytes < *budget_bytes ? size_bytes : static_cast<uptr>(*budget_bytes);
  std::memset(base, 0, touch_bytes);
  *budget_bytes -= touch_bytes;
}

[[nodiscard]] inline bool voxel_store_init(
  VoxelStore * store, const VoxelStoreCapacity & capacity, const f64 voxel_size_m, const f64 resolution_m)
{
  Assert(store != nullptr);
  Assert(voxel_size_m > 0.0);
  if (capacity.slot_count == 0U || (capacity.slot_count & (capacity.slot_count - 1U)) != 0U) return false;
  if (capacity.brick_count_max * 2U > capacity.slot_count) return false;
  if (capacity.slot_count < INSERT_BUCKET_COUNT * 64U) return false;
  *store = {};
  store->capacity = capacity;
  ArenaInit(&store->arena, voxel_store_measure_bytes(capacity));
  store->slots = PushArray(&store->arena, capacity.slot_count, BrickSlot);
  store->bricks = PushArray(&store->arena, capacity.brick_count_max, Brick);
  store->voxels = PushArray(&store->arena, capacity.voxel_count_max, Voxel);
  store->brick_free_list = PushArray(&store->arena, capacity.brick_count_max, u32);
  store->voxel_free_list = PushArray(&store->arena, capacity.voxel_count_max, u32);
  store->chunk_free_list = PushArray(&store->arena, capacity.chunk_count_max, u32);
  store->new_point_refs = PushArray(&store->arena, capacity.point_count_max, u32);
  store->insert_task_count_max = insert_task_count_max_from(capacity);
  store->staged_points = PushArray(&store->arena, capacity.point_count_max, StagedPoint);
  store->sorted_points = PushArray(&store->arena, capacity.point_count_max, StagedPoint);
  store->task_bucket_offsets =
    PushArray(&store->arena, static_cast<uptr>(store->insert_task_count_max) * INSERT_BUCKET_COUNT, u32);
  store->buckets = PushArray(&store->arena, INSERT_BUCKET_COUNT, InsertBucket);
  std::memset(static_cast<void *>(store->buckets), 0, INSERT_BUCKET_COUNT * sizeof(InsertBucket));
  store->brick_order = PushArray(&store->arena, capacity.brick_count_max, BrickOrderEntry);
  store->positions = PushArray(&store->arena, capacity.chunk_count_max, PositionChunk);
  store->covariances = PushArray(&store->arena, capacity.chunk_count_max, CovarianceChunk);
  for (u32 slot_index = 0; slot_index < capacity.slot_count; ++slot_index) {
    store->slots[slot_index].key = EMPTY_BRICK_KEY;
  }
  u64 budget_bytes = capacity.prefault_bytes_max;
  voxel_store_prefault(store->bricks, capacity.brick_count_max * sizeof(Brick), &budget_bytes);
  voxel_store_prefault(store->voxels, capacity.voxel_count_max * sizeof(Voxel), &budget_bytes);
  voxel_store_prefault(store->new_point_refs, capacity.point_count_max * sizeof(u32), &budget_bytes);
  voxel_store_prefault(store->staged_points, capacity.point_count_max * sizeof(StagedPoint), &budget_bytes);
  voxel_store_prefault(store->sorted_points, capacity.point_count_max * sizeof(StagedPoint), &budget_bytes);
  voxel_store_prefault(store->task_bucket_offsets,
    static_cast<uptr>(store->insert_task_count_max) * INSERT_BUCKET_COUNT * sizeof(u32), &budget_bytes);
  voxel_store_prefault(store->brick_order, capacity.brick_count_max * sizeof(BrickOrderEntry), &budget_bytes);
  voxel_store_prefault(store->positions, capacity.chunk_count_max * sizeof(PositionChunk), &budget_bytes);
  voxel_store_prefault(store->covariances, capacity.chunk_count_max * sizeof(CovarianceChunk), &budget_bytes);
  store->slot_mask = capacity.slot_count - 1U;
  store->slot_shift = 64U - static_cast<u32>(std::countr_zero(capacity.slot_count));
  store->stripe_mask = (capacity.slot_count >> INSERT_BUCKET_SHIFT) - 1U;
  store->voxel_size_m = voxel_size_m;
  store->voxel_size_f32 = static_cast<f32>(voxel_size_m);
  store->duplicate_distance_squared_threshold = duplicate_threshold_from_resolution(resolution_m);
  voxel_store_reset_counters(store);
  store->initialized = true;
  return true;
}

inline void voxel_store_destroy(VoxelStore * store)
{
  if (!store->initialized) return;
  ArenaClear(&store->arena);
  store->initialized = false;
}

/// Empty the store; clears only the probe clusters of live bricks.
inline void voxel_store_clear(VoxelStore * store)
{
  Assert(store->initialized);
  if (static_cast<u64>(store->brick_high_water) * 8U > store->capacity.slot_count) {
    for (u32 slot_index = 0; slot_index < store->capacity.slot_count; ++slot_index) {
      store->slots[slot_index].key = EMPTY_BRICK_KEY;
    }
  } else {
    for (u32 brick_index = 0; brick_index < store->brick_high_water; ++brick_index) {
      const u64 key = store->bricks[brick_index].key;
      if (key == EMPTY_BRICK_KEY) continue;
      u32 slot_index = brick_slot_home(*store, key);
      for (u32 probe = 0; probe <= store->stripe_mask; ++probe) {
        if (store->slots[slot_index].key == EMPTY_BRICK_KEY) break;
        store->slots[slot_index].key = EMPTY_BRICK_KEY;
        slot_index = brick_slot_next(*store, slot_index);
      }
    }
  }
  voxel_store_reset_counters(store);
}

// ---- task dispatch ----

/// Run task(index) for index in [0, count) on the pool, or inline when pool is null.
template <typename Task>
inline void parallel_run(tum_turbo::WorkerPool * pool, const u32 count, Task && task)
{
  if (pool == nullptr) {
    for (u32 index = 0; index < count; ++index) task(index);
    return;
  }
  pool->Run(count, task);
}

// ---- brick table ----

inline u32 voxel_store_find_brick(const VoxelStore & store, const u64 key)
{
  u32 slot_index = brick_slot_home(store, key);
  for (u32 probe = 0; probe <= store.stripe_mask; ++probe) {
    const BrickSlot & slot = store.slots[slot_index];
    if (slot.key == key) return slot.brick_index;
    if (slot.key == EMPTY_BRICK_KEY) return INVALID_INDEX;
    slot_index = brick_slot_next(store, slot_index);
  }
  return INVALID_INDEX;
}

/// Linear-probing deletion with backward shift inside the stripe (no tombstones); serial phases only.
inline void voxel_store_unlink_brick(VoxelStore * store, const u64 key)
{
  u32 hole = brick_slot_home(*store, key);
  for (u32 probe = 0; probe <= store->stripe_mask && store->slots[hole].key != key; ++probe) {
    hole = brick_slot_next(*store, hole);
  }
  Assert(store->slots[hole].key == key);
  u32 next = brick_slot_next(*store, hole);
  for (u32 probe = 0; probe <= store->stripe_mask; ++probe) {
    const u64 next_key = store->slots[next].key;
    if (next_key == EMPTY_BRICK_KEY) break;
    const u32 home = brick_slot_home(*store, next_key);
    // The entry at next may fill the hole iff the hole lies cyclically in [home, next).
    const u32 hole_distance = (hole - home) & store->stripe_mask;
    const u32 next_distance = (next - home) & store->stripe_mask;
    if (hole_distance < next_distance) {
      store->slots[hole] = store->slots[next];
      hole = next;
    }
    next = brick_slot_next(*store, next);
  }
  store->slots[hole].key = EMPTY_BRICK_KEY;
}

inline void voxel_store_erase_brick(VoxelStore * store, const u32 brick_index)
{
  Brick & brick = store->bricks[brick_index];
  Assert(brick.key != EMPTY_BRICK_KEY);
  voxel_store_unlink_brick(store, brick.key);
  brick.key = EMPTY_BRICK_KEY;
  brick.occupancy = 0U;
  brick.point_count = 0U;
  store->brick_free_list[store->brick_free_count++] = brick_index;
  --store->live_brick_count;
}

// ---- record pools ----

/// Claims up to INDEX_BLOCK_CAPACITY indices: free list first, then the high-water mark (thread-safe).
inline u32 index_pool_claim(u32 * free_list, u32 * free_count, u32 * high_water, const u32 capacity,
  IndexBlock * block)
{
  Assert(block->count == 0U);
  std::atomic_ref<u32> free_count_ref(*free_count);
  u32 available = free_count_ref.load(std::memory_order_relaxed);
  for (u32 attempt = 0; attempt < INDEX_POOL_CAS_ATTEMPT_MAX && available > 0U; ++attempt) {
    const u32 take = available < INDEX_BLOCK_CAPACITY ? available : INDEX_BLOCK_CAPACITY;
    if (free_count_ref.compare_exchange_weak(
          available, available - take, std::memory_order_acq_rel, std::memory_order_relaxed)) {
      std::memcpy(block->index, free_list + (available - take), take * sizeof(u32));
      block->count = take;
      return take;
    }
  }
  std::atomic_ref<u32> high_water_ref(*high_water);
  const u32 first = high_water_ref.fetch_add(INDEX_BLOCK_CAPACITY, std::memory_order_relaxed);
  if (first >= capacity) return 0U;
  const u32 take = capacity - first < INDEX_BLOCK_CAPACITY ? capacity - first : INDEX_BLOCK_CAPACITY;
  for (u32 entry = 0; entry < take; ++entry) block->index[entry] = first + (take - 1U - entry);
  block->count = take;
  return take;
}

inline u32 voxel_store_take_brick(VoxelStore * store, InsertBucket * bucket)
{
  IndexBlock * block = &bucket->brick_block;
  if (block->count == 0U) {
    const u32 claimed = index_pool_claim(store->brick_free_list, &store->brick_free_count,
      &store->brick_high_water, store->capacity.brick_count_max, block);
    if (claimed == 0U) return INVALID_INDEX;
    for (u32 entry = 0; entry < claimed; ++entry) store->bricks[block->index[entry]].key = EMPTY_BRICK_KEY;
  }
  return block->index[--block->count];
}

inline u32 voxel_store_take_voxel(VoxelStore * store, InsertBucket * bucket)
{
  IndexBlock * block = &bucket->voxel_block;
  if (block->count == 0U) {
    const u32 claimed = index_pool_claim(store->voxel_free_list, &store->voxel_free_count,
      &store->voxel_high_water, store->capacity.voxel_count_max, block);
    if (claimed == 0U) return INVALID_INDEX;
    for (u32 entry = 0; entry < claimed; ++entry) {
      store->voxels[block->index[entry]].brick_index = INVALID_INDEX;
      store->voxels[block->index[entry]].point_count = 0U;
    }
  }
  return block->index[--block->count];
}

inline u32 voxel_store_take_chunk(VoxelStore * store, InsertBucket * bucket)
{
  IndexBlock * block = &bucket->chunk_block;
  if (block->count == 0U) {
    const u32 claimed = index_pool_claim(store->chunk_free_list, &store->chunk_free_count,
      &store->chunk_high_water, store->capacity.chunk_count_max, block);
    if (claimed == 0U) return INVALID_INDEX;
  }
  const u32 chunk_index = block->index[--block->count];
  PositionChunk & chunk = store->positions[chunk_index];
  for (u32 lane = 0; lane < CHUNK_POINT_COUNT; ++lane) {
    chunk.x[lane] = CHUNK_PAD_COORDINATE;
    chunk.y[lane] = CHUNK_PAD_COORDINATE;
    chunk.z[lane] = CHUNK_PAD_COORDINATE;
  }
  return chunk_index;
}

/// Serial: unused claimed indices go back to the free lists; high-water marks clamp to capacity.
inline void voxel_store_release_blocks(VoxelStore * store)
{
  store->brick_high_water = std::min(store->brick_high_water, store->capacity.brick_count_max);
  store->voxel_high_water = std::min(store->voxel_high_water, store->capacity.voxel_count_max);
  store->chunk_high_water = std::min(store->chunk_high_water, store->capacity.chunk_count_max);
  for (u32 bucket_index = 0; bucket_index < INSERT_BUCKET_COUNT; ++bucket_index) {
    InsertBucket & bucket = store->buckets[bucket_index];
    for (u32 entry = 0; entry < bucket.brick_block.count; ++entry) {
      store->brick_free_list[store->brick_free_count++] = bucket.brick_block.index[entry];
    }
    for (u32 entry = 0; entry < bucket.voxel_block.count; ++entry) {
      store->voxel_free_list[store->voxel_free_count++] = bucket.voxel_block.index[entry];
    }
    for (u32 entry = 0; entry < bucket.chunk_block.count; ++entry) {
      store->chunk_free_list[store->chunk_free_count++] = bucket.chunk_block.index[entry];
    }
    bucket.brick_block.count = 0U;
    bucket.voxel_block.count = 0U;
    bucket.chunk_block.count = 0U;
  }
  Assert(store->brick_free_count <= store->capacity.brick_count_max);
  Assert(store->voxel_free_count <= store->capacity.voxel_count_max);
  Assert(store->chunk_free_count <= store->capacity.chunk_count_max);
}

/// Serial: free a voxel, its chunks and (when it was the last voxel) its brick.
inline void voxel_store_erase_voxel(VoxelStore * store, const u32 voxel_index)
{
  Voxel & voxel = store->voxels[voxel_index];
  Assert(voxel.brick_index != INVALID_INDEX);
  const u32 chunk_count = (voxel.point_count + CHUNK_POINT_COUNT - 1U) >> CHUNK_POINT_SHIFT;
  for (u32 chunk_slot = 0; chunk_slot < chunk_count; ++chunk_slot) {
    store->chunk_free_list[store->chunk_free_count++] = voxel.chunk_index[chunk_slot];
  }
  Brick & brick = store->bricks[voxel.brick_index];
  brick.occupancy &= ~(1ULL << voxel.local_index);
  brick.point_count -= voxel.point_count;
  if (brick.occupancy == 0U) voxel_store_erase_brick(store, voxel.brick_index);
  store->live_point_count -= voxel.point_count;
  voxel.brick_index = INVALID_INDEX;
  voxel.point_count = 0U;
  store->voxel_free_list[store->voxel_free_count++] = voxel_index;
  --store->live_voxel_count;
}

// ---- insertion (FAR-LIO add_points semantics; input order preserved inside every voxel) ----

inline s32 density_rule_max_points(const VoxelDensityRule & rule, const f32 x, const f32 y, const f32 z)
{
  if (!rule.adaptive) return rule.max_points;
  const f32 delta_x = x - rule.origin_x;
  const f32 delta_y = y - rule.origin_y;
  const f32 delta_z = z - rule.origin_z;
  const f32 distance_m = std::sqrt(delta_x * delta_x + delta_y * delta_y + delta_z * delta_z);
  if (distance_m < rule.range_m) return rule.max_points > rule.min_points ? rule.max_points : rule.min_points;
  const s16 scaled = static_cast<s16>(
    static_cast<f32>(rule.max_points) + (distance_m - rule.range_m) * rule.max_points_scale);
  return scaled > rule.min_points ? scaled : rule.min_points;
}

/// True when a stored point of the voxel lies closer than the map resolution.
inline bool voxel_has_duplicate(const VoxelStore & store, const Voxel & voxel, const f32 x, const f32 y, const f32 z)
{
  const lane_f32 query_x = Set1F32(x);
  const lane_f32 query_y = Set1F32(y);
  const lane_f32 query_z = Set1F32(z);
  const lane_f32 threshold = Set1F32(store.duplicate_distance_squared_threshold);
  const u32 chunk_count = (voxel.point_count + CHUNK_POINT_COUNT - 1U) >> CHUNK_POINT_SHIFT;
  mask duplicate = NoLanes();
  for (u32 chunk_slot = 0; chunk_slot < chunk_count; ++chunk_slot) {
    const PositionChunk & chunk = store.positions[voxel.chunk_index[chunk_slot]];
    for (u32 lane_offset = 0; lane_offset < CHUNK_POINT_COUNT; lane_offset += LANES) {
      const lane_f32 delta_x = Subtract(LoadUnalignedF32(chunk.x + lane_offset), query_x);
      const lane_f32 delta_y = Subtract(LoadUnalignedF32(chunk.y + lane_offset), query_y);
      const lane_f32 delta_z = Subtract(LoadUnalignedF32(chunk.z + lane_offset), query_z);
      const lane_f32 distance_squared =
        MultiplyAdd(delta_z, delta_z, MultiplyAdd(delta_y, delta_y, Multiply(delta_x, delta_x)));
      duplicate = Or(duplicate, LessThan(distance_squared, threshold));
    }
  }
  return Any(duplicate);
}

inline u32 voxel_store_append_point(VoxelStore * store, InsertBucket * bucket, Brick * brick, Voxel * voxel,
  const StagedPoint & point)
{
  const u32 lane = voxel->point_count & (CHUNK_POINT_COUNT - 1U);
  const u32 chunk_slot = voxel->point_count >> CHUNK_POINT_SHIFT;
  if (lane == 0U) {
    Assert(chunk_slot < VOXEL_CHUNK_COUNT_MAX);
    const u32 chunk_index = voxel_store_take_chunk(store, bucket);
    if (chunk_index == INVALID_INDEX) return INVALID_INDEX;
    voxel->chunk_index[chunk_slot] = chunk_index;
  }
  const u32 chunk_index = voxel->chunk_index[chunk_slot];
  PositionChunk & chunk = store->positions[chunk_index];
  chunk.x[lane] = point.x;
  chunk.y[lane] = point.y;
  chunk.z[lane] = point.z;
  ++voxel->point_count;
  ++brick->point_count;
  return (chunk_index << CHUNK_POINT_SHIFT) | lane;
}

/// Brick of key in the bucket's stripe, created when missing; INVALID_INDEX when a capacity is exhausted.
inline u32 voxel_store_find_or_insert_brick(VoxelStore * store, InsertBucket * bucket, const u64 key)
{
  u32 slot_index = brick_slot_home(*store, key);
  for (u32 probe = 0; probe <= store->stripe_mask; ++probe) {
    BrickSlot & slot = store->slots[slot_index];
    if (slot.key == key) return slot.brick_index;
    if (slot.key == EMPTY_BRICK_KEY) {
      const u32 brick_index = voxel_store_take_brick(store, bucket);
      if (brick_index == INVALID_INDEX) return INVALID_INDEX;
      Brick & brick = store->bricks[brick_index];
      brick.occupancy = 0U;
      brick.key = key;
      brick.point_count = 0U;
      slot.key = key;
      slot.brick_index = brick_index;
      ++bucket->new_brick_count;
      return brick_index;
    }
    slot_index = brick_slot_next(*store, slot_index);
  }
  return INVALID_INDEX;
}

/// Bucket-local undo of an empty brick created by a failed insertion.
inline void voxel_store_discard_empty_brick(VoxelStore * store, InsertBucket * bucket, const u32 brick_index)
{
  Brick & brick = store->bricks[brick_index];
  Assert(brick.occupancy == 0U);
  voxel_store_unlink_brick(store, brick.key);
  brick.key = EMPTY_BRICK_KEY;
  Assert(bucket->brick_block.count < INDEX_BLOCK_CAPACITY);
  bucket->brick_block.index[bucket->brick_block.count++] = brick_index;
  --bucket->new_brick_count;
}

/// Insert one point into its brick; returns its point ref or INVALID_INDEX when rejected.
inline u32 voxel_store_insert_point(VoxelStore * store, InsertBucket * bucket, const VoxelDensityRule & rule,
  const u32 brick_index, const StagedPoint & point)
{
  Brick & brick = store->bricks[brick_index];
  const u64 local_bit = 1ULL << point.local_index;
  if ((brick.occupancy & local_bit) != 0U) {
    Voxel & voxel = store->voxels[brick.voxel_index[point.local_index]];
    const s32 max_points = density_rule_max_points(rule, point.x, point.y, point.z);
    if (static_cast<s32>(voxel.point_count) >= max_points) return INVALID_INDEX;
    if (voxel.point_count >= VOXEL_POINT_COUNT_MAX) return INVALID_INDEX;
    if (voxel_has_duplicate(*store, voxel, point.x, point.y, point.z)) return INVALID_INDEX;
    return voxel_store_append_point(store, bucket, &brick, &voxel, point);
  }
  const u32 voxel_index = voxel_store_take_voxel(store, bucket);
  if (voxel_index == INVALID_INDEX) return INVALID_INDEX;
  Voxel & voxel = store->voxels[voxel_index];
  voxel.brick_index = brick_index;
  voxel.point_count = 0U;
  voxel.local_index = static_cast<u8>(point.local_index);
  const u32 point_ref = voxel_store_append_point(store, bucket, &brick, &voxel, point);
  if (point_ref == INVALID_INDEX) {
    voxel.brick_index = INVALID_INDEX;
    Assert(bucket->voxel_block.count < INDEX_BLOCK_CAPACITY);
    bucket->voxel_block.index[bucket->voxel_block.count++] = voxel_index;
    return INVALID_INDEX;
  }
  brick.occupancy |= local_bit;
  brick.voxel_index[point.local_index] = voxel_index;
  ++bucket->new_voxel_count;
  return point_ref;
}

/// Optional rigid transform applied to the records before insertion.
struct RigidTransform
{
  f32 rotation[9];   ///< row-major
  f32 translation[3];
};

/// Pass 1 of task_index: transform, voxel and brick keys, hash; counts points per bucket.
inline void voxel_store_stage_task(VoxelStore * store, const u8 * records, const uptr record_stride_bytes,
  const u32 record_count, const RigidTransform * transform, const u32 task_index)
{
  const u32 begin_index = task_index * INSERT_TASK_POINT_COUNT;
  const u32 end_index = std::min(record_count, begin_index + INSERT_TASK_POINT_COUNT);
  u32 * bucket_counts = store->task_bucket_offsets + static_cast<uptr>(task_index) * INSERT_BUCKET_COUNT;
  std::memset(bucket_counts, 0, INSERT_BUCKET_COUNT * sizeof(u32));
  const lane_f32 r00 = Set1F32(transform != nullptr ? transform->rotation[0] : 1.0F);
  const lane_f32 r01 = Set1F32(transform != nullptr ? transform->rotation[1] : 0.0F);
  const lane_f32 r02 = Set1F32(transform != nullptr ? transform->rotation[2] : 0.0F);
  const lane_f32 r10 = Set1F32(transform != nullptr ? transform->rotation[3] : 0.0F);
  const lane_f32 r11 = Set1F32(transform != nullptr ? transform->rotation[4] : 1.0F);
  const lane_f32 r12 = Set1F32(transform != nullptr ? transform->rotation[5] : 0.0F);
  const lane_f32 r20 = Set1F32(transform != nullptr ? transform->rotation[6] : 0.0F);
  const lane_f32 r21 = Set1F32(transform != nullptr ? transform->rotation[7] : 0.0F);
  const lane_f32 r22 = Set1F32(transform != nullptr ? transform->rotation[8] : 1.0F);
  const lane_f32 t0 = Set1F32(transform != nullptr ? transform->translation[0] : 0.0F);
  const lane_f32 t1 = Set1F32(transform != nullptr ? transform->translation[1] : 0.0F);
  const lane_f32 t2 = Set1F32(transform != nullptr ? transform->translation[2] : 0.0F);
  alignas(64) f32 lane_position[3][8];
  alignas(64) s32 lane_voxel[3][8];
  for (u32 batch_index = begin_index; batch_index < end_index; batch_index += 8U) {
    const u32 lane_count = std::min(8U, end_index - batch_index);
    if (lane_count == 8U) {
      for (u32 lane_offset = 0; lane_offset < 8U; lane_offset += static_cast<u32>(LANES)) {
        lane_f32 x;
        lane_f32 y;
        lane_f32 z;
        LoadStridedPoint3Batch(
          records + (batch_index + lane_offset) * record_stride_bytes, record_stride_bytes, &x, &y, &z);
        if (transform != nullptr) {
          const lane_f32 out_x = MultiplyAdd(r02, z, MultiplyAdd(r01, y, MultiplyAdd(r00, x, t0)));
          const lane_f32 out_y = MultiplyAdd(r12, z, MultiplyAdd(r11, y, MultiplyAdd(r10, x, t1)));
          const lane_f32 out_z = MultiplyAdd(r22, z, MultiplyAdd(r21, y, MultiplyAdd(r20, x, t2)));
          x = out_x;
          y = out_y;
          z = out_z;
        }
        StoreUnalignedF32(lane_position[0] + lane_offset, x);
        StoreUnalignedF32(lane_position[1] + lane_offset, y);
        StoreUnalignedF32(lane_position[2] + lane_offset, z);
        StoreUnalignedI32(lane_voxel[0] + lane_offset, FloorOffsetDivideF64ToI32(x, 0.0, store->voxel_size_m));
        StoreUnalignedI32(lane_voxel[1] + lane_offset, FloorOffsetDivideF64ToI32(y, 0.0, store->voxel_size_m));
        StoreUnalignedI32(lane_voxel[2] + lane_offset, FloorOffsetDivideF64ToI32(z, 0.0, store->voxel_size_m));
      }
    } else {
      for (u32 lane = 0; lane < lane_count; ++lane) {
        f32 position[3];
        std::memcpy(position, records + (batch_index + lane) * record_stride_bytes, sizeof(position));
        for (u32 row = 0; row < 3U; ++row) {
          f32 value = position[row];
          if (transform != nullptr) {
            value = transform->rotation[3U * row + 0U] * position[0] + transform->rotation[3U * row + 1U] * position[1] +
              transform->rotation[3U * row + 2U] * position[2] + transform->translation[row];
          }
          lane_position[row][lane] = value;
        }
        for (u32 row = 0; row < 3U; ++row) {
          lane_voxel[row][lane] = voxel_coordinate_from_position(lane_position[row][lane], store->voxel_size_m);
        }
      }
    }
    for (u32 lane = 0; lane < lane_count; ++lane) {
      StagedPoint & point = store->staged_points[batch_index + lane];
      point.x = lane_position[0][lane];
      point.y = lane_position[1][lane];
      point.z = lane_position[2][lane];
      point.brick_key = brick_key_pack(lane_voxel[0][lane] >> BRICK_SIDE_SHIFT, lane_voxel[1][lane] >> BRICK_SIDE_SHIFT,
        lane_voxel[2][lane] >> BRICK_SIDE_SHIFT);
      point.local_index = brick_local_index(lane_voxel[0][lane], lane_voxel[1][lane], lane_voxel[2][lane]);
      point.hash_high = brick_hash_high(point.brick_key);
      point.reserved = 0U;
      ++bucket_counts[insert_bucket_from_hash(point.hash_high)];
    }
  }
}

/// Pass 2 of task_index: stable scatter of the staged points into bucket-major order.
inline void voxel_store_scatter_task(VoxelStore * store, const u32 record_count, const u32 task_index)
{
  const u32 begin_index = task_index * INSERT_TASK_POINT_COUNT;
  const u32 end_index = std::min(record_count, begin_index + INSERT_TASK_POINT_COUNT);
  u32 * bucket_offsets = store->task_bucket_offsets + static_cast<uptr>(task_index) * INSERT_BUCKET_COUNT;
  for (u32 point_index = begin_index; point_index < end_index; ++point_index) {
    const StagedPoint & point = store->staged_points[point_index];
    const u32 bucket_index = insert_bucket_from_hash(point.hash_high);
    store->sorted_points[bucket_offsets[bucket_index]++] = point;
  }
}

/// Serial: exclusive prefix over [bucket][task] turns counts into scatter offsets and bucket ranges.
inline void voxel_store_prefix_buckets(VoxelStore * store, const u32 task_count)
{
  u32 running = 0U;
  for (u32 bucket_index = 0; bucket_index < INSERT_BUCKET_COUNT; ++bucket_index) {
    InsertBucket & bucket = store->buckets[bucket_index];
    bucket.begin_index = running;
    for (u32 task_index = 0; task_index < task_count; ++task_index) {
      u32 & entry = store->task_bucket_offsets[static_cast<uptr>(task_index) * INSERT_BUCKET_COUNT + bucket_index];
      const u32 count = entry;
      entry = running;
      running += count;
    }
    bucket.end_index = running;
    bucket.accepted_count = 0U;
    bucket.new_brick_count = 0U;
    bucket.new_voxel_count = 0U;
    bucket.dropped_count = 0U;
  }
}

/// Pass 3 of bucket_index: group by sub-bucket (stable), then insert in that order without locks.
inline void voxel_store_insert_bucket(VoxelStore * store, const VoxelDensityRule & rule, const u32 bucket_index)
{
  InsertBucket * bucket = store->buckets + bucket_index;
  u32 sub_offsets[INSERT_SUB_BUCKET_COUNT] = {};
  for (u32 point_index = bucket->begin_index; point_index < bucket->end_index; ++point_index) {
    ++sub_offsets[insert_sub_bucket_from_hash(store->sorted_points[point_index].hash_high)];
  }
  u32 running = bucket->begin_index;
  for (u32 sub_index = 0; sub_index < INSERT_SUB_BUCKET_COUNT; ++sub_index) {
    const u32 count = sub_offsets[sub_index];
    sub_offsets[sub_index] = running;
    running += count;
  }
  for (u32 point_index = bucket->begin_index; point_index < bucket->end_index; ++point_index) {
    const StagedPoint & point = store->sorted_points[point_index];
    store->staged_points[sub_offsets[insert_sub_bucket_from_hash(point.hash_high)]++] = point;
  }
  u64 cached_key = EMPTY_BRICK_KEY;
  u32 cached_brick = INVALID_INDEX;
  for (u32 point_index = bucket->begin_index; point_index < bucket->end_index; ++point_index) {
    const StagedPoint & point = store->staged_points[point_index];
    u32 brick_index = cached_brick;
    if (point.brick_key != cached_key) {
      brick_index = voxel_store_find_or_insert_brick(store, bucket, point.brick_key);
      if (brick_index == INVALID_INDEX) {
        ++bucket->dropped_count;
        continue;
      }
      cached_key = point.brick_key;
      cached_brick = brick_index;
    }
    const u32 point_ref = voxel_store_insert_point(store, bucket, rule, brick_index, point);
    if (point_ref != INVALID_INDEX) {
      store->new_point_refs[bucket->begin_index + bucket->accepted_count++] = point_ref;
      continue;
    }
    if (store->bricks[brick_index].occupancy == 0U) {
      voxel_store_discard_empty_brick(store, bucket, brick_index);
      cached_key = EMPTY_BRICK_KEY;
      cached_brick = INVALID_INDEX;
    }
  }
}

/// Serial: sum bucket counters, compact the accepted refs, return unused pool indices.
inline void voxel_store_finish_insertion(VoxelStore * store)
{
  u32 new_point_count = 0U;
  for (u32 bucket_index = 0; bucket_index < INSERT_BUCKET_COUNT; ++bucket_index) {
    const InsertBucket & bucket = store->buckets[bucket_index];
    Assert(new_point_count <= bucket.begin_index);
    if (new_point_count != bucket.begin_index && bucket.accepted_count > 0U) {
      std::memmove(store->new_point_refs + new_point_count, store->new_point_refs + bucket.begin_index,
        bucket.accepted_count * sizeof(u32));
    }
    new_point_count += bucket.accepted_count;
    store->live_point_count += bucket.accepted_count;
    store->live_voxel_count += bucket.new_voxel_count;
    store->live_brick_count += bucket.new_brick_count;
    store->dropped_point_count += bucket.dropped_count;
  }
  store->new_point_count = new_point_count;
  voxel_store_release_blocks(store);
}

/// Insert strided XYZ records (f32 x, y, z at the record start), optionally transformed, in parallel.
/// Per voxel the accepted points and their order equal FAR-LIO's serial add_points in input order.
inline void voxel_store_insert_records(VoxelStore * store, const VoxelDensityRule & rule, const u8 * records,
  const uptr record_stride_bytes, u32 record_count, const RigidTransform * transform, tum_turbo::WorkerPool * pool)
{
  Assert(record_stride_bytes >= 4U * sizeof(f32));
  Assert(store->initialized);
  store->new_point_count = 0U;
  if (record_count > store->capacity.point_count_max) {
    store->dropped_point_count += record_count - store->capacity.point_count_max;
    record_count = store->capacity.point_count_max;
  }
  const u32 task_count = (record_count + INSERT_TASK_POINT_COUNT - 1U) / INSERT_TASK_POINT_COUNT;
  Assert(task_count <= store->insert_task_count_max);
  parallel_run(pool, task_count, [=](const u32 task_index) {
    voxel_store_stage_task(store, records, record_stride_bytes, record_count, transform, task_index);
  });
  voxel_store_prefix_buckets(store, task_count);
  parallel_run(pool, task_count, [=](const u32 task_index) { voxel_store_scatter_task(store, record_count, task_index); });
  parallel_run(pool, INSERT_BUCKET_COUNT, [store, &rule](const u32 bucket_index) {
    voxel_store_insert_bucket(store, rule, bucket_index);
  });
  voxel_store_finish_insertion(store);
}

// ---- spatial brick order ----

/// Morton key of the brick coordinates (biased to non-negative 21-bit fields).
inline u64 brick_morton_key(const u64 key)
{
  constexpr s32 BIAS = 1 << (BRICK_KEY_FIELD_BITS - 1U);
  const u32 x = static_cast<u32>(brick_key_field(key, 0U) + BIAS) & static_cast<u32>(BRICK_KEY_FIELD_MASK);
  const u32 y = static_cast<u32>(brick_key_field(key, 1U) + BIAS) & static_cast<u32>(BRICK_KEY_FIELD_MASK);
  const u32 z = static_cast<u32>(brick_key_field(key, 2U) + BIAS) & static_cast<u32>(BRICK_KEY_FIELD_MASK);
  return MortonEncode3D21(x, y, z);
}

/// Serial: live bricks sorted by Morton key with exclusive point offsets; returns the point total.
inline u32 voxel_store_order_bricks(VoxelStore * store)
{
  u32 order_count = 0U;
  for (u32 brick_index = 0; brick_index < store->brick_high_water; ++brick_index) {
    const Brick & brick = store->bricks[brick_index];
    if (brick.key == EMPTY_BRICK_KEY) continue;
    store->brick_order[order_count++] = {brick_morton_key(brick.key), brick_index, brick.point_count};
  }
  std::sort(store->brick_order, store->brick_order + order_count,
    [](const BrickOrderEntry & left, const BrickOrderEntry & right) { return left.morton < right.morton; });
  u32 running = 0U;
  for (u32 order_index = 0; order_index < order_count; ++order_index) {
    const u32 count = store->brick_order[order_index].point_offset;
    store->brick_order[order_index].point_offset = running;
    running += count;
  }
  store->brick_order_count = order_count;
  return running;
}

/// new_point_refs := every stored point, bricks in Morton order, voxels by bit, points by slot.
inline void voxel_store_refs_from_brick_order(VoxelStore * store, tum_turbo::WorkerPool * pool)
{
  const u32 point_count = voxel_store_order_bricks(store);
  Assert(point_count <= store->capacity.point_count_max);
  constexpr u32 BRICK_TASK_COUNT = 64U;
  const u32 order_count = store->brick_order_count;
  const u32 task_count = std::min(BRICK_TASK_COUNT, order_count);
  parallel_run(pool, task_count, [store, order_count, task_count](const u32 task_index) {
    const u32 begin_order = static_cast<u32>(static_cast<u64>(order_count) * task_index / task_count);
    const u32 end_order = static_cast<u32>(static_cast<u64>(order_count) * (task_index + 1U) / task_count);
    for (u32 order_index = begin_order; order_index < end_order; ++order_index) {
      const BrickOrderEntry & entry = store->brick_order[order_index];
      const Brick & brick = store->bricks[entry.brick_index];
      u32 write_index = entry.point_offset;
      u64 occupancy = brick.occupancy;
      for (u32 bit_count = 0; bit_count < BRICK_VOXEL_COUNT && occupancy != 0U; ++bit_count) {
        const u32 local_index = static_cast<u32>(std::countr_zero(occupancy));
        occupancy &= occupancy - 1U;
        const Voxel & voxel = store->voxels[brick.voxel_index[local_index]];
        for (u32 point_index = 0; point_index < voxel.point_count; ++point_index) {
          const u32 chunk_index = voxel.chunk_index[point_index >> CHUNK_POINT_SHIFT];
          store->new_point_refs[write_index++] = (chunk_index << CHUNK_POINT_SHIFT) | (point_index & (CHUNK_POINT_COUNT - 1U));
        }
      }
    }
  });
  store->new_point_count = point_count;
}

// ---- brick distance classification ----

enum class BrickRange : u8 { INSIDE = 0, OUTSIDE = 1, MIXED = 2 };

/// Classify a brick's box against the sphere |p - origin| < radius (conservative margins).
inline BrickRange brick_range_classify(const VoxelStore & store, const u64 key, const f64 origin[3], const f64 radius_m)
{
  const f64 brick_size_m = store.voxel_size_m * static_cast<f64>(1 << BRICK_SIDE_SHIFT);
  f64 near_squared = 0.0;
  f64 far_squared = 0.0;
  for (u32 axis = 0; axis < 3U; ++axis) {
    const f64 lower_m = static_cast<f64>(brick_key_field(key, axis)) * brick_size_m - origin[axis];
    const f64 upper_m = lower_m + brick_size_m;
    const f64 near_m = lower_m > 0.0 ? lower_m : (upper_m < 0.0 ? -upper_m : 0.0);
    const f64 far_m = std::max(std::fabs(lower_m), std::fabs(upper_m));
    near_squared += near_m * near_m;
    far_squared += far_m * far_m;
  }
  if (std::sqrt(far_squared) + BRICK_DISTANCE_MARGIN_M < radius_m) return BrickRange::INSIDE;
  if (std::sqrt(near_squared) - BRICK_DISTANCE_MARGIN_M >= radius_m) return BrickRange::OUTSIDE;
  return BrickRange::MIXED;
}


// ---- neighborhood traversal ----

/// Voxel offset inside the 3x3x3 block.
struct NeighborOffset
{
  s8 x;
  s8 y;
  s8 z;
  s8 reserved;
};

/// Brick indices around the last query's center brick, reused while consecutive queries share it.
struct BrickNeighborhoodCache
{
  u32 brick_index[NEIGHBORHOOD_VOXEL_COUNT];
  s32 center_brick_x;
  s32 center_brick_y;
  s32 center_brick_z;
  bool valid;
};

inline void brick_cache_reset(BrickNeighborhoodCache * cache) { cache->valid = false; }

/// Query geometry: center voxel and squared distance from the query to each face slab of the 3x3x3 block.
struct NeighborhoodQuery
{
  f32 axis_bound_squared[3][3];   ///< [axis][offset + 1]: 0 for the center slab
  s32 voxel[3];
};

inline void neighborhood_query_init(
  NeighborhoodQuery * query, const VoxelStore & store, const f32 x, const f32 y, const f32 z)
{
  const f32 position[3] = {x, y, z};
  for (u32 axis = 0; axis < 3U; ++axis) {
    const s32 voxel = voxel_coordinate_from_position(position[axis], store.voxel_size_m);
    query->voxel[axis] = voxel;
    const f32 lower_m = static_cast<f32>(static_cast<f64>(voxel) * store.voxel_size_m);
    f32 below_m = position[axis] - lower_m;
    below_m = below_m < 0.0F ? 0.0F : below_m;
    f32 above_m = store.voxel_size_f32 - below_m;
    above_m = above_m < 0.0F ? 0.0F : above_m;
    query->axis_bound_squared[axis][0] = below_m * below_m;
    query->axis_bound_squared[axis][1] = 0.0F;
    query->axis_bound_squared[axis][2] = above_m * above_m;
  }
}

/// Voxel index of the neighbor at offset_index, or INVALID_INDEX when unoccupied.
inline u32 neighborhood_voxel_index(const VoxelStore & store, BrickNeighborhoodCache * cache,
  const NeighborhoodQuery & query, const NeighborOffset offset)
{
  const s32 voxel_x = query.voxel[0] + offset.x;
  const s32 voxel_y = query.voxel[1] + offset.y;
  const s32 voxel_z = query.voxel[2] + offset.z;
  const s32 brick_x = voxel_x >> BRICK_SIDE_SHIFT;
  const s32 brick_y = voxel_y >> BRICK_SIDE_SHIFT;
  const s32 brick_z = voxel_z >> BRICK_SIDE_SHIFT;
  const s32 center_x = query.voxel[0] >> BRICK_SIDE_SHIFT;
  const s32 center_y = query.voxel[1] >> BRICK_SIDE_SHIFT;
  const s32 center_z = query.voxel[2] >> BRICK_SIDE_SHIFT;
  if (!cache->valid || cache->center_brick_x != center_x || cache->center_brick_y != center_y ||
      cache->center_brick_z != center_z) {
    for (u32 entry = 0; entry < NEIGHBORHOOD_VOXEL_COUNT; ++entry) cache->brick_index[entry] = UNKNOWN_INDEX;
    cache->center_brick_x = center_x;
    cache->center_brick_y = center_y;
    cache->center_brick_z = center_z;
    cache->valid = true;
  }
  const u32 cache_entry =
    static_cast<u32>((brick_x - center_x + 1) + 3 * (brick_y - center_y + 1) + 9 * (brick_z - center_z + 1));
  Assert(cache_entry < NEIGHBORHOOD_VOXEL_COUNT);
  u32 brick_index = cache->brick_index[cache_entry];
  if (brick_index == UNKNOWN_INDEX) {
    brick_index = voxel_store_find_brick(store, brick_key_pack(brick_x, brick_y, brick_z));
    cache->brick_index[cache_entry] = brick_index;
  }
  if (brick_index == INVALID_INDEX) return INVALID_INDEX;
  const Brick & brick = store.bricks[brick_index];
  const u32 local_index = brick_local_index(voxel_x, voxel_y, voxel_z);
  if ((brick.occupancy & (1ULL << local_index)) == 0U) return INVALID_INDEX;
  return brick.voxel_index[local_index];
}

inline f32 neighborhood_bound_squared(const NeighborhoodQuery & query, const NeighborOffset offset)
{
  return query.axis_bound_squared[0][offset.x + 1] + query.axis_bound_squared[1][offset.y + 1] +
         query.axis_bound_squared[2][offset.z + 1];
}

/// Visit the center voxel, then the voxels of the query's octant, then the rest; every non-center voxel
/// only when its box lies closer than bound() (re-read after each visit).
template <typename VisitVoxel, typename CurrentBound>
inline void neighborhood_traverse(const VoxelStore & store, BrickNeighborhoodCache * cache,
  const NeighborhoodQuery & query, VisitVoxel && visit_voxel, CurrentBound && current_bound)
{
  const u32 center_index = neighborhood_voxel_index(store, cache, query, NeighborOffset{0, 0, 0, 0});
  if (center_index != INVALID_INDEX) visit_voxel(center_index);
  f32 bound = current_bound();
  s8 axis_offsets[3][3];
  u32 axis_offset_count[3];
  u32 axis_near_count[3];
  for (u32 axis = 0; axis < 3U; ++axis) {
    const bool below_nearer = query.axis_bound_squared[axis][0] <= query.axis_bound_squared[axis][2];
    const s8 near_offset = below_nearer ? -1 : 1;
    const s8 far_offset = below_nearer ? 1 : -1;
    axis_offsets[axis][0] = 0;
    axis_offset_count[axis] = 1U;
    if (query.axis_bound_squared[axis][near_offset + 1] * PRUNE_BOUND_SCALE < bound) {
      axis_offsets[axis][axis_offset_count[axis]++] = near_offset;
    }
    axis_near_count[axis] = axis_offset_count[axis];
    if (query.axis_bound_squared[axis][far_offset + 1] * PRUNE_BOUND_SCALE < bound) {
      axis_offsets[axis][axis_offset_count[axis]++] = far_offset;
    }
  }
  if (axis_offset_count[0] == 1U && axis_offset_count[1] == 1U && axis_offset_count[2] == 1U) return;
  for (u32 pass = 0; pass < 2U; ++pass) {
    for (u32 index_x = 0; index_x < axis_offset_count[0]; ++index_x) {
      for (u32 index_y = 0; index_y < axis_offset_count[1]; ++index_y) {
        for (u32 index_z = 0; index_z < axis_offset_count[2]; ++index_z) {
          if (index_x == 0U && index_y == 0U && index_z == 0U) continue;
          const bool far_combination =
            index_x >= axis_near_count[0] || index_y >= axis_near_count[1] || index_z >= axis_near_count[2];
          if (far_combination != (pass == 1U)) continue;
          const NeighborOffset offset{axis_offsets[0][index_x], axis_offsets[1][index_y], axis_offsets[2][index_z], 0};
          if (neighborhood_bound_squared(query, offset) * PRUNE_BOUND_SCALE >= bound) continue;
          const u32 voxel_index = neighborhood_voxel_index(store, cache, query, offset);
          if (voxel_index == INVALID_INDEX) continue;
          visit_voxel(voxel_index);
          bound = current_bound();
        }
      }
    }
  }
}

// ---- exact 1-NN over the 3x3x3 voxel block ----

struct NearestNeighbor
{
  f32 distance_squared;
  u32 point_ref;   ///< INVALID_INDEX when no point is closer than the initial bound
};

/// Closest stored point with d2 < distance_squared_bound in the 27 voxels around (x, y, z).
inline NearestNeighbor voxel_store_find_nearest(const VoxelStore & store, BrickNeighborhoodCache * cache,
  const f32 x, const f32 y, const f32 z, const f32 distance_squared_bound)
{
  NeighborhoodQuery query;
  neighborhood_query_init(&query, store, x, y, z);
  const lane_f32 query_x = Set1F32(x);
  const lane_f32 query_y = Set1F32(y);
  const lane_f32 query_z = Set1F32(z);
  lane_f32 best_distance = Set1F32(distance_squared_bound);
  lane_i32 best_ref = Set1I32(static_cast<s32>(INVALID_INDEX));
  f32 best_scalar = distance_squared_bound;
  const auto visit_voxel = [&](const u32 voxel_index) {
    const Voxel & voxel = store.voxels[voxel_index];
    const u32 chunk_count = (voxel.point_count + CHUNK_POINT_COUNT - 1U) >> CHUNK_POINT_SHIFT;
    for (u32 chunk_slot = 0; chunk_slot < chunk_count; ++chunk_slot) {
      const u32 chunk_index = voxel.chunk_index[chunk_slot];
      const PositionChunk & chunk = store.positions[chunk_index];
      for (u32 lane_offset = 0; lane_offset < CHUNK_POINT_COUNT; lane_offset += LANES) {
        const lane_f32 delta_x = Subtract(LoadUnalignedF32(chunk.x + lane_offset), query_x);
        const lane_f32 delta_y = Subtract(LoadUnalignedF32(chunk.y + lane_offset), query_y);
        const lane_f32 delta_z = Subtract(LoadUnalignedF32(chunk.z + lane_offset), query_z);
        const lane_f32 distance_squared =
          MultiplyAdd(delta_z, delta_z, MultiplyAdd(delta_y, delta_y, Multiply(delta_x, delta_x)));
        const mask closer = LessThan(distance_squared, best_distance);
        const lane_i32 point_ref =
          Add(Set1I32(static_cast<s32>((chunk_index << CHUNK_POINT_SHIFT) + lane_offset)), LaneIndexI32());
        best_distance = Select(closer, distance_squared, best_distance);
        best_ref = Select(closer, point_ref, best_ref);
      }
    }
    best_scalar = HorizontalMinimumF32(best_distance);
  };
  neighborhood_traverse(store, cache, query, visit_voxel, [&best_scalar]() { return best_scalar; });
  NearestNeighbor result{distance_squared_bound, INVALID_INDEX};
  if (!(best_scalar < distance_squared_bound)) return result;
  alignas(64) f32 lane_distance[LANES];
  alignas(64) s32 lane_ref[LANES];
  StoreUnalignedF32(lane_distance, best_distance);
  StoreUnalignedI32(lane_ref, best_ref);
  for (s32 lane = 0; lane < LANES; ++lane) {
    if (lane_distance[lane] == best_scalar) {
      result.distance_squared = best_scalar;
      result.point_ref = static_cast<u32>(lane_ref[lane]);
      break;
    }
  }
  return result;
}

/// 1-NN with a certificate: every other candidate of the block lies at least reach_m away from the query.
struct CertifiedNearestNeighbor
{
  f32 distance_squared;
  f32 reach_m;           ///< lower bound on the distance to any non-nearest candidate (<= sqrt of the bound)
  f32 face_margin_m;     ///< distance from the query to the closest face of its voxel, minus a rounding guard
  u32 point_ref;         ///< INVALID_INDEX when no point is closer than the bound
};

/// Rounding guard of reach and face margins [m].
constexpr f32 CERTIFICATE_GUARD_M = 1.0e-5F;

/// Exact 1-NN; voxels are pruned against the running second-best distance so reach_m stays a valid bound.
inline CertifiedNearestNeighbor voxel_store_find_nearest_certified(const VoxelStore & store,
  BrickNeighborhoodCache * cache, const f32 x, const f32 y, const f32 z, const f32 distance_squared_bound)
{
  NeighborhoodQuery query;
  neighborhood_query_init(&query, store, x, y, z);
  const lane_f32 query_x = Set1F32(x);
  const lane_f32 query_y = Set1F32(y);
  const lane_f32 query_z = Set1F32(z);
  const lane_f32 infinity = Set1F32(std::numeric_limits<f32>::infinity());
  lane_f32 first_distance = Set1F32(distance_squared_bound);
  lane_f32 second_distance = Set1F32(distance_squared_bound);
  lane_i32 first_ref = Set1I32(static_cast<s32>(INVALID_INDEX));
  f32 first_scalar = distance_squared_bound;
  f32 second_scalar = distance_squared_bound;
  const auto visit_voxel = [&](const u32 voxel_index) {
    const Voxel & voxel = store.voxels[voxel_index];
    const u32 chunk_count = (voxel.point_count + CHUNK_POINT_COUNT - 1U) >> CHUNK_POINT_SHIFT;
    for (u32 chunk_slot = 0; chunk_slot < chunk_count; ++chunk_slot) {
      const u32 chunk_index = voxel.chunk_index[chunk_slot];
      const PositionChunk & chunk = store.positions[chunk_index];
      for (u32 lane_offset = 0; lane_offset < CHUNK_POINT_COUNT; lane_offset += LANES) {
        const lane_f32 delta_x = Subtract(LoadUnalignedF32(chunk.x + lane_offset), query_x);
        const lane_f32 delta_y = Subtract(LoadUnalignedF32(chunk.y + lane_offset), query_y);
        const lane_f32 delta_z = Subtract(LoadUnalignedF32(chunk.z + lane_offset), query_z);
        const lane_f32 distance_squared =
          MultiplyAdd(delta_z, delta_z, MultiplyAdd(delta_y, delta_y, Multiply(delta_x, delta_x)));
        const mask closer = LessThan(distance_squared, first_distance);
        const lane_i32 point_ref =
          Add(Set1I32(static_cast<s32>((chunk_index << CHUNK_POINT_SHIFT) + lane_offset)), LaneIndexI32());
        second_distance = Minimum(second_distance, Maximum(first_distance, distance_squared));
        first_distance = Select(closer, distance_squared, first_distance);
        first_ref = Select(closer, point_ref, first_ref);
      }
    }
    first_scalar = HorizontalMinimumF32(first_distance);
    const mask at_first = Equal(first_distance, Set1F32(first_scalar));
    const f32 other_first = std::popcount(MaskBits(at_first)) > 1 ? first_scalar
                                                                   : HorizontalMinimumF32(Select(at_first, infinity, first_distance));
    const f32 lane_second = HorizontalMinimumF32(second_distance);
    second_scalar = other_first < lane_second ? other_first : lane_second;
  };
  neighborhood_traverse(store, cache, query, visit_voxel, [&second_scalar]() { return second_scalar; });
  f32 face_margin_squared = query.axis_bound_squared[0][0];
  for (u32 axis = 0; axis < 3U; ++axis) {
    face_margin_squared = std::min(face_margin_squared, std::min(query.axis_bound_squared[axis][0],
      query.axis_bound_squared[axis][2]));
  }
  CertifiedNearestNeighbor result{distance_squared_bound, 0.0F, 0.0F, INVALID_INDEX};
  result.face_margin_m = std::sqrt(face_margin_squared) - CERTIFICATE_GUARD_M;
  if (!(first_scalar < distance_squared_bound)) return result;
  alignas(64) f32 lane_distance[LANES];
  alignas(64) s32 lane_ref[LANES];
  StoreUnalignedF32(lane_distance, first_distance);
  StoreUnalignedI32(lane_ref, first_ref);
  for (s32 lane = 0; lane < LANES; ++lane) {
    if (lane_distance[lane] == first_scalar) {
      result.point_ref = static_cast<u32>(lane_ref[lane]);
      break;
    }
  }
  result.distance_squared = first_scalar;
  result.reach_m = std::sqrt(second_scalar) * (1.0F - 1.0e-6F) - CERTIFICATE_GUARD_M;
  return result;
}

// ---- exact k-NN over the 3x3x3 voxel block ----

/// Unsorted k smallest candidates with their positions; worst entry tracked for replacement.
struct NeighborSet
{
  f32 distance_squared[NEIGHBOR_COUNT_MAX];
  f32 x[NEIGHBOR_COUNT_MAX];
  f32 y[NEIGHBOR_COUNT_MAX];
  f32 z[NEIGHBOR_COUNT_MAX];
  u32 count;
  u32 count_max;
  u32 worst_index;
  f32 worst_distance_squared;   ///< +inf until count == count_max
};

inline void neighbor_set_refresh_worst(NeighborSet * set)
{
  u32 worst_index = 0U;
  f32 worst = set->distance_squared[0];
  for (u32 entry = 1; entry < set->count; ++entry) {
    if (set->distance_squared[entry] > worst) {
      worst = set->distance_squared[entry];
      worst_index = entry;
    }
  }
  set->worst_index = worst_index;
  set->worst_distance_squared = worst;
}

inline void neighbor_set_offer(NeighborSet * set, const f32 distance_squared, const f32 x, const f32 y, const f32 z)
{
  if (set->count < set->count_max) {
    set->distance_squared[set->count] = distance_squared;
    set->x[set->count] = x;
    set->y[set->count] = y;
    set->z[set->count] = z;
    ++set->count;
    if (set->count == set->count_max) neighbor_set_refresh_worst(set);
    return;
  }
  if (!(distance_squared < set->worst_distance_squared)) return;
  const u32 entry = set->worst_index;
  set->distance_squared[entry] = distance_squared;
  set->x[entry] = x;
  set->y[entry] = y;
  set->z[entry] = z;
  neighbor_set_refresh_worst(set);
}

inline void voxel_store_find_k_nearest(const VoxelStore & store, BrickNeighborhoodCache * cache, const f32 x,
  const f32 y, const f32 z, NeighborSet * set)
{
  Assert(set->count_max > 0U);
  Assert(set->count_max <= NEIGHBOR_COUNT_MAX);
  set->count = 0U;
  set->worst_index = 0U;
  set->worst_distance_squared = std::numeric_limits<f32>::infinity();
  NeighborhoodQuery query;
  neighborhood_query_init(&query, store, x, y, z);
  const lane_f32 query_x = Set1F32(x);
  const lane_f32 query_y = Set1F32(y);
  const lane_f32 query_z = Set1F32(z);
  const auto visit_voxel = [&](const u32 voxel_index) {
    const Voxel & voxel = store.voxels[voxel_index];
    const u32 chunk_count = (voxel.point_count + CHUNK_POINT_COUNT - 1U) >> CHUNK_POINT_SHIFT;
    for (u32 chunk_slot = 0; chunk_slot < chunk_count; ++chunk_slot) {
      const PositionChunk & chunk = store.positions[voxel.chunk_index[chunk_slot]];
      for (u32 lane_offset = 0; lane_offset < CHUNK_POINT_COUNT; lane_offset += LANES) {
        const lane_f32 delta_x = Subtract(LoadUnalignedF32(chunk.x + lane_offset), query_x);
        const lane_f32 delta_y = Subtract(LoadUnalignedF32(chunk.y + lane_offset), query_y);
        const lane_f32 delta_z = Subtract(LoadUnalignedF32(chunk.z + lane_offset), query_z);
        const lane_f32 distance_squared =
          MultiplyAdd(delta_z, delta_z, MultiplyAdd(delta_y, delta_y, Multiply(delta_x, delta_x)));
        u32 candidate_bits = MaskBits(LessThan(distance_squared, Set1F32(set->worst_distance_squared)));
        if (candidate_bits == 0U) continue;
        alignas(64) f32 lane_distance[LANES];
        StoreUnalignedF32(lane_distance, distance_squared);
        for (u32 bit_count = 0; bit_count < static_cast<u32>(LANES) && candidate_bits != 0U; ++bit_count) {
          const u32 lane = static_cast<u32>(std::countr_zero(candidate_bits));
          candidate_bits &= candidate_bits - 1U;
          const u32 chunk_lane = lane_offset + lane;
          neighbor_set_offer(set, lane_distance[lane], chunk.x[chunk_lane], chunk.y[chunk_lane], chunk.z[chunk_lane]);
        }
      }
    }
  };
  neighborhood_traverse(store, cache, query, visit_voxel, [set]() { return set->worst_distance_squared; });
}

// ---- covariance estimation ----

/// Symmetric 3x3 matrix entries xx, xy, xz, yy, yz, zz.
struct SymmetricMatrix3
{
  f32 xx;
  f32 xy;
  f32 xz;
  f32 yy;
  f32 yz;
  f32 zz;
};

/// Neighbor selection of the covariance estimate.
enum class NeighborPassMode : u8
{
  SINGLE_PASS = 0,  ///< k nearest (FAR-LIO add_points, CUDA update_points)
  DOUBLE_PASS = 1   ///< FAR-LIO CPU update_points: second k-NN pass over a full set duplicates the ceil(k/2) nearest
};

/// Neighbor count searched for a requested k under the pass mode.
inline u32 neighbor_pass_search_count(const NeighborPassMode mode, const u32 neighbor_count)
{
  return mode == NeighborPassMode::DOUBLE_PASS ? (neighbor_count + 1U) / 2U : neighbor_count;
}

/// Weighted sample covariance of the neighbor set; weights 2 (1 for the farthest when k is odd) in DOUBLE_PASS.
inline SymmetricMatrix3 neighbor_set_covariance(
  const NeighborSet & set, const NeighborPassMode mode, const u32 neighbor_count)
{
  f32 weight[NEIGHBOR_COUNT_MAX];
  f32 weight_sum = 0.0F;
  for (u32 entry = 0; entry < set.count; ++entry) {
    weight[entry] = 1.0F;
    if (mode == NeighborPassMode::DOUBLE_PASS) {
      const bool single_copy = (neighbor_count & 1U) != 0U && entry == set.worst_index;
      weight[entry] = single_copy ? 1.0F : 2.0F;
    }
    weight_sum += weight[entry];
  }
  f32 sum_x = 0.0F;
  f32 sum_y = 0.0F;
  f32 sum_z = 0.0F;
  for (u32 entry = 0; entry < set.count; ++entry) {
    sum_x += weight[entry] * set.x[entry];
    sum_y += weight[entry] * set.y[entry];
    sum_z += weight[entry] * set.z[entry];
  }
  const f32 mean_x = sum_x / weight_sum;
  const f32 mean_y = sum_y / weight_sum;
  const f32 mean_z = sum_z / weight_sum;
  SymmetricMatrix3 covariance{};
  for (u32 entry = 0; entry < set.count; ++entry) {
    const f32 delta_x = set.x[entry] - mean_x;
    const f32 delta_y = set.y[entry] - mean_y;
    const f32 delta_z = set.z[entry] - mean_z;
    covariance.xx += weight[entry] * delta_x * delta_x;
    covariance.xy += weight[entry] * delta_x * delta_y;
    covariance.xz += weight[entry] * delta_x * delta_z;
    covariance.yy += weight[entry] * delta_y * delta_y;
    covariance.yz += weight[entry] * delta_y * delta_z;
    covariance.zz += weight[entry] * delta_z * delta_z;
  }
  covariance.xx /= weight_sum;
  covariance.xy /= weight_sum;
  covariance.xz /= weight_sum;
  covariance.yy /= weight_sum;
  covariance.yz /= weight_sum;
  covariance.zz /= weight_sum;
  return covariance;
}

/// Frobenius regularization: (C^-1 / |C^-1|_F)^-1 = |C^-1|_F C with C = cov + lambda I.
inline SymmetricMatrix3 covariance_regularize_frobenius(const SymmetricMatrix3 & covariance)
{
  SymmetricMatrix3 regularized = covariance;
  regularized.xx += FROBENIUS_LAMBDA;
  regularized.yy += FROBENIUS_LAMBDA;
  regularized.zz += FROBENIUS_LAMBDA;
  const f32 cofactor_xx = regularized.yy * regularized.zz - regularized.yz * regularized.yz;
  const f32 cofactor_xy = regularized.xz * regularized.yz - regularized.xy * regularized.zz;
  const f32 cofactor_xz = regularized.xy * regularized.yz - regularized.xz * regularized.yy;
  const f32 cofactor_yy = regularized.xx * regularized.zz - regularized.xz * regularized.xz;
  const f32 cofactor_yz = regularized.xy * regularized.xz - regularized.xx * regularized.yz;
  const f32 cofactor_zz = regularized.xx * regularized.yy - regularized.xy * regularized.xy;
  const f32 determinant =
    regularized.xx * cofactor_xx + regularized.xy * cofactor_xy + regularized.xz * cofactor_xz;
  const f32 cofactor_norm_squared = cofactor_xx * cofactor_xx + cofactor_yy * cofactor_yy +
    cofactor_zz * cofactor_zz +
    2.0F * (cofactor_xy * cofactor_xy + cofactor_xz * cofactor_xz + cofactor_yz * cofactor_yz);
  const f32 scale = std::sqrt(cofactor_norm_squared) / std::fabs(determinant);
  regularized.xx *= scale;
  regularized.xy *= scale;
  regularized.xz *= scale;
  regularized.yy *= scale;
  regularized.yz *= scale;
  regularized.zz *= scale;
  return regularized;
}

inline void covariance_chunk_store(CovarianceChunk * chunk, const u32 lane, const SymmetricMatrix3 & covariance)
{
  chunk->xx[lane] = covariance.xx;
  chunk->xy[lane] = covariance.xy;
  chunk->xz[lane] = covariance.xz;
  chunk->yy[lane] = covariance.yy;
  chunk->yz[lane] = covariance.yz;
  chunk->zz[lane] = covariance.zz;
}

inline SymmetricMatrix3 covariance_chunk_load(const CovarianceChunk & chunk, const u32 lane)
{
  return {chunk.xx[lane], chunk.xy[lane], chunk.xz[lane], chunk.yy[lane], chunk.yz[lane], chunk.zz[lane]};
}

}  // namespace tam::core::state::turbo
