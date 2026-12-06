/**
 * @file turbo_voxel_hash_map.hpp
 * @brief CPU MapHandler backend on the brick-indexed turbo voxel store (drop-in for VoxelHashMap).
 */
#pragma once

#include <tum_turbo_base/alloc.hpp>
#include <tum_turbo_base/pipeline.hpp>
#include <tum_turbo_base/simd.hpp>

#include <algorithm>
#include <bit>
#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <sophus/se3.hpp>
#include <variant>
#include <vector>

#include "map_handler/map_handler_base.hpp"
#include "map_handler/turbo/turbo_voxel_store.hpp"

namespace tam::core::state
{
namespace turbo
{
constexpr u32 COVARIANCE_TASK_POINT_COUNT = 256U;
constexpr u32 FRAME_POINT_COUNT_MAX = 1U << 18U;
constexpr u32 WORKER_THREAD_COUNT_MAX = 256U;
/// Helpers spin this long for the next Run() before they park (covers GN iteration gaps).
constexpr u32 WORKER_POOL_SPIN_US = 100U;

/// One pool per thread count, shared by every turbo map and registration handler of the process.
inline std::shared_ptr<tum_turbo::WorkerPool> worker_pool_shared(const std::size_t thread_count)
{
  if (thread_count <= 1U) return {};
  AlwaysAssert(thread_count <= WORKER_THREAD_COUNT_MAX);
  static std::mutex registry_mutex;
  static std::weak_ptr<tum_turbo::WorkerPool> registry[WORKER_THREAD_COUNT_MAX + 1U];
  const std::lock_guard<std::mutex> lock(registry_mutex);
  std::shared_ptr<tum_turbo::WorkerPool> pool = registry[thread_count].lock();
  if (!pool) {
    pool = std::make_shared<tum_turbo::WorkerPool>(
      static_cast<unsigned>(thread_count - 1U), "turbo_pool", WORKER_POOL_SPIN_US);
    registry[thread_count] = pool;
  }
  return pool;
}


inline VoxelStoreCapacity voxel_store_frame_capacity()
{
  return {FRAME_POINT_COUNT_MAX, 1U << 18U, 1U << 18U, 1U << 16U, 1U << 17U, 64ULL << 20U};
}

inline VoxelStoreCapacity voxel_store_map_capacity()
{
  return {FRAME_POINT_COUNT_MAX, 1U << 20U, 1U << 21U, 1U << 18U, 1U << 19U, 128ULL << 20U};
}

inline CovarianceRegularization covariance_regularization_from(const types::CovRegularizationType type)
{
  switch (type) {
    case types::CovRegularizationType::SVD:
      return CovarianceRegularization::SVD;
    case types::CovRegularizationType::MIN_EIGENVALUE:
      return CovarianceRegularization::MIN_EIGENVALUE;
    case types::CovRegularizationType::FROBENIUS:
    default:
      return CovarianceRegularization::FROBENIUS;
  }
}

/// SVD / MIN_EIGENVALUE regularization exactly as MapHandler::set_normal_covariance.
inline SymmetricMatrix3 covariance_regularize_eigen(
  const SymmetricMatrix3 & covariance, const CovarianceRegularization regularization)
{
  Eigen::Matrix3f matrix;
  matrix << covariance.xx, covariance.xy, covariance.xz, covariance.xy, covariance.yy, covariance.yz,
    covariance.xz, covariance.yz, covariance.zz;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver;
  solver.computeDirect(matrix);
  Eigen::Vector3f values(1.0e-3F, 1.0F, 1.0F);
  if (regularization == CovarianceRegularization::MIN_EIGENVALUE) {
    values = solver.eigenvalues().cwiseMax(1.0e-3F);
  }
  const Eigen::Matrix3f result = solver.eigenvectors() * values.asDiagonal() * solver.eigenvectors().transpose();
  return {result(0, 0), result(0, 1), result(0, 2), result(1, 1), result(1, 2), result(2, 2)};
}

/// k-NN covariances of the points referenced by new_point_refs[begin, end).
template <CovarianceRegularization REGULARIZATION>
inline void voxel_store_covariance_range(VoxelStore * store, const u32 neighbor_count, const NeighborPassMode mode,
  const u32 begin_index, const u32 end_index, const PointSink * sink)
{
  BrickNeighborhoodCache cache;
  brick_cache_reset(&cache);
  NeighborSet neighbors;
  neighbors.count_max = neighbor_pass_search_count(mode, neighbor_count);
  for (u32 ref_index = begin_index; ref_index < end_index; ++ref_index) {
    const u32 point_ref = store->new_point_refs[ref_index];
    const u32 chunk_index = point_ref_chunk(point_ref);
    const u32 lane = point_ref_lane(point_ref);
    const PositionChunk & chunk = store->positions[chunk_index];
    voxel_store_find_k_nearest(*store, &cache, chunk.x[lane], chunk.y[lane], chunk.z[lane], &neighbors);
    SymmetricMatrix3 covariance{};
    if (neighbors.count >= neighbors.count_max) {
      covariance = neighbor_set_covariance(neighbors, mode, neighbor_count);
      if constexpr (REGULARIZATION == CovarianceRegularization::FROBENIUS) {
        covariance = covariance_regularize_frobenius(covariance);
      } else {
        covariance = covariance_regularize_eigen(covariance, REGULARIZATION);
      }
    }
    covariance_chunk_store(&store->covariances[chunk_index], lane, covariance);
    if (sink == nullptr) continue;
    sink->x[ref_index] = chunk.x[lane];
    sink->y[ref_index] = chunk.y[lane];
    sink->z[ref_index] = chunk.z[lane];
    sink->covariance[0][ref_index] = covariance.xx;
    sink->covariance[1][ref_index] = covariance.xy;
    sink->covariance[2][ref_index] = covariance.xz;
    sink->covariance[3][ref_index] = covariance.yy;
    sink->covariance[4][ref_index] = covariance.yz;
    sink->covariance[5][ref_index] = covariance.zz;
  }
}

template <CovarianceRegularization REGULARIZATION>
inline void voxel_store_compute_covariances_with(VoxelStore * store, const u32 neighbor_count,
  const NeighborPassMode mode, tum_turbo::WorkerPool * pool, const PointSink * sink)
{
  const u32 point_count = store->new_point_count;
  const u32 task_count = (point_count + COVARIANCE_TASK_POINT_COUNT - 1U) / COVARIANCE_TASK_POINT_COUNT;
  parallel_run(pool, task_count, [store, neighbor_count, mode, point_count, sink](const u32 task_index) {
    const u32 begin_index = task_index * COVARIANCE_TASK_POINT_COUNT;
    const u32 end_index = std::min(point_count, begin_index + COVARIANCE_TASK_POINT_COUNT);
    voxel_store_covariance_range<REGULARIZATION>(store, neighbor_count, mode, begin_index, end_index, sink);
  });
}

/// Covariances of the points referenced by new_point_refs (parallel); optionally copied into sink.
inline void voxel_store_compute_covariances(VoxelStore * store, const u32 neighbor_count,
  const CovarianceRegularization regularization, const NeighborPassMode mode, tum_turbo::WorkerPool * pool,
  const PointSink * sink = nullptr)
{
  Assert(neighbor_count > 0U);
  Assert(neighbor_count <= NEIGHBOR_COUNT_MAX);
  Assert(sink == nullptr || store->new_point_count <= sink->capacity);
  switch (regularization) {
    case CovarianceRegularization::SVD:
      voxel_store_compute_covariances_with<CovarianceRegularization::SVD>(store, neighbor_count, mode, pool, sink);
      break;
    case CovarianceRegularization::MIN_EIGENVALUE:
      voxel_store_compute_covariances_with<CovarianceRegularization::MIN_EIGENVALUE>(
        store, neighbor_count, mode, pool, sink);
      break;
    case CovarianceRegularization::FROBENIUS:
    default:
      voxel_store_compute_covariances_with<CovarianceRegularization::FROBENIUS>(
        store, neighbor_count, mode, pool, sink);
      break;
  }
}

/// Positions of the points referenced by new_point_refs into sink (no covariances).
inline void voxel_store_copy_positions(const VoxelStore & store, tum_turbo::WorkerPool * pool, const PointSink & sink)
{
  const u32 point_count = store.new_point_count;
  Assert(point_count <= sink.capacity);
  const u32 task_count = (point_count + COVARIANCE_TASK_POINT_COUNT - 1U) / COVARIANCE_TASK_POINT_COUNT;
  parallel_run(pool, task_count, [&store, &sink, point_count](const u32 task_index) {
    const u32 begin_index = task_index * COVARIANCE_TASK_POINT_COUNT;
    const u32 end_index = std::min(point_count, begin_index + COVARIANCE_TASK_POINT_COUNT);
    for (u32 ref_index = begin_index; ref_index < end_index; ++ref_index) {
      const u32 point_ref = store.new_point_refs[ref_index];
      const PositionChunk & chunk = store.positions[point_ref_chunk(point_ref)];
      sink.x[ref_index] = chunk.x[point_ref_lane(point_ref)];
      sink.y[ref_index] = chunk.y[point_ref_lane(point_ref)];
      sink.z[ref_index] = chunk.z[point_ref_lane(point_ref)];
    }
  });
}

}  // namespace turbo

template <typename TConfig>
class TurboVoxelHashMap : public MapHandler<TConfig>
{
  static_assert(TConfig::MAX_POINTS_PER_VOXEL <= static_cast<int16_t>(turbo::VOXEL_POINT_COUNT_MAX));
  static_assert(TConfig::NUM_NEIGHBORS <= static_cast<int16_t>(turbo::NEIGHBOR_COUNT_MAX));

public:
  static std::unique_ptr<MapHandler<TConfig>> from_config(
    tam::pmg::ParamReferenceManager * pmg, tam::tsl::ReferenceLogger * logger)
  {
    return std::unique_ptr<TurboVoxelHashMap<TConfig>>(new TurboVoxelHashMap<TConfig>(pmg, logger));
  }

  static std::unique_ptr<MapHandler<TConfig>> from_config(const types::MapConfig & config, const types::MapDebug & debug)
  {
    return std::unique_ptr<TurboVoxelHashMap<TConfig>>(new TurboVoxelHashMap<TConfig>(config, debug));
  }

  ~TurboVoxelHashMap() override
  {
    turbo::voxel_store_destroy(&store_a_);
    turbo::voxel_store_destroy(&store_b_);
  }

  TurboVoxelHashMap(const TurboVoxelHashMap &) = delete;
  TurboVoxelHashMap & operator=(const TurboVoxelHashMap &) = delete;

  void clear() override
  {
    ensure_store(&store_a_);
    turbo::voxel_store_clear(&store_a_);
    if (store_b_.initialized) turbo::voxel_store_clear(&store_b_);
    this->debug_.num_voxel = 0;
    this->debug_.num_points = 0;
  }

  bool empty() const override { return active_store().live_point_count == 0U; }

  std::size_t num_points() const override { return active_store().live_point_count; }

  types::Correspondence<TConfig> search_closest_neighbor(
    const types::Point<TConfig> & point, [[maybe_unused]] const int16_t adjacent_voxels = 1) const override
  {
    Assert(adjacent_voxels == 1);
    types::Correspondence<TConfig> correspondence{};
    correspondence.frame = point;
    correspondence.distance = std::numeric_limits<float>::infinity();
    if (!active_store().initialized) return correspondence;
    turbo::BrickNeighborhoodCache cache;
    turbo::brick_cache_reset(&cache);
    const turbo::NearestNeighbor nearest = turbo::voxel_store_find_nearest(active_store(), &cache, point.pos.x(),
      point.pos.y(), point.pos.z(), std::numeric_limits<f32>::infinity());
    if (nearest.point_ref == turbo::INVALID_INDEX) return correspondence;
    correspondence.map = point_from_ref(active_store(), nearest.point_ref);
    correspondence.distance = nearest.distance_squared;
    return correspondence;
  }

  void add_points(const std::vector<types::Point<types::Point_XYZ>> & points,
    const std::variant<int16_t, types::AdaptiveMapDensity> & map_density = TConfig::MAX_POINTS_PER_VOXEL,
    const int16_t adjacent_voxels = 1, const int16_t num_neighbors = TConfig::NUM_NEIGHBORS,
    const bool use_active_map = true) override
  {
    insert_records(reinterpret_cast<const u8 *>(points.data()), sizeof(types::Point<types::Point_XYZ>),
      static_cast<u32>(points.size()), nullptr, map_density, adjacent_voxels, num_neighbors, use_active_map);
  }

  void update_points(const std::vector<types::Point<TConfig>> & points, const Sophus::SE3f & pose,
    const std::variant<int16_t, types::AdaptiveMapDensity> & map_density = TConfig::MAX_POINTS_PER_VOXEL,
    const int16_t adjacent_voxels = 1, const int16_t num_neighbors = TConfig::NUM_NEIGHBORS) override
  {
    const auto start = std::chrono::steady_clock::now();
    const Eigen::Matrix3f rotation = pose.rotationMatrix();
    const Eigen::Vector3f translation = pose.translation();
    turbo::RigidTransform transform{};
    for (u32 row = 0; row < 3U; ++row) {
      for (u32 column = 0; column < 3U; ++column) transform.rotation[3U * row + column] = rotation(row, column);
      transform.translation[row] = translation(row);
    }
    insert_records(reinterpret_cast<const u8 *>(points.data()), sizeof(types::Point<TConfig>),
      static_cast<u32>(points.size()), &transform, map_density, adjacent_voxels, num_neighbors, true,
      update_pass_mode_);
    remove_far_points(translation);
    this->debug_.update_time =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  }

  types::AdaptiveMapDensity get_density(double range) override
  {
    const turbo::VoxelStore & store = active_store();
    const f64 origin[3] = {0.0, 0.0, 0.0};
    const double range_squared = range * range;
    u64 voxel_count = 0U;
    u64 point_count = 0U;
    for (u32 brick_index = 0; brick_index < store.brick_high_water; ++brick_index) {
      const turbo::Brick & brick = store.bricks[brick_index];
      if (brick.key == turbo::EMPTY_BRICK_KEY) continue;
      const turbo::BrickRange brick_range = turbo::brick_range_classify(store, brick.key, origin, range);
      if (brick_range == turbo::BrickRange::OUTSIDE) continue;
      if (brick_range == turbo::BrickRange::INSIDE) {
        voxel_count += static_cast<u64>(std::popcount(brick.occupancy));
        point_count += brick.point_count;
        continue;
      }
      u64 occupancy = brick.occupancy;
      for (u32 bit_count = 0; bit_count < turbo::BRICK_VOXEL_COUNT && occupancy != 0U; ++bit_count) {
        const u32 local_index = static_cast<u32>(std::countr_zero(occupancy));
        occupancy &= occupancy - 1U;
        const turbo::Voxel & voxel = store.voxels[brick.voxel_index[local_index]];
        const turbo::PositionChunk & chunk = store.positions[voxel.chunk_index[0]];
        const f32 norm_squared = chunk.x[0] * chunk.x[0] + chunk.y[0] * chunk.y[0] + chunk.z[0] * chunk.z[0];
        if (static_cast<double>(norm_squared) < range_squared) {
          ++voxel_count;
          point_count += voxel.point_count;
        }
      }
    }
    types::AdaptiveMapDensity density{};
    density.range = static_cast<float>(range);
    density.max_points = voxel_count > 0U ? static_cast<std::int16_t>(point_count / voxel_count) : 0;
    density.min_points = TConfig::NUM_NEIGHBORS;
    density.max_points_scale = -0.03f;
    density.valid = density.max_points > 0;
    return density;
  }

  std::vector<types::Point<TConfig>> get_cloud() const override
  {
    const turbo::VoxelStore & store = active_store();
    std::vector<types::Point<TConfig>> cloud;
    cloud.reserve(store.live_point_count);
    for (u32 voxel_index = 0; voxel_index < store.voxel_high_water; ++voxel_index) {
      const turbo::Voxel & voxel = store.voxels[voxel_index];
      if (voxel.brick_index == turbo::INVALID_INDEX) continue;
      for (u32 point_index = 0; point_index < voxel.point_count; ++point_index) {
        const u32 chunk_index = voxel.chunk_index[point_index >> turbo::CHUNK_POINT_SHIFT];
        const u32 lane = point_index & (turbo::CHUNK_POINT_COUNT - 1U);
        cloud.emplace_back(point_from_ref(store, (chunk_index << turbo::CHUNK_POINT_SHIFT) | lane));
      }
    }
    return cloud;
  }

  /// Neighbor pointer lists are not materialized by the turbo store.
  std::vector<types::Neighbors<TConfig>> get_neighbors() const override { return {}; }

  void switch_active_map() override
  {
    this->map_a_active_.store(!this->map_a_active_.load());
    this->debug_.points_added = static_cast<std::int64_t>(this->num_points());
    this->debug_.voxel_added = active_store().live_voxel_count;
    this->debug_.num_voxel = this->debug_.voxel_added;
    this->debug_.num_points = this->debug_.points_added;
  }

  // ---- turbo fast path (non-virtual) ----

  const turbo::VoxelStore & active_store() const { return this->map_a_active_.load() ? store_a_ : store_b_; }

  /// Insert strided XYZ records (optionally transformed) with FAR-LIO add_points semantics, then covariances.
  void insert_records(const u8 * records, const uptr record_stride_bytes, const u32 record_count,
    const turbo::RigidTransform * transform, const std::variant<int16_t, types::AdaptiveMapDensity> & map_density,
    [[maybe_unused]] const int16_t adjacent_voxels, const int16_t num_neighbors, const bool use_active_map,
    const turbo::NeighborPassMode pass_mode = turbo::NeighborPassMode::SINGLE_PASS)
  {
    Assert(adjacent_voxels == 1);
    turbo::VoxelStore * store = use_active_map ? active_store_mutable() : inactive_store_mutable();
    ensure_store(store);
    if (this->config_.frame_map || !use_active_map) turbo::voxel_store_clear(store);
    const u32 voxel_count_before = store->live_voxel_count;
    turbo::voxel_store_insert_records(
      store, density_rule_from(map_density), records, record_stride_bytes, record_count, transform, pool_.get());
    if constexpr (types::HASNORMALCOV<TConfig>) {
      const auto start = std::chrono::steady_clock::now();
      const int16_t neighbor_count = std::min(num_neighbors, TConfig::NUM_NEIGHBORS);
      turbo::voxel_store_compute_covariances(store, static_cast<u32>(neighbor_count),
        turbo::covariance_regularization_from(this->cov_regularization_type_), pass_mode, pool_.get());
      if (use_active_map) {
        this->debug_.normal_cov_time =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
      }
    } else {
      (void)num_neighbors;
      (void)pass_mode;
    }
    if (!use_active_map) return;
    debug_store_insertion(*store, voxel_count_before);
  }

  /// Frame map: rebuild from records, then write every point (Morton brick order) and its covariance into sink.
  void insert_frame(const u8 * records, const uptr record_stride_bytes, const u32 record_count,
    const turbo::PointSink & sink)
  {
    Assert(this->config_.frame_map);
    turbo::VoxelStore * store = active_store_mutable();
    ensure_store(store);
    turbo::voxel_store_clear(store);
    const turbo::VoxelDensityRule rule = density_rule_from(TConfig::MAX_POINTS_PER_VOXEL);
    turbo::voxel_store_insert_records(store, rule, records, record_stride_bytes, record_count, nullptr, pool_.get());
    turbo::voxel_store_refs_from_brick_order(store, pool_.get());
    if constexpr (types::HASNORMALCOV<TConfig>) {
      turbo::voxel_store_compute_covariances(store, static_cast<u32>(TConfig::NUM_NEIGHBORS),
        turbo::covariance_regularization_from(this->cov_regularization_type_), turbo::NeighborPassMode::SINGLE_PASS,
        pool_.get(), &sink);
    } else {
      turbo::voxel_store_copy_positions(*store, pool_.get(), sink);
    }
    debug_store_insertion(*store, 0U);
  }

  /// Points dropped because a fixed store capacity was exhausted (active store).
  u64 dropped_point_count() const { return active_store().dropped_point_count; }

  /// Covariance neighbor selection of update_points: SINGLE_PASS = FAR-LIO CUDA (default), DOUBLE_PASS = FAR-LIO CPU.
  void set_update_pass_mode(const turbo::NeighborPassMode mode) { update_pass_mode_ = mode; }

  /// Share the caller's pool (frame map of a registration handler).
  void set_worker_pool(std::shared_ptr<tum_turbo::WorkerPool> pool) { pool_ = std::move(pool); }

protected:
  TurboVoxelHashMap(tam::pmg::ParamReferenceManager * pmg, tam::tsl::ReferenceLogger * logger)
  : MapHandler<TConfig>(pmg, logger)
  {
  }

  TurboVoxelHashMap(const types::MapConfig & config, const types::MapDebug & debug)
  : MapHandler<TConfig>(config, debug)
  {
    ensure_store(&store_a_);
  }

  void search_closest_neighbors(types::Neighbors<TConfig> & point, [[maybe_unused]] const int16_t adjacent_voxels,
    const int16_t num_neighbors, const bool use_active_map = true) const override
  {
    const turbo::VoxelStore & store = use_active_map ? active_store() : inactive_store();
    turbo::BrickNeighborhoodCache cache;
    turbo::brick_cache_reset(&cache);
    turbo::NeighborSet neighbors;
    neighbors.count_max = static_cast<u32>(std::min<int16_t>(num_neighbors, TConfig::NUM_NEIGHBORS));
    const Eigen::Vector3f & position = point.point->pos;
    turbo::voxel_store_find_k_nearest(store, &cache, position.x(), position.y(), position.z(), &neighbors);
    point.num_neighbors = static_cast<std::uint8_t>(neighbors.count);
    for (u32 entry = 0; entry < neighbors.count; ++entry) {
      point.neighbor[entry] = nullptr;
      point.distance[entry] = std::sqrt(neighbors.distance_squared[entry]);
    }
  }

  void allocate_memory([[maybe_unused]] const bool update_map, [[maybe_unused]] const size_t size) override {}

  void init_workers(const std::size_t num_threads) override
  {
    ensure_store(&store_a_);
    if (!pool_) pool_ = turbo::worker_pool_shared(num_threads);
  }

private:
  void debug_store_insertion(const turbo::VoxelStore & store, const u32 voxel_count_before)
  {
    this->debug_.points_added = store.new_point_count;
    this->debug_.voxel_added = static_cast<std::int64_t>(store.live_voxel_count) - voxel_count_before;
    this->debug_.num_voxel = store.live_voxel_count;
    this->debug_.num_points = static_cast<std::int64_t>(store.live_point_count);
  }

  void ensure_store(turbo::VoxelStore * store)
  {
    if (store->initialized) return;
    const turbo::VoxelStoreCapacity capacity =
      this->config_.frame_map ? turbo::voxel_store_frame_capacity() : turbo::voxel_store_map_capacity();
    AlwaysAssert(turbo::voxel_store_init(store, capacity, this->config_.voxel_size, this->get_resolution()));
  }

  turbo::VoxelStore * active_store_mutable() { return this->map_a_active_.load() ? &store_a_ : &store_b_; }

  const turbo::VoxelStore & inactive_store() const { return this->map_a_active_.load() ? store_b_ : store_a_; }

  /// The second store of the async double buffer is created on first use.
  turbo::VoxelStore * inactive_store_mutable()
  {
    turbo::VoxelStore * store = this->map_a_active_.load() ? &store_b_ : &store_a_;
    ensure_store(store);
    return store;
  }

  turbo::VoxelDensityRule density_rule_from(const std::variant<int16_t, types::AdaptiveMapDensity> & map_density) const
  {
    turbo::VoxelDensityRule rule{};
    if (std::holds_alternative<types::AdaptiveMapDensity>(map_density)) {
      const types::AdaptiveMapDensity & density = std::get<types::AdaptiveMapDensity>(map_density);
      rule.adaptive = true;
      rule.origin_x = density.origin.x();
      rule.origin_y = density.origin.y();
      rule.origin_z = density.origin.z();
      rule.range_m = density.range;
      rule.max_points_scale = density.max_points_scale;
      rule.max_points = density.max_points;
      rule.min_points = density.min_points;
    } else {
      rule.adaptive = false;
      rule.max_points = std::get<int16_t>(map_density);
    }
    return rule;
  }

  /// FAR-LIO rule: a voxel goes when its first point is >= max_distance from origin; bricks decided whole.
  void remove_far_points(const Eigen::Vector3f & origin)
  {
    turbo::VoxelStore * store = active_store_mutable();
    const double max_distance_squared = this->config_.max_distance * this->config_.max_distance;
    const f64 origin_m[3] = {origin.x(), origin.y(), origin.z()};
    const u64 points_before = store->live_point_count;
    u32 removed_voxel_count = 0U;
    for (u32 brick_index = 0; brick_index < store->brick_high_water; ++brick_index) {
      const turbo::Brick & brick = store->bricks[brick_index];
      if (brick.key == turbo::EMPTY_BRICK_KEY) continue;
      const turbo::BrickRange brick_range =
        turbo::brick_range_classify(*store, brick.key, origin_m, this->config_.max_distance);
      if (brick_range == turbo::BrickRange::INSIDE) continue;
      u64 occupancy = brick.occupancy;
      for (u32 bit_count = 0; bit_count < turbo::BRICK_VOXEL_COUNT && occupancy != 0U; ++bit_count) {
        const u32 local_index = static_cast<u32>(std::countr_zero(occupancy));
        occupancy &= occupancy - 1U;
        const u32 voxel_index = brick.voxel_index[local_index];
        bool remove = brick_range == turbo::BrickRange::OUTSIDE;
        if (!remove) {
          const turbo::Voxel & voxel = store->voxels[voxel_index];
          const turbo::PositionChunk & chunk = store->positions[voxel.chunk_index[0]];
          const f32 delta_x = chunk.x[0] - origin.x();
          const f32 delta_y = chunk.y[0] - origin.y();
          const f32 delta_z = chunk.z[0] - origin.z();
          const f32 distance_squared = delta_x * delta_x + delta_y * delta_y + delta_z * delta_z;
          remove = static_cast<double>(distance_squared) >= max_distance_squared;
        }
        if (!remove) continue;
        turbo::voxel_store_erase_voxel(store, voxel_index);
        ++removed_voxel_count;
      }
    }
    this->debug_.voxel_removed = removed_voxel_count;
    this->debug_.num_voxel = store->live_voxel_count;
    this->debug_.points_removed = static_cast<std::int64_t>(store->live_point_count) -
      static_cast<std::int64_t>(points_before);
    this->debug_.num_points = static_cast<std::int64_t>(store->live_point_count);
  }

  static types::Point<TConfig> point_from_ref(const turbo::VoxelStore & store, const u32 point_ref)
  {
    const u32 chunk_index = turbo::point_ref_chunk(point_ref);
    const u32 lane = turbo::point_ref_lane(point_ref);
    types::Point<TConfig> point{};
    const turbo::PositionChunk & chunk = store.positions[chunk_index];
    point.pos = Eigen::Vector3f(chunk.x[lane], chunk.y[lane], chunk.z[lane]);
    if constexpr (types::HASNORMALCOV<TConfig>) {
      const turbo::SymmetricMatrix3 covariance = turbo::covariance_chunk_load(store.covariances[chunk_index], lane);
      point.cov << covariance.xx, covariance.xy, covariance.xz, covariance.xy, covariance.yy, covariance.yz,
        covariance.xz, covariance.yz, covariance.zz;
      point.normal = Eigen::Vector3f::Zero();
      if (!point.cov.isZero(turbo::COVARIANCE_ZERO_THRESHOLD)) {
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> solver;
        solver.computeDirect(point.cov);
        const Eigen::Vector3f normal = solver.eigenvectors().col(0).normalized();
        point.normal = point.pos.dot(normal) > 0.0F ? Eigen::Vector3f(-normal) : normal;
      }
    }
    return point;
  }

  turbo::VoxelStore store_a_{};
  turbo::VoxelStore store_b_{};
  turbo::NeighborPassMode update_pass_mode_{turbo::NeighborPassMode::SINGLE_PASS};
  std::shared_ptr<tum_turbo::WorkerPool> pool_{};
};
}  // namespace tam::core::state
