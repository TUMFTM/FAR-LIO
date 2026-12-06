/**
 * @file test_turbo_voxel_hash_map.cpp
 * @brief TurboVoxelHashMap vs FAR-LIO VoxelHashMap and brute force on recorded EDGAR frames.
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "../bench/far_lio_turbo_data.hpp"
#include "../bench/single_pass_voxel_hash_map.hpp"
#include "map_handler/turbo_voxel_hash_map.hpp"
#include "map_handler/voxel_hash_map.hpp"
#include "voxel_tools/voxel_tools.hpp"

namespace
{
namespace state = tam::core::state;
namespace types = tam::core::state::types;
namespace turbo = tam::core::state::turbo;

using BaselineConfig = types::GICP_EXT;
using TurboConfig = types::TURBO_GICP_EXT;

constexpr int MAP_FRAME_COUNT = 5;
constexpr int QUERY_FRAME_INDEX = 5;
constexpr double VOXEL_SIZE_M = 4.0;

template <typename TConfig>
std::vector<types::Point<TConfig>> load_downsampled(const int frame_index)
{
  std::vector<types::Point<TConfig>> raw;
  const bool loaded = far_lio_turbo::load_frame<TConfig>(far_lio_turbo::frame_path(FAR_LIO_TURBO_DATA_DIR, frame_index), &raw);
  EXPECT_TRUE(loaded);
  const double resolution_m = std::sqrt(VOXEL_SIZE_M * VOXEL_SIZE_M / TConfig::MAX_POINTS_PER_VOXEL);
  return state::voxel_downsample(raw, resolution_m);
}

types::MapConfig map_config()
{
  types::MapConfig config{};
  config.frame_map = false;
  config.voxel_size = VOXEL_SIZE_M;
  config.max_distance = 1000.0;
  config.cov_regularization = "FROBENIUS";
  return config;
}

template <typename TConfig, template <typename> class MapType>
std::unique_ptr<state::MapHandler<TConfig>> build_map(const std::vector<Sophus::SE3f> & poses, const std::size_t threads,
  const turbo::NeighborPassMode pass_mode = turbo::NeighborPassMode::SINGLE_PASS)
{
  std::unique_ptr<state::MapHandler<TConfig>> map = MapType<TConfig>::from_config(map_config(), types::MapDebug{});
  map->init(threads, false);
  if constexpr (TConfig::MAP == types::MapType::TURBO_VOXELHASHMAP) {
    static_cast<state::TurboVoxelHashMap<TConfig> *>(map.get())->set_update_pass_mode(pass_mode);
  }
  for (int frame_index = 0; frame_index < MAP_FRAME_COUNT; ++frame_index) {
    const std::vector<types::Point<TConfig>> frame = load_downsampled<TConfig>(frame_index);
    map->update_points(frame, poses[frame_index], static_cast<int16_t>(TConfig::MAX_POINTS_PER_VOXEL), 1,
      TConfig::NUM_NEIGHBORS);
  }
  return map;
}

struct MapFixture : public ::testing::Test
{
  static void SetUpTestSuite()
  {
    ASSERT_TRUE(far_lio_turbo::load_poses(std::string(FAR_LIO_TURBO_DATA_DIR) + "/map_poses.txt", &poses));
    baseline = build_map<BaselineConfig, state::VoxelHashMap>(poses, 1U);
    baseline_single = build_map<BaselineConfig, far_lio_turbo::SinglePassVoxelHashMap>(poses, 1U);
    turbo_map = build_map<TurboConfig, state::TurboVoxelHashMap>(poses, 4U);
    turbo_serial = build_map<TurboConfig, state::TurboVoxelHashMap>(poses, 1U);
    turbo_double = build_map<TurboConfig, state::TurboVoxelHashMap>(poses, 4U, turbo::NeighborPassMode::DOUBLE_PASS);
    const std::vector<types::Point<TurboConfig>> frame = load_downsampled<TurboConfig>(QUERY_FRAME_INDEX);
    queries.clear();
    for (const auto & point : frame) {
      types::Point<TurboConfig> query{};
      query.pos = poses[QUERY_FRAME_INDEX] * point.pos;
      queries.push_back(query);
    }
  }
  static void TearDownTestSuite()
  {
    baseline.reset();
    baseline_single.reset();
    turbo_map.reset();
    turbo_serial.reset();
    turbo_double.reset();
  }

  const turbo::VoxelStore & store() const
  {
    return static_cast<const state::TurboVoxelHashMap<TurboConfig> &>(*turbo_map).active_store();
  }

  static inline std::vector<Sophus::SE3f> poses;
  static inline std::unique_ptr<state::MapHandler<BaselineConfig>> baseline;
  static inline std::unique_ptr<state::MapHandler<BaselineConfig>> baseline_single;
  static inline std::unique_ptr<state::MapHandler<TurboConfig>> turbo_map;
  static inline std::unique_ptr<state::MapHandler<TurboConfig>> turbo_serial;
  static inline std::unique_ptr<state::MapHandler<TurboConfig>> turbo_double;
  static inline std::vector<types::Point<TurboConfig>> queries;
};

/// Squared distances of all store points in the 3x3x3 voxel block around a query, ascending.
std::vector<f32> brute_force_block(const turbo::VoxelStore & store, const Eigen::Vector3f & query)
{
  const s32 center_x = turbo::voxel_coordinate_from_position(query.x(), store.voxel_size_m);
  const s32 center_y = turbo::voxel_coordinate_from_position(query.y(), store.voxel_size_m);
  const s32 center_z = turbo::voxel_coordinate_from_position(query.z(), store.voxel_size_m);
  std::vector<f32> distances;
  for (u32 voxel_index = 0; voxel_index < store.voxel_high_water; ++voxel_index) {
    const turbo::Voxel & voxel = store.voxels[voxel_index];
    if (voxel.brick_index == turbo::INVALID_INDEX || voxel.point_count == 0U) continue;
    const turbo::PositionChunk & first = store.positions[voxel.chunk_index[0]];
    const s32 voxel_x = turbo::voxel_coordinate_from_position(first.x[0], store.voxel_size_m);
    const s32 voxel_y = turbo::voxel_coordinate_from_position(first.y[0], store.voxel_size_m);
    const s32 voxel_z = turbo::voxel_coordinate_from_position(first.z[0], store.voxel_size_m);
    if (std::abs(voxel_x - center_x) > 1 || std::abs(voxel_y - center_y) > 1 || std::abs(voxel_z - center_z) > 1) {
      continue;
    }
    for (u32 point_index = 0; point_index < voxel.point_count; ++point_index) {
      const turbo::PositionChunk & chunk = store.positions[voxel.chunk_index[point_index >> turbo::CHUNK_POINT_SHIFT]];
      const u32 lane = point_index & (turbo::CHUNK_POINT_COUNT - 1U);
      const f32 delta_x = chunk.x[lane] - query.x();
      const f32 delta_y = chunk.y[lane] - query.y();
      const f32 delta_z = chunk.z[lane] - query.z();
      distances.push_back(delta_x * delta_x + delta_y * delta_y + delta_z * delta_z);
    }
  }
  std::sort(distances.begin(), distances.end());
  return distances;
}

TEST_F(MapFixture, MapContentsMatchBaseline)
{
  const std::vector<types::Point<BaselineConfig>> baseline_cloud = baseline->get_cloud();
  const std::vector<types::Point<TurboConfig>> turbo_cloud = turbo_map->get_cloud();
  ASSERT_GT(baseline_cloud.size(), 1000U);
  const double count_ratio = static_cast<double>(turbo_cloud.size()) / static_cast<double>(baseline_cloud.size());
  EXPECT_NEAR(count_ratio, 1.0, 1.0e-3);
}

TEST_F(MapFixture, NearestNeighborExactVsBruteForce)
{
  turbo::BrickNeighborhoodCache cache{};
  turbo::brick_cache_reset(&cache);
  u32 found_count = 0U;
  for (const auto & query : queries) {
    const std::vector<f32> distances = brute_force_block(store(), query.pos);
    const turbo::NearestNeighbor nearest = turbo::voxel_store_find_nearest(
      store(), &cache, query.pos.x(), query.pos.y(), query.pos.z(), std::numeric_limits<f32>::infinity());
    if (distances.empty()) {
      EXPECT_EQ(nearest.point_ref, turbo::INVALID_INDEX);
      continue;
    }
    ASSERT_NE(nearest.point_ref, turbo::INVALID_INDEX);
    EXPECT_FLOAT_EQ(nearest.distance_squared, distances.front());
    ++found_count;
  }
  EXPECT_GT(found_count, static_cast<u32>(queries.size() / 2U));
}

TEST_F(MapFixture, CertifiedNearestNeighborMatchesAndBoundsHold)
{
  turbo::BrickNeighborhoodCache cache{};
  turbo::brick_cache_reset(&cache);
  const f32 threshold_squared = 9.0F;
  for (const auto & query : queries) {
    const turbo::NearestNeighbor nearest =
      turbo::voxel_store_find_nearest(store(), &cache, query.pos.x(), query.pos.y(), query.pos.z(), threshold_squared);
    const turbo::CertifiedNearestNeighbor certified = turbo::voxel_store_find_nearest_certified(
      store(), &cache, query.pos.x(), query.pos.y(), query.pos.z(), threshold_squared);
    ASSERT_EQ(certified.point_ref, nearest.point_ref);
    if (nearest.point_ref == turbo::INVALID_INDEX) continue;
    const std::vector<f32> distances = brute_force_block(store(), query.pos);
    if (distances.size() > 1U) {
      EXPECT_LE(certified.reach_m, std::sqrt(distances[1]));
    }
  }
}

TEST_F(MapFixture, KNearestExactVsBruteForce)
{
  turbo::BrickNeighborhoodCache cache{};
  turbo::brick_cache_reset(&cache);
  turbo::NeighborSet set{};
  set.count_max = TurboConfig::NUM_NEIGHBORS;
  for (const auto & query : queries) {
    const std::vector<f32> distances = brute_force_block(store(), query.pos);
    turbo::voxel_store_find_k_nearest(store(), &cache, query.pos.x(), query.pos.y(), query.pos.z(), &set);
    const u32 expected_count = std::min<u32>(static_cast<u32>(distances.size()), set.count_max);
    ASSERT_EQ(set.count, expected_count);
    std::vector<f32> found(set.distance_squared, set.distance_squared + set.count);
    std::sort(found.begin(), found.end());
    for (u32 entry = 0; entry < set.count; ++entry) EXPECT_FLOAT_EQ(found[entry], distances[entry]);
  }
}

TEST_F(MapFixture, SearchClosestNeighborMatchesBaseline)
{
  u32 compared_count = 0U;
  u32 mismatch_count = 0U;
  for (const auto & query : queries) {
    types::Point<BaselineConfig> baseline_query{};
    baseline_query.pos = query.pos;
    const types::Correspondence<BaselineConfig> expected = baseline->search_closest_neighbor(baseline_query, 1);
    const types::Correspondence<TurboConfig> actual = turbo_map->search_closest_neighbor(query, 1);
    if (expected.distance == std::numeric_limits<float>::max()) continue;
    ++compared_count;
    const float error_m = std::abs(std::sqrt(expected.distance) - std::sqrt(actual.distance));
    if (error_m > 1.0e-4F) ++mismatch_count;
  }
  ASSERT_GT(compared_count, 1000U);
  EXPECT_LE(static_cast<double>(mismatch_count) / compared_count, 1.0e-3);
}

/// Fraction of reference points whose turbo twin (same position) carries a covariance off by > 1e-3 relative.
template <typename ReferenceMap, typename TurboMap>
void expect_covariances_match(const ReferenceMap & reference, const TurboMap & turbo_handler, const double fraction_max)
{
  const std::vector<types::Point<BaselineConfig>> reference_cloud = reference.get_cloud();
  u32 compared_count = 0U;
  u32 mismatch_count = 0U;
  for (const auto & point : reference_cloud) {
    types::Point<TurboConfig> query{};
    query.pos = point.pos;
    const types::Correspondence<TurboConfig> match = turbo_handler.search_closest_neighbor(query, 1);
    if (match.distance != 0.0F) continue;
    ++compared_count;
    const float scale = std::max(1.0F, point.cov.norm());
    if ((match.map.cov - point.cov).norm() > 1.0e-3F * scale) ++mismatch_count;
  }
  ASSERT_GT(compared_count, 1000U);
  EXPECT_LE(static_cast<double>(mismatch_count) / compared_count, fraction_max);
}

TEST_F(MapFixture, CovariancesMatchSinglePassReference)
{
  expect_covariances_match(*baseline_single, *turbo_map, 5.0e-3);
}

TEST_F(MapFixture, DoublePassModeCovariancesMatchUnmodifiedBaseline)
{
  expect_covariances_match(*baseline, *turbo_double, 5.0e-3);
}

/// Bucketed parallel insertion: 1 and 4 threads store the same points with bitwise equal covariances.
TEST_F(MapFixture, ParallelInsertionDeterministic)
{
  std::vector<types::Point<TurboConfig>> serial_cloud = turbo_serial->get_cloud();
  std::vector<types::Point<TurboConfig>> parallel_cloud = turbo_map->get_cloud();
  ASSERT_EQ(serial_cloud.size(), parallel_cloud.size());
  const auto by_position = [](const types::Point<TurboConfig> & left, const types::Point<TurboConfig> & right) {
    return std::lexicographical_compare(left.pos.data(), left.pos.data() + 3, right.pos.data(), right.pos.data() + 3);
  };
  std::sort(serial_cloud.begin(), serial_cloud.end(), by_position);
  std::sort(parallel_cloud.begin(), parallel_cloud.end(), by_position);
  for (std::size_t point_index = 0; point_index < serial_cloud.size(); ++point_index) {
    ASSERT_EQ(serial_cloud[point_index].pos, parallel_cloud[point_index].pos);
    ASSERT_EQ(serial_cloud[point_index].cov, parallel_cloud[point_index].cov);
  }
}

/// Every stored point has a baseline twin within map transform rounding (input-order dedup per voxel).
TEST_F(MapFixture, ParallelInsertionMatchesBaselinePoints)
{
  const std::vector<types::Point<TurboConfig>> turbo_cloud = turbo_map->get_cloud();
  u32 mismatch_count = 0U;
  for (const auto & point : turbo_cloud) {
    types::Point<BaselineConfig> query{};
    query.pos = point.pos;
    const types::Correspondence<BaselineConfig> match = baseline->search_closest_neighbor(query, 1);
    if (!(match.distance < 1.0e-8F)) ++mismatch_count;
  }
  RecordProperty("mismatch_count", std::to_string(mismatch_count));
  EXPECT_LE(static_cast<double>(mismatch_count) / static_cast<double>(turbo_cloud.size()), 1.0e-3);
}
}  // namespace
