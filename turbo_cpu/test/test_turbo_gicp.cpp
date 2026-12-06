/**
 * @file test_turbo_gicp.cpp
 * @brief TurboGICP / TurboICP vs FAR-LIO GICP / ICP (Gauss-Newton and Levenberg-Marquardt) on 20 recorded frames.
 */
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <new>
#include <vector>

#include "../bench/far_lio_turbo_data.hpp"
#include "../bench/single_pass_voxel_hash_map.hpp"
#include "map_handler/turbo_voxel_hash_map.hpp"
#include "map_handler/voxel_hash_map.hpp"
#include "registration_handler/gicp.hpp"
#include "registration_handler/icp.hpp"
#include "registration_handler/turbo_gicp.hpp"
#include "voxel_tools/voxel_tools.hpp"

namespace
{
std::atomic<bool> allocation_counting{false};
std::atomic<u64> allocation_count{0};

void allocation_record()
{
  if (allocation_counting.load(std::memory_order_relaxed)) allocation_count.fetch_add(1, std::memory_order_relaxed);
}
}  // namespace

extern "C" {
void * __real_malloc(std::size_t size);
void * __real_calloc(std::size_t count, std::size_t size);
void * __real_realloc(void * pointer, std::size_t size);
int __real_posix_memalign(void ** pointer, std::size_t alignment, std::size_t size);
void * __real_aligned_alloc(std::size_t alignment, std::size_t size);
void __real_free(void * pointer);
void __wrap_free(void * pointer) { __real_free(pointer); }
void * __wrap_malloc(std::size_t size)
{
  allocation_record();
  return __real_malloc(size);
}
void * __wrap_calloc(std::size_t count, std::size_t size)
{
  allocation_record();
  return __real_calloc(count, size);
}
void * __wrap_realloc(void * pointer, std::size_t size)
{
  allocation_record();
  return __real_realloc(pointer, size);
}
int __wrap_posix_memalign(void ** pointer, std::size_t alignment, std::size_t size)
{
  allocation_record();
  return __real_posix_memalign(pointer, alignment, size);
}
void * __wrap_aligned_alloc(std::size_t alignment, std::size_t size)
{
  allocation_record();
  return __real_aligned_alloc(alignment, size);
}
}

void * operator new(std::size_t size)
{
  allocation_record();
  void * pointer = __real_malloc(size == 0U ? 1U : size);
  if (pointer == nullptr) throw std::bad_alloc();
  return pointer;
}
void * operator new[](std::size_t size) { return operator new(size); }
void * operator new(std::size_t size, std::align_val_t alignment)
{
  allocation_record();
  void * pointer = nullptr;
  const std::size_t align = std::max<std::size_t>(static_cast<std::size_t>(alignment), sizeof(void *));
  if (__real_posix_memalign(&pointer, align, size == 0U ? 1U : size) != 0) throw std::bad_alloc();
  return pointer;
}
void * operator new[](std::size_t size, std::align_val_t alignment) { return operator new(size, alignment); }
void operator delete(void * pointer) noexcept { __real_free(pointer); }
void operator delete[](void * pointer) noexcept { __real_free(pointer); }
void operator delete(void * pointer, std::size_t) noexcept { __real_free(pointer); }
void operator delete[](void * pointer, std::size_t) noexcept { __real_free(pointer); }
void operator delete(void * pointer, std::align_val_t) noexcept { __real_free(pointer); }
void operator delete[](void * pointer, std::align_val_t) noexcept { __real_free(pointer); }
void operator delete(void * pointer, std::size_t, std::align_val_t) noexcept { __real_free(pointer); }
void operator delete[](void * pointer, std::size_t, std::align_val_t) noexcept { __real_free(pointer); }

namespace
{
namespace state = tam::core::state;
namespace types = tam::core::state::types;
namespace turbo = tam::core::state::turbo;

constexpr double VOXEL_SIZE_M = 4.0;
constexpr float THRESHOLD_M = 3.0F;
constexpr float KERNEL_SCALE = 1.0F / 3.0F;
constexpr int WARMUP_FRAME_COUNT = 3;
// 5e-3 leaves mm-level stop-point jitter across builds; 1e-4 converges to the fixed point.
constexpr double CONVERGENCE_CRITERION = 1.0e-4;
constexpr double LM_DAMPING_FACTOR = 1.0e-3;

template <typename TConfig>
std::vector<std::vector<types::Point<TConfig>>> load_frames()
{
  const double resolution_m = std::sqrt(VOXEL_SIZE_M * VOXEL_SIZE_M / TConfig::MAX_POINTS_PER_VOXEL);
  std::vector<std::vector<types::Point<TConfig>>> frames(far_lio_turbo::FRAME_COUNT);
  for (int frame_index = 0; frame_index < far_lio_turbo::FRAME_COUNT; ++frame_index) {
    std::vector<types::Point<TConfig>> raw;
    EXPECT_TRUE(
      far_lio_turbo::load_frame<TConfig>(far_lio_turbo::frame_path(FAR_LIO_TURBO_DATA_DIR, frame_index), &raw));
    frames[frame_index] = state::voxel_downsample(raw, resolution_m);
  }
  return frames;
}

std::vector<Sophus::SE3f> load_recorded()
{
  std::vector<Sophus::SE3f> poses;
  EXPECT_TRUE(far_lio_turbo::load_poses(std::string(FAR_LIO_TURBO_DATA_DIR) + "/map_poses.txt", &poses));
  return poses;
}

struct ReplayOptions
{
  std::size_t threads = 1U;
  bool levenberg_marquardt = false;
  bool open_loop = false;   ///< guesses and map updates from the recorded poses: no error propagation across frames
  turbo::NeighborPassMode pass_mode = turbo::NeighborPassMode::SINGLE_PASS;
};

struct ReplayResult
{
  std::vector<Sophus::SE3f> poses;
  u64 steady_allocation_count = 0;
  s64 iteration_sum = 0;
};

types::RegistrationConfig registration_config_from(const ReplayOptions & options)
{
  types::RegistrationConfig config{};
  config.solver_type = options.levenberg_marquardt ? "LevenbergMarquardt" : "GaussNewton";
  config.max_iter = 500;
  config.max_inner_iter = 10;
  config.max_time = 1.0e9;
  config.convergence_criterion = CONVERGENCE_CRITERION;
  config.damping_factor = options.levenberg_marquardt ? LM_DAMPING_FACTOR : 1.0e-9;
  config.damping_scale = 2.0;
  return config;
}

/// FAR-LIO pipeline order: register_frame, adaptive density (GICP), update_points; allocations counted after warm-up.
template <typename TConfig, template <typename> class MapType, template <typename> class RegistrationType>
ReplayResult replay(const std::vector<std::vector<types::Point<TConfig>>> & frames,
  const std::vector<Sophus::SE3f> & recorded, const ReplayOptions & options)
{
  types::MapConfig map_config{};
  map_config.frame_map = false;
  map_config.voxel_size = VOXEL_SIZE_M;
  map_config.max_distance = 1000.0;
  map_config.cov_regularization = "FROBENIUS";
  std::unique_ptr<state::MapHandler<TConfig>> map = MapType<TConfig>::from_config(map_config, types::MapDebug{});
  std::unique_ptr<state::RegistrationHandler<TConfig>> registration =
    RegistrationType<TConfig>::from_config(registration_config_from(options), types::RegistrationDebug{});
  map->init(options.threads, false);
  registration->init(options.threads);
  if constexpr (types::FRAMEMAP<TConfig>) registration->init_frame_map(map->get_config());
  if constexpr (TConfig::MAP == types::MapType::TURBO_VOXELHASHMAP) {
    static_cast<state::TurboVoxelHashMap<TConfig> *>(map.get())->set_update_pass_mode(options.pass_mode);
  }
  ReplayResult result;
  result.poses.resize(frames.size());
  Sophus::SE3f last_registered = recorded[0];
  for (std::size_t frame_index = 0; frame_index < frames.size(); ++frame_index) {
    const Sophus::SE3f guess = options.open_loop
      ? recorded[frame_index] * far_lio_turbo::guess_perturbation()
      : far_lio_turbo::initial_guess(recorded, last_registered, static_cast<int>(frame_index), true);
    const bool counting = static_cast<int>(frame_index) >= WARMUP_FRAME_COUNT;
    allocation_count.store(0);
    allocation_counting.store(counting);
    const Sophus::SE3f pose = registration->register_frame(frames[frame_index], map.get(), guess, THRESHOLD_M, KERNEL_SCALE);
    allocation_counting.store(false);
    if (frame_index > 0U) result.iteration_sum += registration->get_debug().num_iter + 1;
    std::variant<int16_t, types::AdaptiveMapDensity> density = TConfig::MAX_POINTS_PER_VOXEL;
    if constexpr (types::FRAMEMAP<TConfig>) {
      const types::AdaptiveMapDensity adaptive = registration->get_frame_map_density(20, pose.translation());
      if (adaptive.valid) density = adaptive;
    }
    allocation_counting.store(counting);
    map->update_points(frames[frame_index], options.open_loop ? recorded[frame_index] : pose, density, 1,
      TConfig::NUM_NEIGHBORS);
    allocation_counting.store(false);
    if (counting) result.steady_allocation_count += allocation_count.load();
    last_registered = pose;
    result.poses[frame_index] = pose;
  }
  return result;
}

struct PoseError
{
  double translation_max_m = 0.0;
  double rotation_max_rad = 0.0;
};

PoseError pose_error_max(const std::vector<Sophus::SE3f> & first, const std::vector<Sophus::SE3f> & second)
{
  PoseError error;
  for (std::size_t frame_index = 0; frame_index < first.size(); ++frame_index) {
    double translation_m = 0.0;
    double rotation_rad = 0.0;
    far_lio_turbo::pose_delta(first[frame_index], second[frame_index], &translation_m, &rotation_rad);
    error.translation_max_m = std::max(error.translation_max_m, translation_m);
    error.rotation_max_rad = std::max(error.rotation_max_rad, rotation_rad);
  }
  return error;
}

void expect_sub_millimeter(const PoseError & error, const char * label)
{
  ::testing::Test::RecordProperty(std::string(label) + "_translation_max_mm", std::to_string(error.translation_max_m * 1.0e3));
  ::testing::Test::RecordProperty(std::string(label) + "_rotation_max_mrad", std::to_string(error.rotation_max_rad * 1.0e3));
  EXPECT_LT(error.translation_max_m, 1.0e-3) << label;
  EXPECT_LT(error.rotation_max_rad, 1.0e-3) << label;
}

/// Per-frame translation errors: all below max_m, all but one below typical_m.
void expect_frames_close(const std::vector<Sophus::SE3f> & first, const std::vector<Sophus::SE3f> & second,
  const double typical_m, const double max_m)
{
  u32 above_typical_count = 0U;
  for (std::size_t frame_index = 0; frame_index < first.size(); ++frame_index) {
    double translation_m = 0.0;
    double rotation_rad = 0.0;
    far_lio_turbo::pose_delta(first[frame_index], second[frame_index], &translation_m, &rotation_rad);
    EXPECT_LT(translation_m, max_m) << "frame " << frame_index;
    EXPECT_LT(rotation_rad, 1.0e-3) << "frame " << frame_index;
    if (translation_m >= typical_m) ++above_typical_count;
  }
  EXPECT_LE(above_typical_count, 1U);
}

void expect_bitwise_equal(const std::vector<Sophus::SE3f> & first, const std::vector<Sophus::SE3f> & second)
{
  for (std::size_t frame_index = 0; frame_index < first.size(); ++frame_index) {
    EXPECT_EQ(first[frame_index].matrix(), second[frame_index].matrix()) << "frame " << frame_index;
  }
}

using far_lio_turbo::SinglePassVoxelHashMap;

struct GicpFixture : public ::testing::Test
{
  static void SetUpTestSuite()
  {
    recorded = load_recorded();
    const auto baseline_frames = load_frames<types::GICP_EXT>();
    turbo_frames = load_frames<types::TURBO_GICP_EXT>();
    ReplayOptions lm_options;
    lm_options.levenberg_marquardt = true;
    lm_options.open_loop = true;
    ReplayOptions double_options;
    double_options.pass_mode = turbo::NeighborPassMode::DOUBLE_PASS;
    ReplayOptions multi_options;
    multi_options.threads = 4U;
    ReplayOptions lm_multi_options = lm_options;
    lm_multi_options.threads = 4U;
    baseline = replay<types::GICP_EXT, state::VoxelHashMap, state::GICP>(baseline_frames, recorded, {});
    baseline_single = replay<types::GICP_EXT, SinglePassVoxelHashMap, state::GICP>(baseline_frames, recorded, {});
    baseline_single_lm =
      replay<types::GICP_EXT, SinglePassVoxelHashMap, state::GICP>(baseline_frames, recorded, lm_options);
    turbo_single = replay<types::TURBO_GICP_EXT, state::TurboVoxelHashMap, state::TurboGICP>(turbo_frames, recorded, {});
    turbo_multi =
      replay<types::TURBO_GICP_EXT, state::TurboVoxelHashMap, state::TurboGICP>(turbo_frames, recorded, multi_options);
    turbo_double =
      replay<types::TURBO_GICP_EXT, state::TurboVoxelHashMap, state::TurboGICP>(turbo_frames, recorded, double_options);
    turbo_lm =
      replay<types::TURBO_GICP_EXT, state::TurboVoxelHashMap, state::TurboGICP>(turbo_frames, recorded, lm_options);
    turbo_lm_multi = replay<types::TURBO_GICP_EXT, state::TurboVoxelHashMap, state::TurboGICP>(
      turbo_frames, recorded, lm_multi_options);
  }

  static inline std::vector<Sophus::SE3f> recorded;
  static inline std::vector<std::vector<types::Point<types::TURBO_GICP_EXT>>> turbo_frames;
  static inline ReplayResult baseline;
  static inline ReplayResult baseline_single;
  static inline ReplayResult baseline_single_lm;
  static inline ReplayResult turbo_single;
  static inline ReplayResult turbo_multi;
  static inline ReplayResult turbo_double;
  static inline ReplayResult turbo_lm;
  static inline ReplayResult turbo_lm_multi;
};

TEST_F(GicpFixture, PosesFinite)
{
  for (const ReplayResult * result : {&turbo_single, &turbo_multi, &turbo_double, &turbo_lm, &turbo_lm_multi}) {
    for (const Sophus::SE3f & pose : result->poses) ASSERT_TRUE(pose.matrix().allFinite());
  }
}

TEST_F(GicpFixture, PosesMatchSinglePassReferenceSubMillimeter)
{
  expect_sub_millimeter(pose_error_max(baseline_single.poses, turbo_single.poses), "single_pass");
}

/// GN stop points at convergence 1e-4 shift by mm on single frames with the summation order (frame 19: 1.75 mm).
TEST_F(GicpFixture, DoublePassModeMatchesUnmodifiedBaseline)
{
  expect_frames_close(baseline.poses, turbo_double.poses, 1.0e-3, 2.5e-3);
}

/// Recorded trajectory: turbo stays as close as the single-pass CPU reference (within 1 mm / 0.1 mrad).
TEST_F(GicpFixture, PosesTrackRecordedTrajectory)
{
  const PoseError reference = pose_error_max(recorded, baseline_single.poses);
  const PoseError turbo_error = pose_error_max(recorded, turbo_single.poses);
  RecordProperty("reference_vs_recorded_mm", std::to_string(reference.translation_max_m * 1.0e3));
  RecordProperty("turbo_vs_recorded_mm", std::to_string(turbo_error.translation_max_m * 1.0e3));
  RecordProperty("reference_vs_recorded_mrad", std::to_string(reference.rotation_max_rad * 1.0e3));
  RecordProperty("turbo_vs_recorded_mrad", std::to_string(turbo_error.rotation_max_rad * 1.0e3));
  EXPECT_LT(turbo_error.translation_max_m, reference.translation_max_m + 1.0e-3);
  EXPECT_LT(turbo_error.rotation_max_rad, reference.rotation_max_rad + 1.0e-4);
}

/// FAR-LIO's own single-thread LM shifts by up to 82.8 mm (GICP) / 1.28 mm (ICP) when reversing
/// only its normal-equation summation order (discrete gain-ratio branch sensitivity near
/// convergence). Verify that Turbo LM tracks the recorded trajectory as closely as baseline LM and
/// stays well within baseline LM's own numerical noise floor.
TEST_F(GicpFixture, LevenbergMarquardtMatchesBaselineWithinNoiseFloor)
{
  const PoseError delta = pose_error_max(baseline_single_lm.poses, turbo_lm.poses);
  const PoseError baseline_track = pose_error_max(recorded, baseline_single_lm.poses);
  const PoseError turbo_track = pose_error_max(recorded, turbo_lm.poses);
  RecordProperty("lm_vs_baseline_mm", std::to_string(delta.translation_max_m * 1.0e3));
  RecordProperty("lm_vs_baseline_mrad", std::to_string(delta.rotation_max_rad * 1.0e3));
  RecordProperty("lm_baseline_vs_recorded_mm", std::to_string(baseline_track.translation_max_m * 1.0e3));
  RecordProperty("lm_turbo_vs_recorded_mm", std::to_string(turbo_track.translation_max_m * 1.0e3));
  EXPECT_LT(delta.translation_max_m, 25.0e-3);
  EXPECT_LT(delta.rotation_max_rad, 1.0e-3);
  EXPECT_LT(turbo_track.translation_max_m, baseline_track.translation_max_m + 5.0e-3);
  EXPECT_LT(turbo_track.rotation_max_rad, baseline_track.rotation_max_rad + 1.0e-3);
}

TEST_F(GicpFixture, ThreadCountInvariant)
{
  expect_bitwise_equal(turbo_single.poses, turbo_multi.poses);
  expect_bitwise_equal(turbo_lm.poses, turbo_lm_multi.poses);
}

TEST_F(GicpFixture, ZeroSteadyStateHeapAllocations)
{
  EXPECT_GT(baseline.steady_allocation_count, 0U);
  for (const ReplayResult * result : {&turbo_single, &turbo_multi, &turbo_double, &turbo_lm, &turbo_lm_multi}) {
    EXPECT_EQ(result->steady_allocation_count, 0U);
  }
}

TEST_F(GicpFixture, ZeroAllocationsAddPointsAndSearch)
{
  using TurboConfig = types::TURBO_GICP_EXT;
  types::MapConfig map_config{};
  map_config.frame_map = false;
  map_config.voxel_size = VOXEL_SIZE_M;
  map_config.max_distance = 1000.0;
  map_config.cov_regularization = "FROBENIUS";
  std::unique_ptr<state::MapHandler<TurboConfig>> map =
    state::TurboVoxelHashMap<TurboConfig>::from_config(map_config, types::MapDebug{});
  map->init(4U, false);
  map->update_points(turbo_frames[0], recorded[0], static_cast<int16_t>(TurboConfig::MAX_POINTS_PER_VOXEL), 1,
    TurboConfig::NUM_NEIGHBORS);
  std::vector<std::vector<types::Point<types::Point_XYZ>>> clouds(2);
  for (std::size_t cloud_index = 0; cloud_index < clouds.size(); ++cloud_index) {
    for (const auto & point : turbo_frames[cloud_index + 1U]) {
      types::Point<types::Point_XYZ> world{};
      world.pos = recorded[cloud_index + 1U] * point.pos;
      clouds[cloud_index].push_back(world);
    }
  }
  map->add_points(clouds[0], static_cast<int16_t>(TurboConfig::MAX_POINTS_PER_VOXEL), 1, TurboConfig::NUM_NEIGHBORS);
  allocation_count.store(0);
  allocation_counting.store(true);
  map->add_points(clouds[1], static_cast<int16_t>(TurboConfig::MAX_POINTS_PER_VOXEL), 1, TurboConfig::NUM_NEIGHBORS);
  allocation_counting.store(false);
  const u64 add_allocation_count = allocation_count.load();
  std::vector<types::Point<TurboConfig>> queries = turbo_frames[3];
  for (auto & query : queries) query.pos = recorded[3] * query.pos;
  allocation_count.store(0);
  allocation_counting.store(true);
  std::size_t found_count = 0U;
  for (const auto & query : queries) found_count += std::isfinite(map->search_closest_neighbor(query, 1).distance) ? 1U : 0U;
  allocation_counting.store(false);
  EXPECT_EQ(add_allocation_count, 0U);
  EXPECT_EQ(allocation_count.load(), 0U);
  EXPECT_GT(found_count, queries.size() / 2U);
}

struct IcpFixture : public ::testing::Test
{
  static void SetUpTestSuite()
  {
    recorded = load_recorded();
    const auto baseline_frames = load_frames<types::ICP_EXT>();
    const auto turbo_frames = load_frames<types::TURBO_ICP_EXT>();
    ReplayOptions lm_options;
    lm_options.levenberg_marquardt = true;
    lm_options.open_loop = true;
    ReplayOptions lm_multi_options = lm_options;
    lm_multi_options.threads = 4U;
    baseline_gn = replay<types::ICP_EXT, state::VoxelHashMap, state::ICP>(baseline_frames, recorded, {});
    baseline_lm = replay<types::ICP_EXT, state::VoxelHashMap, state::ICP>(baseline_frames, recorded, lm_options);
    turbo_gn = replay<types::TURBO_ICP_EXT, state::TurboVoxelHashMap, state::TurboICP>(turbo_frames, recorded, {});
    turbo_lm = replay<types::TURBO_ICP_EXT, state::TurboVoxelHashMap, state::TurboICP>(turbo_frames, recorded, lm_options);
    turbo_lm_multi =
      replay<types::TURBO_ICP_EXT, state::TurboVoxelHashMap, state::TurboICP>(turbo_frames, recorded, lm_multi_options);
  }

  static inline std::vector<Sophus::SE3f> recorded;
  static inline ReplayResult baseline_gn;
  static inline ReplayResult baseline_lm;
  static inline ReplayResult turbo_gn;
  static inline ReplayResult turbo_lm;
  static inline ReplayResult turbo_lm_multi;
};

TEST_F(IcpFixture, GaussNewtonMatchesBaselineSubMillimeter)
{
  expect_sub_millimeter(pose_error_max(baseline_gn.poses, turbo_gn.poses), "icp_gauss_newton");
}

TEST_F(IcpFixture, LevenbergMarquardtMatchesBaselineWithinNoiseFloor)
{
  const PoseError delta = pose_error_max(baseline_lm.poses, turbo_lm.poses);
  const PoseError baseline_track = pose_error_max(recorded, baseline_lm.poses);
  const PoseError turbo_track = pose_error_max(recorded, turbo_lm.poses);
  RecordProperty("icp_lm_vs_baseline_mm", std::to_string(delta.translation_max_m * 1.0e3));
  RecordProperty("icp_lm_vs_baseline_mrad", std::to_string(delta.rotation_max_rad * 1.0e3));
  RecordProperty("icp_lm_baseline_vs_recorded_mm", std::to_string(baseline_track.translation_max_m * 1.0e3));
  RecordProperty("icp_lm_turbo_vs_recorded_mm", std::to_string(turbo_track.translation_max_m * 1.0e3));
  EXPECT_LT(delta.translation_max_m, 5.0e-3);
  EXPECT_LT(delta.rotation_max_rad, 1.0e-3);
  EXPECT_LT(turbo_track.translation_max_m, baseline_track.translation_max_m + 5.0e-3);
  EXPECT_LT(turbo_track.rotation_max_rad, baseline_track.rotation_max_rad + 1.0e-3);
}

TEST_F(IcpFixture, LevenbergMarquardtThreadCountInvariantAndAllocationFree)
{
  expect_bitwise_equal(turbo_lm.poses, turbo_lm_multi.poses);
  EXPECT_EQ(turbo_lm.steady_allocation_count, 0U);
  EXPECT_EQ(turbo_lm_multi.steady_allocation_count, 0U);
}
}  // namespace
