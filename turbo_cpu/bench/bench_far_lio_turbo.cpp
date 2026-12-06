/**
 * @file bench_far_lio_turbo.cpp
 * @brief RDTSC replay of FAR-LIO's GICP map/registration loop on recorded EDGAR frames: baseline vs turbo.
 */
#include <tum_turbo_base/timer.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "far_lio_turbo_data.hpp"
#include "single_pass_voxel_hash_map.hpp"
#include "map_handler/turbo_voxel_hash_map.hpp"
#include "map_handler/voxel_hash_map.hpp"
#include "registration_handler/gicp.hpp"
#include "registration_handler/turbo_gicp.hpp"
#include "voxel_tools/voxel_tools.hpp"

namespace
{
namespace state = tam::core::state;
namespace types = tam::core::state::types;

constexpr uptr SAMPLE_CAPACITY = 4096U;

struct BenchOptions
{
  std::string implementation = "turbo";
  std::string input = "ds";
  std::string data_directory = FAR_LIO_TURBO_DATA_DIR;
  std::string poses_out;
  std::string solver = "gn";
  std::string pass = "single";
  double voxel_size_m = 4.0;
  double damping = -1.0;
  double sigma_m = 1.0;
  double max_time_ms = 200.0;
  double convergence = 5.0e-3;
  int threads = 1;
  int repeats = 5;
  bool perturb = true;
};

struct StageSamples
{
  fixed_timing_samples<SAMPLE_CAPACITY> register_ticks;
  fixed_timing_samples<SAMPLE_CAPACITY> update_ticks;
  fixed_timing_samples<SAMPLE_CAPACITY> total_ticks;
  fixed_timing_samples<SAMPLE_CAPACITY> frame_map_us;
  fixed_timing_samples<SAMPLE_CAPACITY> solve_us;
  u64 iteration_sum = 0;
  u64 source_point_sum = 0;
  u64 frame_count = 0;
};

bool parse_options(int argc, char ** argv, BenchOptions * options)
{
  for (int argument = 1; argument + 1 < argc; argument += 2) {
    const std::string key = argv[argument];
    const std::string value = argv[argument + 1];
    if (key == "--impl") options->implementation = value;
    else if (key == "--input") options->input = value;
    else if (key == "--data") options->data_directory = value;
    else if (key == "--poses_out") options->poses_out = value;
    else if (key == "--voxel") options->voxel_size_m = std::atof(value.c_str());
    else if (key == "--sigma") options->sigma_m = std::atof(value.c_str());
    else if (key == "--max_time") options->max_time_ms = std::atof(value.c_str());
    else if (key == "--convergence") options->convergence = std::atof(value.c_str());
    else if (key == "--threads") options->threads = std::atoi(value.c_str());
    else if (key == "--repeats") options->repeats = std::atoi(value.c_str());
    else if (key == "--perturb") options->perturb = std::atoi(value.c_str()) != 0;
    else if (key == "--solver") options->solver = value;
    else if (key == "--pass") options->pass = value;
    else if (key == "--damping") options->damping = std::atof(value.c_str());
    else return false;
  }
  const bool solver_valid = options->solver == "gn" || options->solver == "lm";
  const bool pass_valid = options->pass == "single" || options->pass == "double";
  return options->threads > 0 && options->repeats > 0 && options->voxel_size_m > 0.0 && solver_valid && pass_valid;
}

double ticks_to_ms(const u64 ticks, const u64 frequency) { return 1.0e3 * static_cast<double>(ticks) / frequency; }

template <uptr Capacity>
void print_stage(const char * label, const fixed_timing_samples<Capacity> & samples, const u64 frequency)
{
  std::printf("  %-14s ms  min %8.3f  p50 %8.3f  p95 %8.3f  max %8.3f   "
              "ticks min/p50/p95/p99/max %llu/%llu/%llu/%llu/%llu\n", label,
    ticks_to_ms(samples.Percentile(0, 1), frequency), ticks_to_ms(samples.Percentile(1, 2), frequency),
    ticks_to_ms(samples.Percentile(95, 100), frequency), ticks_to_ms(samples.Maximum(), frequency),
    static_cast<unsigned long long>(samples.Percentile(0, 1)),
    static_cast<unsigned long long>(samples.Percentile(1, 2)),
    static_cast<unsigned long long>(samples.Percentile(95, 100)),
    static_cast<unsigned long long>(samples.Percentile(99, 100)),
    static_cast<unsigned long long>(samples.Maximum()));
}

template <uptr Capacity>
void print_stage_us(const char * label, const fixed_timing_samples<Capacity> & samples)
{
  std::printf("  %-14s ms  min %8.3f  p50 %8.3f  p95 %8.3f  max %8.3f\n", label,
    1.0e-3 * static_cast<double>(samples.Percentile(0, 1)), 1.0e-3 * static_cast<double>(samples.Percentile(1, 2)),
    1.0e-3 * static_cast<double>(samples.Percentile(95, 100)), 1.0e-3 * static_cast<double>(samples.Maximum()));
}

template <typename TConfig, template <typename> class MapType, template <typename> class RegistrationType>
int run_replay(const BenchOptions & options, const std::vector<std::vector<types::Point<TConfig>>> & frames,
  const std::vector<Sophus::SE3f> & recorded)
{
  types::MapConfig map_config{};
  map_config.frame_map = false;
  map_config.voxel_size = options.voxel_size_m;
  map_config.max_distance = 1000.0;
  map_config.cov_regularization = "FROBENIUS";
  types::RegistrationConfig registration_config{};
  const bool levenberg_marquardt = options.solver == "lm";
  registration_config.solver_type = levenberg_marquardt ? "LevenbergMarquardt" : "GaussNewton";
  registration_config.max_iter = 500;
  registration_config.max_inner_iter = 10;
  registration_config.max_time = options.max_time_ms;
  registration_config.convergence_criterion = options.convergence;
  registration_config.damping_factor = options.damping >= 0.0 ? options.damping : (levenberg_marquardt ? 1.0e-3 : 1.0e-9);
  registration_config.damping_scale = 2.0;
  const float threshold_m = static_cast<float>(3.0 * options.sigma_m);
  const float kernel_scale = static_cast<float>(options.sigma_m / 3.0);
  const u64 frequency = EstimateCPUTimerFrequency();
  StageSamples samples;
  std::vector<Sophus::SE3f> registered(frames.size());
  std::vector<long long> iterations(frames.size());
  std::size_t map_point_count = 0;
  for (int repeat = 0; repeat < options.repeats; ++repeat) {
    std::unique_ptr<state::MapHandler<TConfig>> map = MapType<TConfig>::from_config(map_config, types::MapDebug{});
    std::unique_ptr<state::RegistrationHandler<TConfig>> registration =
      RegistrationType<TConfig>::from_config(registration_config, types::RegistrationDebug{});
    map->init(static_cast<std::size_t>(options.threads), false);
    registration->init(static_cast<std::size_t>(options.threads));
    registration->init_frame_map(map->get_config());
    if constexpr (TConfig::MAP == types::MapType::TURBO_VOXELHASHMAP) {
      static_cast<state::TurboVoxelHashMap<TConfig> *>(map.get())->set_update_pass_mode(
        options.pass == "double" ? state::turbo::NeighborPassMode::DOUBLE_PASS : state::turbo::NeighborPassMode::SINGLE_PASS);
    }
    Sophus::SE3f last_registered = recorded[0];
    for (std::size_t frame_index = 0; frame_index < frames.size(); ++frame_index) {
      const Sophus::SE3f guess =
        far_lio_turbo::initial_guess(recorded, last_registered, static_cast<int>(frame_index), options.perturb);
      const u64 register_start = ReadCPUTimerStart();
      const Sophus::SE3f pose =
        registration->register_frame(frames[frame_index], map.get(), guess, threshold_m, kernel_scale);
      const u64 register_end = ReadCPUTimerEnd();
      std::variant<int16_t, types::AdaptiveMapDensity> density = TConfig::MAX_POINTS_PER_VOXEL;
      const types::AdaptiveMapDensity adaptive = registration->get_frame_map_density(20, pose.translation());
      if (adaptive.valid) density = adaptive;
      map->update_points(frames[frame_index], pose, density, 1, TConfig::NUM_NEIGHBORS);
      const u64 update_end = ReadCPUTimerEnd();
      last_registered = pose;
      registered[frame_index] = pose;
      const types::RegistrationDebug debug = registration->get_debug();
      iterations[frame_index] = frame_index == 0 ? 0 : debug.num_iter + 1;
      if (frame_index == 0) continue;
      samples.register_ticks.Add(register_end - register_start);
      samples.update_ticks.Add(update_end - register_end);
      samples.total_ticks.Add(update_end - register_start);
      const auto frame_map_entry = debug.conditional.find("frame_map_time");
      const double frame_map_ms =
        frame_map_entry == debug.conditional.end() ? 0.0 : std::get<double>(frame_map_entry->second);
      samples.frame_map_us.Add(static_cast<u64>(frame_map_ms * 1.0e3));
      samples.solve_us.Add(static_cast<u64>(debug.registration_time * 1.0e3));
      samples.iteration_sum += static_cast<u64>(debug.num_iter + 1);
      samples.source_point_sum += static_cast<u64>(debug.num_points_frame);
      ++samples.frame_count;
    }
    map_point_count = map->num_points();
  }
  std::size_t input_point_sum = 0;
  for (const auto & frame : frames) input_point_sum += frame.size();
  std::printf("impl %s  input %s  voxel %.2f m  threads %d  repeats %d  solver %s  pass %s  perturb %d  max_time %.0f ms  "
              "tsc %.3f GHz\n",
    options.implementation.c_str(), options.input.c_str(), options.voxel_size_m, options.threads, options.repeats,
    options.solver.c_str(), options.implementation == "baseline" ? "double" :
      options.implementation == "baseline_single" ? "single" : options.pass.c_str(),
    options.perturb ? 1 : 0, options.max_time_ms,
    static_cast<double>(frequency) * 1.0e-9);
  std::printf("  frames %zu  input pts/frame %.0f  source pts/frame %.0f  iterations/frame %.2f  map pts %zu\n",
    frames.size(), static_cast<double>(input_point_sum) / static_cast<double>(frames.size()),
    static_cast<double>(samples.source_point_sum) / static_cast<double>(samples.frame_count),
    static_cast<double>(samples.iteration_sum) / static_cast<double>(samples.frame_count), map_point_count);
  print_stage("register", samples.register_ticks, frequency);
  print_stage_us("  frame_map", samples.frame_map_us);
  print_stage_us("  solve", samples.solve_us);
  print_stage("map_update", samples.update_ticks, frequency);
  print_stage("total", samples.total_ticks, frequency);
  std::printf("  register ticks/(source pt * iteration) mean %.1f\n",
    static_cast<double>(samples.register_ticks.Mean()) /
      (static_cast<double>(samples.source_point_sum) / static_cast<double>(samples.frame_count)) /
      (static_cast<double>(samples.iteration_sum) / static_cast<double>(samples.frame_count)));
  if (!options.poses_out.empty()) {
    FILE * output = std::fopen(options.poses_out.c_str(), "w");
    if (output == nullptr) return 1;
    for (std::size_t frame_index = 0; frame_index < registered.size(); ++frame_index) {
      const Sophus::SE3f & pose = registered[frame_index];
      const Eigen::Quaternionf rotation = pose.unit_quaternion();
      std::fprintf(output, "%zu %.9f %.9f %.9f %.9f %.9f %.9f %.9f %lld\n", frame_index, pose.translation().x(),
        pose.translation().y(), pose.translation().z(), rotation.x(), rotation.y(), rotation.z(), rotation.w(),
        iterations[frame_index]);
    }
    std::fclose(output);
  }
  return 0;
}

template <typename TConfig>
bool load_inputs(const BenchOptions & options, std::vector<std::vector<types::Point<TConfig>>> * frames)
{
  const double map_resolution =
    std::sqrt(options.voxel_size_m * options.voxel_size_m / TConfig::MAX_POINTS_PER_VOXEL);
  frames->resize(far_lio_turbo::FRAME_COUNT);
  for (int frame_index = 0; frame_index < far_lio_turbo::FRAME_COUNT; ++frame_index) {
    std::vector<types::Point<TConfig>> raw;
    if (!far_lio_turbo::load_frame<TConfig>(far_lio_turbo::frame_path(options.data_directory, frame_index), &raw)) {
      return false;
    }
    (*frames)[frame_index] = options.input == "full" ? raw : state::voxel_downsample(raw, map_resolution);
  }
  return true;
}
}  // namespace

int main(int argc, char ** argv)
{
  BenchOptions options;
  if (!parse_options(argc, argv, &options)) {
    std::fprintf(stderr,
      "usage: bench_far_lio_turbo --impl baseline|baseline_single|turbo --input ds|full --voxel 4.0 --threads N "
      "--repeats R [--solver gn|lm] [--pass single|double] [--damping d] [--sigma 1.0] [--max_time 200] "
      "[--convergence 5e-3] [--perturb 1] [--poses_out file] [--data dir]\n");
    return 2;
  }
  std::vector<Sophus::SE3f> recorded;
  if (!far_lio_turbo::load_poses(options.data_directory + "/map_poses.txt", &recorded)) {
    std::fprintf(stderr, "cannot read poses\n");
    return 1;
  }
  if (options.implementation == "baseline" || options.implementation == "baseline_single") {
    std::vector<std::vector<types::Point<types::GICP_EXT>>> frames;
    if (!load_inputs(options, &frames)) return 1;
    if (options.implementation == "baseline_single") {
      return run_replay<types::GICP_EXT, far_lio_turbo::SinglePassVoxelHashMap, state::GICP>(options, frames, recorded);
    }
    return run_replay<types::GICP_EXT, state::VoxelHashMap, state::GICP>(options, frames, recorded);
  }
  std::vector<std::vector<types::Point<types::TURBO_GICP_EXT>>> frames;
  if (!load_inputs(options, &frames)) return 1;
  return run_replay<types::TURBO_GICP_EXT, state::TurboVoxelHashMap, state::TurboGICP>(options, frames, recorded);
}
