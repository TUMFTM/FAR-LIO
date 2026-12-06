/**
 * @file turbo_gicp.hpp
 * @brief CPU GICP / ICP registration handlers on the turbo voxel store (drop-in for GICP / ICP).
 */
#pragma once

#include <chrono>
#include <memory>
#include <sophus/se3.hpp>
#include <vector>

#include "map_handler/turbo_voxel_hash_map.hpp"
#include "registration_handler/registration_handler_base.hpp"
#include "registration_handler/turbo_registration.hpp"

namespace tam::core::state
{
namespace turbo
{
inline SolverSettings solver_settings_from(const types::RegistrationConfig & config)
{
  SolverSettings settings{};
  settings.max_iterations = config.max_iter;
  settings.max_inner_iterations = config.max_inner_iter;
  settings.max_time_ms = config.max_time;
  settings.convergence_criterion = config.convergence_criterion;
  settings.damping = config.damping_factor;
  settings.damping_scale = config.damping_scale;
  if (config.solver_type == "GaussNewton") {
    settings.solver_type = SolverType::GAUSS_NEWTON;
  } else {
    AlwaysAssert(config.solver_type == "LevenbergMarquardt");
    settings.solver_type = SolverType::LEVENBERG_MARQUARDT;
  }
  return settings;
}

inline void registration_debug_store(types::RegistrationDebug * debug, const RegistrationResult & result,
  const SolverSettings & settings, const u32 source_count)
{
  debug->converged = result.status == types::SolverStatus::CONVERGED;
  debug->registration_time = result.time_ms;
  debug->damping_factor = result.damping;
  debug->num_iter = result.last_iteration;
  debug->num_points_frame = source_count;
  if (settings.solver_type != SolverType::LEVENBERG_MARQUARDT) return;
  debug->conditional["error"] = result.error;
  debug->conditional["num_inner_iter"] = static_cast<std::int64_t>(result.last_inner_iteration);
}
}  // namespace turbo

template <typename TConfig>
  requires types::HASNORMALCOV<TConfig> && (TConfig::MAP == types::MapType::TURBO_VOXELHASHMAP)
class TurboGICP : public RegistrationHandler<TConfig>
{
public:
  static std::unique_ptr<RegistrationHandler<TConfig>> from_config(
    tam::pmg::ParamReferenceManager * pmg, tam::tsl::ReferenceLogger * logger)
  {
    return std::unique_ptr<TurboGICP<TConfig>>(new TurboGICP<TConfig>(pmg, logger));
  }

  static std::unique_ptr<RegistrationHandler<TConfig>> from_config(
    const types::RegistrationConfig & config, const types::RegistrationDebug & debug)
  {
    return std::unique_ptr<TurboGICP<TConfig>>(new TurboGICP<TConfig>(config, debug));
  }

  ~TurboGICP() override { turbo::source_cloud_destroy(&source_); }

  TurboGICP(const TurboGICP &) = delete;
  TurboGICP & operator=(const TurboGICP &) = delete;

  Sophus::SE3f register_frame(const std::vector<types::Point<TConfig>> & frame, const MapHandler<TConfig> * map,
    const Sophus::SE3f & initial_guess, const float correspondence_threshold, const float kernel_scale) override
  {
    if (map->empty()) {
      this->debug_.conditional["frame_map_time"] = 0.0;
      return initial_guess;
    }
    const turbo::SolverSettings settings = turbo::solver_settings_from(this->config_);
    const auto start = std::chrono::steady_clock::now();
    auto * frame_map = static_cast<TurboVoxelHashMap<TConfig> *>(this->frame_map_.get());
    frame_map->set_worker_pool(pool_);
    const u32 frame_count = static_cast<u32>(std::min<std::size_t>(frame.size(), turbo::FRAME_POINT_COUNT_MAX));
    frame_map->insert_frame(reinterpret_cast<const u8 *>(frame.data()), sizeof(types::Point<TConfig>), frame_count,
      turbo::source_cloud_sink(&source_));
    source_.count = frame_map->active_store().new_point_count;
    this->debug_.conditional["frame_map_time"] =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    const auto & map_store = static_cast<const TurboVoxelHashMap<TConfig> *>(map)->active_store();
    const turbo::RegistrationResult result = turbo::registration_solve<true, TConfig::KERNEL>(
      map_store, &source_, initial_guess, correspondence_threshold, kernel_scale, settings, pool_.get());
    turbo::registration_debug_store(&this->debug_, result, settings, source_.count);
    return result.correction * initial_guess;
  }

  std::vector<types::Correspondence<TConfig>> get_correspondences(const std::vector<types::Point<TConfig>> & points,
    const MapHandler<TConfig> * map, const Sophus::SE3f & pose, const float correspondence_threshold) const override
  {
    std::vector<types::Point<TConfig>> frame = points;
    utils::transform_points(pose, frame);
    std::vector<types::Correspondence<TConfig>> correspondences;
    const float threshold_squared = correspondence_threshold * correspondence_threshold;
    for (const auto & point : frame) {
      const types::Correspondence<TConfig> correspondence = map->search_closest_neighbor(point, 1);
      if (correspondence.distance < threshold_squared) correspondences.push_back(correspondence);
    }
    return correspondences;
  }

  /// Registration source built from the last frame map (testing and diagnostics).
  const turbo::SourceCloud & source_cloud() const { return source_; }

protected:
  TurboGICP(tam::pmg::ParamReferenceManager * pmg, tam::tsl::ReferenceLogger * logger)
  : RegistrationHandler<TConfig>(pmg, logger)
  {
    AlwaysAssert(turbo::source_cloud_init(&source_, turbo::SOURCE_POINT_COUNT_MAX, true));
  }

  TurboGICP(const types::RegistrationConfig & config, const types::RegistrationDebug & debug)
  : RegistrationHandler<TConfig>(config, debug)
  {
    AlwaysAssert(turbo::source_cloud_init(&source_, turbo::SOURCE_POINT_COUNT_MAX, true));
  }

  void init_workers(const std::size_t num_threads) override
  {
    if (!pool_) pool_ = turbo::worker_pool_shared(num_threads);
  }

private:
  turbo::SourceCloud source_{};
  std::shared_ptr<tum_turbo::WorkerPool> pool_{};
};

template <typename TConfig>
  requires(TConfig::MAP == types::MapType::TURBO_VOXELHASHMAP)
class TurboICP : public RegistrationHandler<TConfig>
{
public:
  static std::unique_ptr<RegistrationHandler<TConfig>> from_config(
    tam::pmg::ParamReferenceManager * pmg, tam::tsl::ReferenceLogger * logger)
  {
    return std::unique_ptr<TurboICP<TConfig>>(new TurboICP<TConfig>(pmg, logger));
  }

  static std::unique_ptr<RegistrationHandler<TConfig>> from_config(
    const types::RegistrationConfig & config, const types::RegistrationDebug & debug)
  {
    return std::unique_ptr<TurboICP<TConfig>>(new TurboICP<TConfig>(config, debug));
  }

  ~TurboICP() override { turbo::source_cloud_destroy(&source_); }

  TurboICP(const TurboICP &) = delete;
  TurboICP & operator=(const TurboICP &) = delete;

  Sophus::SE3f register_frame(const std::vector<types::Point<TConfig>> & frame, const MapHandler<TConfig> * map,
    const Sophus::SE3f & initial_guess, const float correspondence_threshold, const float kernel_scale) override
  {
    if (map->empty()) return initial_guess;
    const turbo::SolverSettings settings = turbo::solver_settings_from(this->config_);
    turbo::source_cloud_from_records(&source_, reinterpret_cast<const u8 *>(frame.data()),
      sizeof(types::Point<TConfig>), static_cast<u32>(frame.size()));
    const auto & map_store = static_cast<const TurboVoxelHashMap<TConfig> *>(map)->active_store();
    const turbo::RegistrationResult result = turbo::registration_solve<false, TConfig::KERNEL>(
      map_store, &source_, initial_guess, correspondence_threshold, kernel_scale, settings, pool_.get());
    turbo::registration_debug_store(&this->debug_, result, settings, source_.count);
    return result.correction * initial_guess;
  }

  std::vector<types::Correspondence<TConfig>> get_correspondences(const std::vector<types::Point<TConfig>> & points,
    const MapHandler<TConfig> * map, const Sophus::SE3f & pose, const float correspondence_threshold) const override
  {
    std::vector<types::Point<TConfig>> frame = points;
    utils::transform_points(pose, frame);
    std::vector<types::Correspondence<TConfig>> correspondences;
    const float threshold_squared = correspondence_threshold * correspondence_threshold;
    for (const auto & point : frame) {
      const types::Correspondence<TConfig> correspondence = map->search_closest_neighbor(point, 1);
      if (correspondence.distance < threshold_squared) correspondences.push_back(correspondence);
    }
    return correspondences;
  }

protected:
  TurboICP(tam::pmg::ParamReferenceManager * pmg, tam::tsl::ReferenceLogger * logger)
  : RegistrationHandler<TConfig>(pmg, logger)
  {
    AlwaysAssert(turbo::source_cloud_init(&source_, turbo::SOURCE_POINT_COUNT_MAX, false));
  }

  TurboICP(const types::RegistrationConfig & config, const types::RegistrationDebug & debug)
  : RegistrationHandler<TConfig>(config, debug)
  {
    AlwaysAssert(turbo::source_cloud_init(&source_, turbo::SOURCE_POINT_COUNT_MAX, false));
  }

  void init_workers(const std::size_t num_threads) override
  {
    if (!pool_) pool_ = turbo::worker_pool_shared(num_threads);
  }

private:
  turbo::SourceCloud source_{};
  std::shared_ptr<tum_turbo::WorkerPool> pool_{};
};
}  // namespace tam::core::state
