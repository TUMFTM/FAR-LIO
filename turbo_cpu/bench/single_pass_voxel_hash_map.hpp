/**
 * @file single_pass_voxel_hash_map.hpp
 * @brief FAR-LIO CPU VoxelHashMap with one k-NN covariance pass in update_points (CUDA semantics), reference only.
 */
#pragma once

#include <algorithm>
#include <memory>
#include <vector>

#include "map_handler/voxel_hash_map.hpp"

namespace far_lio_turbo
{
namespace state = tam::core::state;
namespace types = tam::core::state::types;

/// update_points = transform + add_points; VoxelHashMap::remove_far_points is private, so max_distance must exceed the map extent.
template <typename TConfig>
class SinglePassVoxelHashMap : public state::VoxelHashMap<TConfig>
{
public:
  static std::unique_ptr<state::MapHandler<TConfig>> from_config(
    const types::MapConfig & config, const types::MapDebug & debug)
  {
    return std::unique_ptr<SinglePassVoxelHashMap<TConfig>>(new SinglePassVoxelHashMap<TConfig>(config, debug));
  }

  void update_points(const std::vector<types::Point<TConfig>> & points, const Sophus::SE3f & pose,
    const std::variant<int16_t, types::AdaptiveMapDensity> & map_density = TConfig::MAX_POINTS_PER_VOXEL,
    const int16_t adjacent_voxels = 1, const int16_t num_neighbors = TConfig::NUM_NEIGHBORS) override
  {
    std::vector<types::Point<types::Point_XYZ>> transformed(points.size());
    std::transform(points.cbegin(), points.cend(), transformed.begin(),
      [](const auto & point) { return state::utils::convert_point<TConfig, types::Point_XYZ>(point); });
    state::utils::transform_points(pose, transformed);
    this->add_points(transformed, map_density, adjacent_voxels, num_neighbors);
  }

protected:
  SinglePassVoxelHashMap(const types::MapConfig & config, const types::MapDebug & debug)
  : state::VoxelHashMap<TConfig>(config, debug)
  {
  }
};
}  // namespace far_lio_turbo
