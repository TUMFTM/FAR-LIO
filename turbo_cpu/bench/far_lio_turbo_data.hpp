/**
 * @file far_lio_turbo_data.hpp
 * @brief Loader of the recorded EDGAR frames (16 B PointXYZIRC) and map poses shared by bench and tests.
 */
#pragma once

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <sophus/se3.hpp>
#include <sstream>
#include <string>
#include <vector>

#include "odometry_types/point_types.hpp"
#include "odometry_utils/utils.hpp"

namespace far_lio_turbo
{
constexpr std::size_t RECORD_BYTES = 16U;
constexpr int FRAME_COUNT = 20;

/// Read concat_XX.bin (x, y, z f32 + intensity u8, return type u8, channel u16) into positions.
template <typename TConfig>
inline bool load_frame(const std::string & path, std::vector<tam::core::state::types::Point<TConfig>> * frame)
{
  FILE * stream = std::fopen(path.c_str(), "rb");
  if (stream == nullptr) return false;
  std::fseek(stream, 0, SEEK_END);
  const long size_bytes = std::ftell(stream);
  std::rewind(stream);
  if (size_bytes <= 0 || static_cast<std::size_t>(size_bytes) % RECORD_BYTES != 0U) {
    std::fclose(stream);
    return false;
  }
  const std::size_t record_count = static_cast<std::size_t>(size_bytes) / RECORD_BYTES;
  std::vector<float> records(record_count * 4U);
  const std::size_t read_count = std::fread(records.data(), RECORD_BYTES, record_count, stream);
  std::fclose(stream);
  if (read_count != record_count) return false;
  frame->clear();
  frame->reserve(record_count);
  for (std::size_t record_index = 0; record_index < record_count; ++record_index) {
    tam::core::state::types::Point<TConfig> point{};
    point.pos = Eigen::Vector3f(
      records[4U * record_index + 0U], records[4U * record_index + 1U], records[4U * record_index + 2U]);
    if (!point.pos.allFinite()) continue;
    frame->push_back(point);
  }
  return true;
}

/// map_poses.txt rows: frame stamp_s x y z qx qy qz qw speed roll pitch yaw.
inline bool load_poses(const std::string & path, std::vector<Sophus::SE3f> * poses)
{
  std::ifstream input(path);
  if (!input) return false;
  std::string line;
  poses->clear();
  while (std::getline(input, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream row(line);
    int frame_index = 0;
    double stamp_s = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    if (!(row >> frame_index >> stamp_s >> x >> y >> z >> qx >> qy >> qz >> qw)) return false;
    const Eigen::Quaternionf rotation(
      static_cast<float>(qw), static_cast<float>(qx), static_cast<float>(qy), static_cast<float>(qz));
    poses->emplace_back(rotation.normalized(), Eigen::Vector3f(static_cast<float>(x), static_cast<float>(y),
      static_cast<float>(z)));
  }
  return true;
}

inline std::string frame_path(const std::string & data_directory, const int frame_index)
{
  char name[64];
  std::snprintf(name, sizeof(name), "/concat_%02d.bin", frame_index);
  return data_directory + name;
}

/// Fixed initial-guess perturbation: 0.20 / -0.10 / 0.05 m and 0.5 deg yaw.
inline Sophus::SE3f guess_perturbation()
{
  Eigen::Matrix<float, 6, 1> tangent;
  tangent << 0.20F, -0.10F, 0.05F, 0.0F, 0.0F, 0.00872665F;
  return Sophus::SE3f::exp(tangent);
}

/// External-odometry style guess: last registered pose times the recorded relative motion.
inline Sophus::SE3f initial_guess(const std::vector<Sophus::SE3f> & recorded, const Sophus::SE3f & last_registered,
  const int frame_index, const bool perturb)
{
  if (frame_index == 0) return recorded[0];
  const Sophus::SE3f delta = recorded[frame_index - 1].inverse() * recorded[frame_index];
  return perturb ? last_registered * delta * guess_perturbation() : last_registered * delta;
}

/// Translation [m] and rotation [rad] difference of two poses.
inline void pose_delta(const Sophus::SE3f & first, const Sophus::SE3f & second, double * translation_m,
  double * rotation_rad)
{
  const Sophus::SE3d delta = first.cast<double>().inverse() * second.cast<double>();
  *translation_m = delta.translation().norm();
  *rotation_rad = delta.so3().log().norm();
}
}  // namespace far_lio_turbo
