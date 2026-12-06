/**
 * @file turbo_registration.hpp
 * @brief Fused 1-NN + (G)ICP linearization kernel and Gauss-Newton solver of TurboGICP / TurboICP.
 */
#pragma once

#include <tum_turbo_base/alloc.hpp>
#include <tum_turbo_base/pipeline.hpp>
#include <tum_turbo_base/simd.hpp>

#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <sophus/se3.hpp>

#include "map_handler/turbo/turbo_voxel_store.hpp"
#include "odometry_types/odometry_types.hpp"

namespace tam::core::state::turbo
{
constexpr u32 REGISTRATION_TASK_POINT_COUNT = 512U;
constexpr u32 JTJ_ENTRY_COUNT = 21U;
constexpr u32 JTR_ENTRY_COUNT = 6U;
constexpr u32 LINEAR_SYSTEM_ENTRY_COUNT = JTJ_ENTRY_COUNT + JTR_ENTRY_COUNT;
constexpr u32 SOURCE_POINT_COUNT_MAX = 1U << 18U;
constexpr u32 REGISTRATION_TASK_COUNT_MAX = SOURCE_POINT_COUNT_MAX / REGISTRATION_TASK_POINT_COUNT + 1U;
/// Source points ahead of the current batch whose cached map chunks are prefetched.
constexpr u32 CORRESPONDENCE_PREFETCH_DISTANCE = 32U;
constexpr f32 LM_LAMBDA_MIN = 1.0e-12F;

/// Per-task partials: 21 upper JTJ entries, 6 JTr entries, correspondence count, GICP/ICP error.
struct alignas(64) LinearSystemPartial
{
  f64 entries[LINEAR_SYSTEM_ENTRY_COUNT];
  f64 correspondence_count;
  f64 error;
  f64 reserved[3];
};
static_assert(sizeof(LinearSystemPartial) % 64U == 0U, "partials never share cache lines");

/// Registration source in SoA; arrays hold capacity + LANES entries so full-width loads stay in bounds.
struct SourceCloud
{
  memory_arena arena;
  f32 * x;
  f32 * y;
  f32 * z;
  f32 * covariance[6];   ///< xx, xy, xz, yy, yz, zz in the source frame
  s32 * cached_ref;      ///< certified 1-NN point ref per source point, -1 when a full search is due
  f32 * cached_x;        ///< map-frame query position of the last full search
  f32 * cached_y;
  f32 * cached_z;
  f32 * cached_reach_m;  ///< lower bound on the distance to every other candidate at that position
  f32 * cached_margin_m; ///< distance to the closest voxel face at that position
  f32 * matched_map[3];  ///< map point of the last linearization (0 without correspondence), LM error pass
  f32 * matched_frame[3];  ///< incrementally transformed LM source positions in the map frame
  f32 * matched_precision[6];  ///< precision of the last linearization (0 without correspondence)
  LinearSystemPartial * partials;
  u32 count;
  u32 capacity;
  bool initialized;
};

[[nodiscard]] inline bool source_cloud_init(SourceCloud * source, const u32 capacity, const bool with_covariance)
{
  *source = {};
  const uptr padded_count = capacity + static_cast<uptr>(LANES);
  const u32 array_count = with_covariance ? 27U : 21U;
  uptr total_bytes = 0U;
  for (u32 array_index = 0; array_index < array_count; ++array_index) {
    ArenaMeasurePush<f32>(&total_bytes, padded_count);
  }
  ArenaMeasurePush<LinearSystemPartial>(&total_bytes, REGISTRATION_TASK_COUNT_MAX);
  ArenaInit(&source->arena, total_bytes);
  source->x = PushArray(&source->arena, padded_count, f32);
  source->y = PushArray(&source->arena, padded_count, f32);
  source->z = PushArray(&source->arena, padded_count, f32);
  std::memset(source->x, 0, padded_count * sizeof(f32));
  std::memset(source->y, 0, padded_count * sizeof(f32));
  std::memset(source->z, 0, padded_count * sizeof(f32));
  for (u32 entry = 0; entry < 6U; ++entry) {
    source->covariance[entry] = nullptr;
    if (!with_covariance) continue;
    source->covariance[entry] = PushArray(&source->arena, padded_count, f32);
    std::memset(source->covariance[entry], 0, padded_count * sizeof(f32));
  }
  f32 ** cache_arrays[5] = {&source->cached_x, &source->cached_y, &source->cached_z, &source->cached_reach_m,
    &source->cached_margin_m};
  for (f32 ** cache_array : cache_arrays) {
    *cache_array = PushArray(&source->arena, padded_count, f32);
    std::memset(*cache_array, 0, padded_count * sizeof(f32));
  }
  for (u32 entry = 0; entry < 3U; ++entry) {
    source->matched_map[entry] = PushArray(&source->arena, padded_count, f32);
    std::memset(source->matched_map[entry], 0, padded_count * sizeof(f32));
    source->matched_frame[entry] = PushArray(&source->arena, padded_count, f32);
    std::memset(source->matched_frame[entry], 0, padded_count * sizeof(f32));
  }
  for (u32 entry = 0; entry < 6U; ++entry) {
    source->matched_precision[entry] = PushArray(&source->arena, padded_count, f32);
    std::memset(source->matched_precision[entry], 0, padded_count * sizeof(f32));
  }
  source->cached_ref = PushArray(&source->arena, padded_count, s32);
  std::memset(source->cached_ref, 0xFF, padded_count * sizeof(s32));
  source->partials = PushArray(&source->arena, REGISTRATION_TASK_COUNT_MAX, LinearSystemPartial);
  std::memset(source->partials, 0, REGISTRATION_TASK_COUNT_MAX * sizeof(LinearSystemPartial));
  source->capacity = capacity;
  source->initialized = true;
  return true;
}

inline void source_cloud_destroy(SourceCloud * source)
{
  if (!source->initialized) return;
  ArenaClear(&source->arena);
  source->initialized = false;
}

/// Forget all certified correspondences (new source or new map).
inline void source_cloud_invalidate_cache(SourceCloud * source)
{
  std::memset(source->cached_ref, 0xFF, (source->count + static_cast<uptr>(LANES)) * sizeof(s32));
}

/// Sink view writing positions (and covariances when present) straight into the source arrays.
inline PointSink source_cloud_sink(SourceCloud * source)
{
  PointSink sink{};
  sink.x = source->x;
  sink.y = source->y;
  sink.z = source->z;
  for (u32 entry = 0; entry < 6U; ++entry) sink.covariance[entry] = source->covariance[entry];
  sink.capacity = source->capacity;
  return sink;
}

/// Gather positions of strided records (f32 x, y, z first) into the source.
inline void source_cloud_from_records(SourceCloud * source, const u8 * records, const uptr stride_bytes,
  const u32 record_count)
{
  const u32 count = record_count < source->capacity ? record_count : source->capacity;
  for (u32 record_index = 0; record_index < count; ++record_index) {
    f32 position[3];
    std::memcpy(position, records + record_index * stride_bytes, sizeof(position));
    source->x[record_index] = position[0];
    source->y[record_index] = position[1];
    source->z[record_index] = position[2];
  }
  source->count = count;
}

/// Pose and thresholds broadcast to every registration task.
struct RegistrationStep
{
  f32 rotation[9];    ///< row-major source-to-map rotation
  f32 translation[3];
  f32 distance_squared_threshold;
  f32 kernel_scale;
};

/// Robust kernel weight per lane (FAR-LIO robust_kernel_weight on the squared residual norm).
template <types::RobustKernelType KERNEL>
inline lane_f32 robust_kernel_weight_lanes(const lane_f32 residual_squared, const f32 kernel_scale)
{
  const lane_f32 one = Set1F32(1.0F);
  if constexpr (KERNEL == types::RobustKernelType::HUBER) {
    const lane_f32 scale = Set1F32(kernel_scale);
    return Select(LessThan(residual_squared, scale), one, Divide(scale, residual_squared));
  } else if constexpr (KERNEL == types::RobustKernelType::CAUCHY) {
    const lane_f32 inverse_scale_squared = Set1F32(1.0F / (kernel_scale * kernel_scale));
    return Divide(one, MultiplyAdd(residual_squared, inverse_scale_squared, one));
  } else if constexpr (KERNEL == types::RobustKernelType::GEMANMCCLURE) {
    const lane_f32 denominator = Add(Set1F32(kernel_scale), residual_squared);
    return Divide(Set1F32(kernel_scale * kernel_scale), Multiply(denominator, denominator));
  } else if constexpr (KERNEL == types::RobustKernelType::WELSCH) {
    return SimdExp(Multiply(residual_squared, Set1F32(-1.0F / (kernel_scale * kernel_scale))));
  } else {
    (void)residual_squared;
    (void)kernel_scale;
    return one;
  }
}

/// Map-side data of one SIMD batch, gathered lane by lane after the 1-NN searches.
struct alignas(64) CorrespondenceBatch
{
  f32 source_x[LANES];
  f32 source_y[LANES];
  f32 source_z[LANES];
  f32 map_x[LANES];
  f32 map_y[LANES];
  f32 map_z[LANES];
  f32 map_covariance[6][LANES];
  s32 found[LANES];   ///< -1 when a correspondence closer than the threshold exists
};

/// Symmetric 3x3 per lane.
struct SymmetricLanes
{
  lane_f32 xx;
  lane_f32 xy;
  lane_f32 xz;
  lane_f32 yy;
  lane_f32 yz;
  lane_f32 zz;
};

inline mask symmetric_lanes_nonzero(const SymmetricLanes & matrix)
{
  const lane_f32 threshold = Set1F32(COVARIANCE_ZERO_THRESHOLD);
  return Or(Or(LessThan(threshold, matrix.xx), LessThan(threshold, matrix.yy)), LessThan(threshold, matrix.zz));
}

/// R C R^T for a lane-wise symmetric C and a broadcast rotation.
inline SymmetricLanes symmetric_lanes_rotate(const SymmetricLanes & covariance, const lane_f32 * rotation)
{
  // rotated = R C R^T: first RC (rows), then rows of RC dotted with rows of R.
  lane_f32 product[3][3];
  for (u32 row = 0; row < 3U; ++row) {
    const lane_f32 r0 = rotation[3U * row + 0U];
    const lane_f32 r1 = rotation[3U * row + 1U];
    const lane_f32 r2 = rotation[3U * row + 2U];
    product[row][0] = MultiplyAdd(r2, covariance.xz, MultiplyAdd(r1, covariance.xy, Multiply(r0, covariance.xx)));
    product[row][1] = MultiplyAdd(r2, covariance.yz, MultiplyAdd(r1, covariance.yy, Multiply(r0, covariance.xy)));
    product[row][2] = MultiplyAdd(r2, covariance.zz, MultiplyAdd(r1, covariance.yz, Multiply(r0, covariance.xz)));
  }
  const auto entry = [&](u32 row, u32 column) {
    return MultiplyAdd(product[row][2], rotation[3U * column + 2U],
      MultiplyAdd(product[row][1], rotation[3U * column + 1U], Multiply(product[row][0], rotation[3U * column])));
  };
  return {entry(0, 0), entry(0, 1), entry(0, 2), entry(1, 1), entry(1, 2), entry(2, 2)};
}

/// Closed-form cofactor inverse of an SPD 3x3 per lane; non-finite lanes become zero (FAR-LIO hasNaN rule).
inline SymmetricLanes symmetric_lanes_inverse(const SymmetricLanes & matrix)
{
  const lane_f32 cofactor_xx = NegativeMultiplyAdd(matrix.yz, matrix.yz, Multiply(matrix.yy, matrix.zz));
  const lane_f32 cofactor_xy = NegativeMultiplyAdd(matrix.xy, matrix.zz, Multiply(matrix.xz, matrix.yz));
  const lane_f32 cofactor_xz = NegativeMultiplyAdd(matrix.xz, matrix.yy, Multiply(matrix.xy, matrix.yz));
  const lane_f32 cofactor_yy = NegativeMultiplyAdd(matrix.xz, matrix.xz, Multiply(matrix.xx, matrix.zz));
  const lane_f32 cofactor_yz = NegativeMultiplyAdd(matrix.xx, matrix.yz, Multiply(matrix.xy, matrix.xz));
  const lane_f32 cofactor_zz = NegativeMultiplyAdd(matrix.xy, matrix.xy, Multiply(matrix.xx, matrix.yy));
  const lane_f32 determinant =
    MultiplyAdd(matrix.xz, cofactor_xz, MultiplyAdd(matrix.xy, cofactor_xy, Multiply(matrix.xx, cofactor_xx)));
  const lane_f32 inverse_determinant = Divide(Set1F32(1.0F), determinant);
  const mask finite = IsFinite(inverse_determinant);
  return {MaskApply(finite, Multiply(cofactor_xx, inverse_determinant)),
    MaskApply(finite, Multiply(cofactor_xy, inverse_determinant)),
    MaskApply(finite, Multiply(cofactor_xz, inverse_determinant)),
    MaskApply(finite, Multiply(cofactor_yy, inverse_determinant)),
    MaskApply(finite, Multiply(cofactor_yz, inverse_determinant)),
    MaskApply(finite, Multiply(cofactor_zz, inverse_determinant))};
}

/// Byte offsets of the x coordinates of point refs inside the PositionChunk array.
inline lane_i32 position_byte_offsets(const lane_i32 point_refs)
{
  const lane_i32 chunk_bytes = ShiftLeft<7>(ShiftRightLogical<CHUNK_POINT_SHIFT>(point_refs));
  const lane_i32 lane_bytes = ShiftLeft<2>(BitAnd(point_refs, Set1I32(static_cast<s32>(CHUNK_POINT_COUNT - 1U))));
  return BitOr(chunk_bytes, lane_bytes);
}

/// 1-NN of every lane: certified cache hits skip the search, misses run a full certified search.
template <bool USE_COVARIANCE>
inline void correspondence_batch_search(CorrespondenceBatch * batch, const VoxelStore & map,
  BrickNeighborhoodCache * cache, SourceCloud * source, const u32 point_index, const lane_f32 point_x,
  const lane_f32 point_y, const lane_f32 point_z, const f32 distance_squared_threshold, const u32 lane_count)
{
  static_assert(sizeof(PositionChunk) == 128U, "position_byte_offsets assumes 128-byte chunks");
  const lane_i32 cached_ref = LoadUnalignedI32(source->cached_ref + point_index);
  const mask ref_valid = Not(Equal(cached_ref, Set1I32(-1)));
  const lane_i32 offsets = position_byte_offsets(Select(ref_valid, cached_ref, SetZeroI32()));
  const u8 * position_base = reinterpret_cast<const u8 *>(map.positions);
  const lane_f32 map_x = GatherBytesF32(position_base, offsets);
  const lane_f32 map_y = GatherBytesF32(position_base + offsetof(PositionChunk, y), offsets);
  const lane_f32 map_z = GatherBytesF32(position_base + offsetof(PositionChunk, z), offsets);
  const lane_f32 delta_x = Subtract(map_x, point_x);
  const lane_f32 delta_y = Subtract(map_y, point_y);
  const lane_f32 delta_z = Subtract(map_z, point_z);
  const lane_f32 distance_squared =
    MultiplyAdd(delta_z, delta_z, MultiplyAdd(delta_y, delta_y, Multiply(delta_x, delta_x)));
  const lane_f32 move_x = Subtract(point_x, LoadUnalignedF32(source->cached_x + point_index));
  const lane_f32 move_y = Subtract(point_y, LoadUnalignedF32(source->cached_y + point_index));
  const lane_f32 move_z = Subtract(point_z, LoadUnalignedF32(source->cached_z + point_index));
  const lane_f32 move_m =
    SquareRoot(MultiplyAdd(move_z, move_z, MultiplyAdd(move_y, move_y, Multiply(move_x, move_x))));
  const lane_f32 distance_m = SquareRoot(distance_squared);
  mask certified = And(ref_valid, LessThan(move_m, LoadUnalignedF32(source->cached_margin_m + point_index)));
  certified = And(certified, LessThan(Add(distance_m, move_m), LoadUnalignedF32(source->cached_reach_m + point_index)));
  certified = And(certified, LessThan(distance_squared, Set1F32(distance_squared_threshold)));
  const u32 certified_bits = MaskBits(certified);
  alignas(64) s32 point_refs[LANES];
  StoreUnalignedI32(point_refs, cached_ref);
  for (u32 lane = 0; lane < lane_count; ++lane) {
    if (((certified_bits >> lane) & 1U) != 0U) continue;
    const u32 source_index = point_index + lane;
    const CertifiedNearestNeighbor nearest = voxel_store_find_nearest_certified(map, cache, batch->source_x[lane],
      batch->source_y[lane], batch->source_z[lane], distance_squared_threshold);
    point_refs[lane] = static_cast<s32>(nearest.point_ref);
    source->cached_ref[source_index] = static_cast<s32>(nearest.point_ref);
    source->cached_x[source_index] = batch->source_x[lane];
    source->cached_y[source_index] = batch->source_y[lane];
    source->cached_z[source_index] = batch->source_z[lane];
    source->cached_reach_m[source_index] = nearest.reach_m;
    source->cached_margin_m[source_index] = nearest.face_margin_m;
  }
  for (u32 lane = 0; lane < static_cast<u32>(LANES); ++lane) {
    const u32 point_ref = lane < lane_count ? static_cast<u32>(point_refs[lane]) : INVALID_INDEX;
    batch->found[lane] = point_ref == INVALID_INDEX ? 0 : -1;
    batch->map_x[lane] = 0.0F;
    batch->map_y[lane] = 0.0F;
    batch->map_z[lane] = 0.0F;
    for (u32 entry = 0; entry < 6U; ++entry) batch->map_covariance[entry][lane] = 0.0F;
    if (point_ref == INVALID_INDEX) continue;
    const u32 chunk_index = point_ref_chunk(point_ref);
    const u32 chunk_lane = point_ref_lane(point_ref);
    const PositionChunk & positions = map.positions[chunk_index];
    batch->map_x[lane] = positions.x[chunk_lane];
    batch->map_y[lane] = positions.y[chunk_lane];
    batch->map_z[lane] = positions.z[chunk_lane];
    if constexpr (USE_COVARIANCE) {
      const CovarianceChunk & covariances = map.covariances[chunk_index];
      batch->map_covariance[0][lane] = covariances.xx[chunk_lane];
      batch->map_covariance[1][lane] = covariances.xy[chunk_lane];
      batch->map_covariance[2][lane] = covariances.xz[chunk_lane];
      batch->map_covariance[3][lane] = covariances.yy[chunk_lane];
      batch->map_covariance[4][lane] = covariances.yz[chunk_lane];
      batch->map_covariance[5][lane] = covariances.zz[chunk_lane];
    }
  }
}

/// Precision per lane: (C_map + R C_source R^T)^-1 when both covariances exist, identity otherwise.
inline SymmetricLanes gicp_precision_lanes(const CorrespondenceBatch & batch, const SourceCloud & source,
  const u32 point_index, const lane_f32 * rotation)
{
  const SymmetricLanes source_covariance{LoadUnalignedF32(source.covariance[0] + point_index),
    LoadUnalignedF32(source.covariance[1] + point_index), LoadUnalignedF32(source.covariance[2] + point_index),
    LoadUnalignedF32(source.covariance[3] + point_index), LoadUnalignedF32(source.covariance[4] + point_index),
    LoadUnalignedF32(source.covariance[5] + point_index)};
  const SymmetricLanes map_covariance{LoadUnalignedF32(batch.map_covariance[0]),
    LoadUnalignedF32(batch.map_covariance[1]), LoadUnalignedF32(batch.map_covariance[2]),
    LoadUnalignedF32(batch.map_covariance[3]), LoadUnalignedF32(batch.map_covariance[4]),
    LoadUnalignedF32(batch.map_covariance[5])};
  const mask both_valid = And(symmetric_lanes_nonzero(source_covariance), symmetric_lanes_nonzero(map_covariance));
  const SymmetricLanes rotated = symmetric_lanes_rotate(source_covariance, rotation);
  const SymmetricLanes combined{Add(rotated.xx, map_covariance.xx), Add(rotated.xy, map_covariance.xy),
    Add(rotated.xz, map_covariance.xz), Add(rotated.yy, map_covariance.yy), Add(rotated.yz, map_covariance.yz),
    Add(rotated.zz, map_covariance.zz)};
  const SymmetricLanes inverse = symmetric_lanes_inverse(combined);
  const lane_f32 one = Set1F32(1.0F);
  const lane_f32 zero = SetZeroF32();
  return {Select(both_valid, inverse.xx, one), Select(both_valid, inverse.xy, zero),
    Select(both_valid, inverse.xz, zero), Select(both_valid, inverse.yy, one), Select(both_valid, inverse.yz, zero),
    Select(both_valid, inverse.zz, one)};
}

/// accumulators += w J^T P J (21 upper entries) and w J^T P r (6), J = [I, -[p]x], r = p - q.
inline void linear_system_accumulate(lane_f32 * accumulators, const SymmetricLanes & precision, const lane_f32 weight,
  const lane_f32 point_x, const lane_f32 point_y, const lane_f32 point_z, const lane_f32 residual_x,
  const lane_f32 residual_y, const lane_f32 residual_z)
{
  const lane_f32 p00 = Multiply(weight, precision.xx);
  const lane_f32 p01 = Multiply(weight, precision.xy);
  const lane_f32 p02 = Multiply(weight, precision.xz);
  const lane_f32 p11 = Multiply(weight, precision.yy);
  const lane_f32 p12 = Multiply(weight, precision.yz);
  const lane_f32 p22 = Multiply(weight, precision.zz);
  // M = wP A with A = -[p]x: row i of M is p x (row i of wP).
  const lane_f32 m00 = NegativeMultiplyAdd(p01, point_z, Multiply(p02, point_y));
  const lane_f32 m01 = NegativeMultiplyAdd(p02, point_x, Multiply(p00, point_z));
  const lane_f32 m02 = NegativeMultiplyAdd(p00, point_y, Multiply(p01, point_x));
  const lane_f32 m10 = NegativeMultiplyAdd(p11, point_z, Multiply(p12, point_y));
  const lane_f32 m11 = NegativeMultiplyAdd(p12, point_x, Multiply(p01, point_z));
  const lane_f32 m12 = NegativeMultiplyAdd(p01, point_y, Multiply(p11, point_x));
  const lane_f32 m20 = NegativeMultiplyAdd(p12, point_z, Multiply(p22, point_y));
  const lane_f32 m21 = NegativeMultiplyAdd(p22, point_x, Multiply(p02, point_z));
  const lane_f32 m22 = NegativeMultiplyAdd(p02, point_y, Multiply(p12, point_x));
  // A^T M: row 0 = -pz M1 + py M2, row 1 = pz M0 - px M2, row 2 = -py M0 + px M1.
  const lane_f32 n00 = NegativeMultiplyAdd(point_z, m10, Multiply(point_y, m20));
  const lane_f32 n01 = NegativeMultiplyAdd(point_z, m11, Multiply(point_y, m21));
  const lane_f32 n02 = NegativeMultiplyAdd(point_z, m12, Multiply(point_y, m22));
  const lane_f32 n11 = NegativeMultiplyAdd(point_x, m21, Multiply(point_z, m01));
  const lane_f32 n12 = NegativeMultiplyAdd(point_x, m22, Multiply(point_z, m02));
  const lane_f32 n22 = NegativeMultiplyAdd(point_y, m02, Multiply(point_x, m12));
  // u = wP r, J^T P r = [u; A^T u].
  const lane_f32 u0 = MultiplyAdd(p02, residual_z, MultiplyAdd(p01, residual_y, Multiply(p00, residual_x)));
  const lane_f32 u1 = MultiplyAdd(p12, residual_z, MultiplyAdd(p11, residual_y, Multiply(p01, residual_x)));
  const lane_f32 u2 = MultiplyAdd(p22, residual_z, MultiplyAdd(p12, residual_y, Multiply(p02, residual_x)));
  const lane_f32 v0 = NegativeMultiplyAdd(point_z, u1, Multiply(point_y, u2));
  const lane_f32 v1 = NegativeMultiplyAdd(point_x, u2, Multiply(point_z, u0));
  const lane_f32 v2 = NegativeMultiplyAdd(point_y, u0, Multiply(point_x, u1));
  const lane_f32 terms[LINEAR_SYSTEM_ENTRY_COUNT] = {p00, p01, p02, m00, m01, m02, p11, p12, m10, m11, m12, p22, m20,
    m21, m22, n00, n01, n02, n11, n12, n22, u0, u1, u2, v0, v1, v2};
  for (u32 entry = 0; entry < LINEAR_SYSTEM_ENTRY_COUNT; ++entry) {
    accumulators[entry] = Add(accumulators[entry], terms[entry]);
  }
}

/// Prefetch the map position and covariance lines of the cached correspondences of [point_index, +LANES).
template <bool USE_COVARIANCE>
inline void correspondence_prefetch(const VoxelStore & map, const SourceCloud & source, const u32 point_index)
{
  u32 previous_chunk = INVALID_INDEX;
  for (u32 lane = 0; lane < 8U; ++lane) {
    const s32 cached_ref = source.cached_ref[point_index + lane];
    if (cached_ref < 0) continue;
    const u32 chunk_index = point_ref_chunk(static_cast<u32>(cached_ref));
    if (chunk_index == previous_chunk) continue;
    previous_chunk = chunk_index;
    const u8 * position_bytes = reinterpret_cast<const u8 *>(map.positions + chunk_index);
    PrefetchRead(position_bytes);
    PrefetchRead(position_bytes + 64U);
    if constexpr (USE_COVARIANCE) {
      const u8 * covariance_bytes = reinterpret_cast<const u8 *>(map.covariances + chunk_index);
      PrefetchRead(covariance_bytes);
      PrefetchRead(covariance_bytes + 64U);
      PrefetchRead(covariance_bytes + 128U);
    }
  }
}

/// 0.5 r^T P r per lane (FAR-LIO GICPError / ICPError with r = q - p).
inline lane_f32 quadratic_error_lanes(const SymmetricLanes & precision, const lane_f32 residual_x,
  const lane_f32 residual_y, const lane_f32 residual_z)
{
  const lane_f32 u0 = MultiplyAdd(precision.xz, residual_z, MultiplyAdd(precision.xy, residual_y,
    Multiply(precision.xx, residual_x)));
  const lane_f32 u1 = MultiplyAdd(precision.yz, residual_z, MultiplyAdd(precision.yy, residual_y,
    Multiply(precision.xy, residual_x)));
  const lane_f32 u2 = MultiplyAdd(precision.zz, residual_z, MultiplyAdd(precision.yz, residual_y,
    Multiply(precision.xz, residual_x)));
  const lane_f32 quadratic = MultiplyAdd(residual_z, u2, MultiplyAdd(residual_y, u1, Multiply(residual_x, u0)));
  return Multiply(Set1F32(0.5F), quadratic);
}

/// Fused task: transform, 1-NN, precision, robust weight and normal equations over [begin, end).
/// STORE_MATCHES additionally records map point, precision and error for the Levenberg-Marquardt error pass.
template <bool USE_COVARIANCE, types::RobustKernelType KERNEL, bool STORE_MATCHES>
inline void registration_accumulate_range(const VoxelStore & map, SourceCloud & source,
  const RegistrationStep & step, const u32 begin_index, const u32 end_index, LinearSystemPartial * partial)
{
  BrickNeighborhoodCache cache;
  brick_cache_reset(&cache);
  lane_f32 rotation[9];
  for (u32 entry = 0; entry < 9U; ++entry) rotation[entry] = Set1F32(step.rotation[entry]);
  const lane_f32 translation_x = Set1F32(step.translation[0]);
  const lane_f32 translation_y = Set1F32(step.translation[1]);
  const lane_f32 translation_z = Set1F32(step.translation[2]);
  lane_f32 accumulators[LINEAR_SYSTEM_ENTRY_COUNT];
  for (u32 entry = 0; entry < LINEAR_SYSTEM_ENTRY_COUNT; ++entry) accumulators[entry] = SetZeroF32();
  lane_f32 count_accumulator = SetZeroF32();
  lane_f32 error_accumulator = SetZeroF32();
  CorrespondenceBatch batch;
  for (u32 point_index = begin_index; point_index < end_index; point_index += static_cast<u32>(LANES)) {
    const u32 lane_count = end_index - point_index < static_cast<u32>(LANES) ? end_index - point_index : LANES;
    if (point_index % 8U == 0U && point_index + CORRESPONDENCE_PREFETCH_DISTANCE + 8U <= end_index) {
      correspondence_prefetch<USE_COVARIANCE>(map, source, point_index + CORRESPONDENCE_PREFETCH_DISTANCE);
    }
    const lane_f32 local_x = LoadUnalignedF32(source.x + point_index);
    const lane_f32 local_y = LoadUnalignedF32(source.y + point_index);
    const lane_f32 local_z = LoadUnalignedF32(source.z + point_index);
    const lane_f32 point_x = STORE_MATCHES ? LoadUnalignedF32(source.matched_frame[0] + point_index) :
      MultiplyAdd(rotation[2], local_z, MultiplyAdd(rotation[1], local_y, MultiplyAdd(rotation[0], local_x, translation_x)));
    const lane_f32 point_y = STORE_MATCHES ? LoadUnalignedF32(source.matched_frame[1] + point_index) :
      MultiplyAdd(rotation[5], local_z, MultiplyAdd(rotation[4], local_y, MultiplyAdd(rotation[3], local_x, translation_y)));
    const lane_f32 point_z = STORE_MATCHES ? LoadUnalignedF32(source.matched_frame[2] + point_index) :
      MultiplyAdd(rotation[8], local_z, MultiplyAdd(rotation[7], local_y, MultiplyAdd(rotation[6], local_x, translation_z)));
    StoreUnalignedF32(batch.source_x, point_x);
    StoreUnalignedF32(batch.source_y, point_y);
    StoreUnalignedF32(batch.source_z, point_z);
    correspondence_batch_search<USE_COVARIANCE>(&batch, map, &cache, &source, point_index, point_x, point_y, point_z,
      step.distance_squared_threshold, lane_count);
    const mask found = Equal(LoadUnalignedI32(batch.found), Set1I32(-1));
    if (!Any(found)) {
      if constexpr (STORE_MATCHES) {
        for (u32 entry = 0; entry < 6U; ++entry) StoreUnalignedF32(source.matched_precision[entry] + point_index, SetZeroF32());
      }
      continue;
    }
    const lane_f32 map_x = LoadUnalignedF32(batch.map_x);
    const lane_f32 map_y = LoadUnalignedF32(batch.map_y);
    const lane_f32 map_z = LoadUnalignedF32(batch.map_z);
    const lane_f32 residual_x = Subtract(point_x, map_x);
    const lane_f32 residual_y = Subtract(point_y, map_y);
    const lane_f32 residual_z = Subtract(point_z, map_z);
    const lane_f32 residual_squared =
      MultiplyAdd(residual_z, residual_z, MultiplyAdd(residual_y, residual_y, Multiply(residual_x, residual_x)));
    const lane_f32 weight = MaskApply(found, robust_kernel_weight_lanes<KERNEL>(residual_squared, step.kernel_scale));
    SymmetricLanes precision{Set1F32(1.0F), SetZeroF32(), SetZeroF32(), Set1F32(1.0F), SetZeroF32(), Set1F32(1.0F)};
    if constexpr (USE_COVARIANCE) precision = gicp_precision_lanes(batch, source, point_index, rotation);
    linear_system_accumulate(
      accumulators, precision, weight, point_x, point_y, point_z, residual_x, residual_y, residual_z);
    count_accumulator = Add(count_accumulator, MaskApply(found, Set1F32(1.0F)));
    if constexpr (STORE_MATCHES) {
      const SymmetricLanes stored{MaskApply(found, precision.xx), MaskApply(found, precision.xy),
        MaskApply(found, precision.xz), MaskApply(found, precision.yy), MaskApply(found, precision.yz),
        MaskApply(found, precision.zz)};
      error_accumulator = Add(error_accumulator,
        MaskApply(found, quadratic_error_lanes(stored, residual_x, residual_y, residual_z)));
      StoreUnalignedF32(source.matched_map[0] + point_index, map_x);
      StoreUnalignedF32(source.matched_map[1] + point_index, map_y);
      StoreUnalignedF32(source.matched_map[2] + point_index, map_z);
      StoreUnalignedF32(source.matched_precision[0] + point_index, stored.xx);
      StoreUnalignedF32(source.matched_precision[1] + point_index, stored.xy);
      StoreUnalignedF32(source.matched_precision[2] + point_index, stored.xz);
      StoreUnalignedF32(source.matched_precision[3] + point_index, stored.yy);
      StoreUnalignedF32(source.matched_precision[4] + point_index, stored.yz);
      StoreUnalignedF32(source.matched_precision[5] + point_index, stored.zz);
    }
  }
  f32 sums[LINEAR_SYSTEM_ENTRY_COUNT + 1U];
  for (u32 entry = 0; entry + 3U < LINEAR_SYSTEM_ENTRY_COUNT; entry += 4U) {
    HorizontalSum4F32(accumulators[entry], accumulators[entry + 1U], accumulators[entry + 2U],
      accumulators[entry + 3U], sums + entry);
  }
  sums[24] = HorizontalSumF32(accumulators[24]);
  sums[25] = HorizontalSumF32(accumulators[25]);
  sums[26] = HorizontalSumF32(accumulators[26]);
  for (u32 entry = 0; entry < LINEAR_SYSTEM_ENTRY_COUNT; ++entry) partial->entries[entry] = sums[entry];
  partial->correspondence_count = HorizontalSumF32(count_accumulator);
  partial->error = HorizontalSumF32(error_accumulator);
}

/// Error of the stored matches under the step pose: sum 0.5 (q - T p)^T P (q - T p) over [begin, end).
inline f64 registration_error_range(const SourceCloud & source, const Sophus::SE3f & delta, const u32 begin_index,
  const u32 end_index)
{
  const auto & quaternion = delta.unit_quaternion();
  const lane_f32 qx = Set1F32(quaternion.x());
  const lane_f32 qy = Set1F32(quaternion.y());
  const lane_f32 qz = Set1F32(quaternion.z());
  const lane_f32 qw = Set1F32(quaternion.w());
  const lane_f32 translation_x = Set1F32(delta.translation().x());
  const lane_f32 translation_y = Set1F32(delta.translation().y());
  const lane_f32 translation_z = Set1F32(delta.translation().z());
  const lane_i32 lane_index = LaneIndexI32();
  lane_f32 error_accumulator = SetZeroF32();
  for (u32 point_index = begin_index; point_index < end_index; point_index += static_cast<u32>(LANES)) {
    const s32 lane_count = static_cast<s32>(end_index - point_index);
    const mask valid = LessThan(lane_index, Set1I32(lane_count));
    const lane_f32 local_x = LoadUnalignedF32(source.matched_frame[0] + point_index);
    const lane_f32 local_y = LoadUnalignedF32(source.matched_frame[1] + point_index);
    const lane_f32 local_z = LoadUnalignedF32(source.matched_frame[2] + point_index);
    const lane_f32 twice = Set1F32(2.0F);
    const lane_f32 ux = Multiply(twice, Subtract(Multiply(qy, local_z), Multiply(qz, local_y)));
    const lane_f32 uy = Multiply(twice, Subtract(Multiply(qz, local_x), Multiply(qx, local_z)));
    const lane_f32 uz = Multiply(twice, Subtract(Multiply(qx, local_y), Multiply(qy, local_x)));
    const lane_f32 point_x = Add(translation_x, Add(MultiplyAdd(qw, ux, local_x),
      Subtract(Multiply(qy, uz), Multiply(qz, uy))));
    const lane_f32 point_y = Add(translation_y, Add(MultiplyAdd(qw, uy, local_y),
      Subtract(Multiply(qz, ux), Multiply(qx, uz))));
    const lane_f32 point_z = Add(translation_z, Add(MultiplyAdd(qw, uz, local_z),
      Subtract(Multiply(qx, uy), Multiply(qy, ux))));
    const lane_f32 residual_x = Subtract(LoadUnalignedF32(source.matched_map[0] + point_index), point_x);
    const lane_f32 residual_y = Subtract(LoadUnalignedF32(source.matched_map[1] + point_index), point_y);
    const lane_f32 residual_z = Subtract(LoadUnalignedF32(source.matched_map[2] + point_index), point_z);
    const SymmetricLanes precision{LoadUnalignedF32(source.matched_precision[0] + point_index),
      LoadUnalignedF32(source.matched_precision[1] + point_index), LoadUnalignedF32(source.matched_precision[2] + point_index),
      LoadUnalignedF32(source.matched_precision[3] + point_index), LoadUnalignedF32(source.matched_precision[4] + point_index),
      LoadUnalignedF32(source.matched_precision[5] + point_index)};
    error_accumulator =
      Add(error_accumulator, MaskApply(valid, quadratic_error_lanes(precision, residual_x, residual_y, residual_z)));
  }
  return static_cast<f64>(HorizontalSumF32(error_accumulator));
}

/// Normal equations of one Gauss-Newton step, reduced over tasks in fixed order (thread-count invariant).
struct LinearSystem6
{
  f64 jtj[6][6];
  f64 jtr[6];
  f64 correspondence_count;
  f64 error;   ///< sum of 0.5 r^T P r at the linearization pose (STORE_MATCHES only)
};

template <bool USE_COVARIANCE, types::RobustKernelType KERNEL, bool STORE_MATCHES>
inline void registration_build_linear_system(const VoxelStore & map, SourceCloud * source,
  const RegistrationStep & step, tum_turbo::WorkerPool * pool, LinearSystem6 * system)
{
  const u32 point_count = source->count;
  const u32 task_count = (point_count + REGISTRATION_TASK_POINT_COUNT - 1U) / REGISTRATION_TASK_POINT_COUNT;
  Assert(task_count <= REGISTRATION_TASK_COUNT_MAX);
  SourceCloud * source_view = source;
  auto task = [&map, source_view, &step, point_count](unsigned task_index) {
    const u32 begin_index = task_index * REGISTRATION_TASK_POINT_COUNT;
    const u32 end_index =
      point_count < begin_index + REGISTRATION_TASK_POINT_COUNT ? point_count : begin_index + REGISTRATION_TASK_POINT_COUNT;
    registration_accumulate_range<USE_COVARIANCE, KERNEL, STORE_MATCHES>(
      map, *source_view, step, begin_index, end_index, source_view->partials + task_index);
  };
  if (pool == nullptr) {
    for (u32 task_index = 0; task_index < task_count; ++task_index) task(task_index);
  } else {
    pool->Run(task_count, task);
  }
  f64 totals[LINEAR_SYSTEM_ENTRY_COUNT] = {};
  f64 correspondence_count = 0.0;
  f64 error = 0.0;
  for (u32 task_index = 0; task_index < task_count; ++task_index) {
    const LinearSystemPartial & partial = source->partials[task_index];
    for (u32 entry = 0; entry < LINEAR_SYSTEM_ENTRY_COUNT; ++entry) totals[entry] += partial.entries[entry];
    correspondence_count += partial.correspondence_count;
    error += partial.error;
  }
  u32 entry = 0U;
  for (u32 row = 0; row < 6U; ++row) {
    for (u32 column = row; column < 6U; ++column) {
      system->jtj[row][column] = totals[entry];
      system->jtj[column][row] = totals[entry];
      ++entry;
    }
  }
  for (u32 row = 0; row < 6U; ++row) system->jtr[row] = totals[JTJ_ENTRY_COUNT + row];
  system->correspondence_count = correspondence_count;
  system->error = error;
}

/// Error of the stored matches under step, reduced over tasks in fixed order.
inline f64 registration_evaluate_error(SourceCloud * source, const Sophus::SE3f & step, tum_turbo::WorkerPool * pool)
{
  const u32 point_count = source->count;
  const u32 task_count = (point_count + REGISTRATION_TASK_POINT_COUNT - 1U) / REGISTRATION_TASK_POINT_COUNT;
  Assert(task_count <= REGISTRATION_TASK_COUNT_MAX);
  SourceCloud * source_view = source;
  parallel_run(pool, task_count, [source_view, &step, point_count](const u32 task_index) {
    const u32 begin_index = task_index * REGISTRATION_TASK_POINT_COUNT;
    const u32 end_index = std::min(point_count, begin_index + REGISTRATION_TASK_POINT_COUNT);
    source_view->partials[task_index].error = registration_error_range(*source_view, step, begin_index, end_index);
  });
  f64 error = 0.0;
  for (u32 task_index = 0; task_index < task_count; ++task_index) error += source->partials[task_index].error;
  return error;
}

/// Solve (JTJ + damping I) dx = -JTr by unrolled Cholesky; falls back to Eigen LDLT if not SPD.
inline Eigen::Matrix<float, 6, 1> linear_system_solve(const LinearSystem6 & system, const f64 damping)
{
  f64 lower[6][6] = {};
  bool positive_definite = true;
  for (u32 row = 0; row < 6U && positive_definite; ++row) {
    for (u32 column = 0; column <= row; ++column) {
      f64 sum = system.jtj[row][column] + (row == column ? damping : 0.0);
      for (u32 inner = 0; inner < column; ++inner) sum -= lower[row][inner] * lower[column][inner];
      if (row == column) {
        if (!(sum > 0.0)) {
          positive_definite = false;
          break;
        }
        lower[row][row] = std::sqrt(sum);
      } else {
        lower[row][column] = sum / lower[column][column];
      }
    }
  }
  Eigen::Matrix<float, 6, 1> dx;
  if (!positive_definite) {
    Eigen::Matrix<double, 6, 6> matrix;
    Eigen::Matrix<double, 6, 1> rhs;
    for (u32 row = 0; row < 6U; ++row) {
      rhs(row) = -system.jtr[row];
      for (u32 column = 0; column < 6U; ++column) {
        matrix(row, column) = system.jtj[row][column] + (row == column ? damping : 0.0);
      }
    }
    dx = matrix.ldlt().solve(rhs).cast<float>();
    return dx;
  }
  f64 forward[6];
  for (u32 row = 0; row < 6U; ++row) {
    f64 sum = -system.jtr[row];
    for (u32 inner = 0; inner < row; ++inner) sum -= lower[row][inner] * forward[inner];
    forward[row] = sum / lower[row][row];
  }
  f64 solution[6];
  for (u32 offset = 0; offset < 6U; ++offset) {
    const u32 row = 5U - offset;
    f64 sum = forward[row];
    for (u32 inner = row + 1U; inner < 6U; ++inner) sum -= lower[inner][row] * solution[inner];
    solution[row] = sum / lower[row][row];
  }
  for (u32 row = 0; row < 6U; ++row) dx(row) = static_cast<float>(solution[row]);
  return dx;
}

/// Outcome of one registration, mirrored into RegistrationDebug by the handler.
struct RegistrationResult
{
  Sophus::SE3f correction;   ///< T_icp: applied on top of the initial guess
  f64 time_ms;
  f64 error;                 ///< LM: error at the last linearization
  s64 last_iteration;
  s64 last_inner_iteration;  ///< LM only
  f32 damping;               ///< LM: final lambda, GN: the configured damping
  types::SolverStatus status;
};

enum class SolverType : u8 { GAUSS_NEWTON = 0, LEVENBERG_MARQUARDT = 1 };

struct SolverSettings
{
  s64 max_iterations;
  s64 max_inner_iterations;
  f64 max_time_ms;
  f64 convergence_criterion;
  f64 damping;        ///< GN: added to the JTJ diagonal; LM: initial lambda relative to max |JTJ_ii|
  f64 damping_scale;  ///< LM: lambda growth factor on rejected steps
  SolverType solver_type;
};

/// FAR-LIO RegistrationHandler::solver_state on the step norm.
inline types::SolverStatus solver_status_from_step(const Eigen::Matrix<float, 6, 1> & dx, const f64 convergence)
{
  const f64 dx_norm = static_cast<f64>(dx.norm());
  if (dx_norm <= 1.0e-12) return types::SolverStatus::INVALID;
  if (dx_norm < convergence) return types::SolverStatus::CONVERGED;
  return types::SolverStatus::NOT_CONVERGED;
}

inline void registration_step_from_pose(RegistrationStep * step, const Sophus::SE3f & pose)
{
  const Eigen::Matrix3f rotation = pose.rotationMatrix();
  for (u32 row = 0; row < 3U; ++row) {
    for (u32 column = 0; column < 3U; ++column) step->rotation[3U * row + column] = rotation(row, column);
    step->translation[row] = pose.translation()(row);
  }
}

inline f64 elapsed_ms_since(const std::chrono::steady_clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

/// Gauss-Newton loop of RegistrationHandler::solve_gaussnewton on the fused kernel.
template <bool USE_COVARIANCE, types::RobustKernelType KERNEL>
inline RegistrationResult registration_solve_gauss_newton(const VoxelStore & map, SourceCloud * source,
  const Sophus::SE3f & initial_guess, const f32 correspondence_threshold, const f32 kernel_scale,
  const SolverSettings & settings, tum_turbo::WorkerPool * pool)
{
  const auto start = std::chrono::steady_clock::now();
  RegistrationResult result{Sophus::SE3f(), 0.0, 0.0, 0, 0, static_cast<f32>(settings.damping),
    types::SolverStatus::NOT_CONVERGED};
  RegistrationStep step{};
  step.distance_squared_threshold = correspondence_threshold * correspondence_threshold;
  step.kernel_scale = kernel_scale;
  source_cloud_invalidate_cache(source);
  for (s64 iteration = 0; iteration < settings.max_iterations; ++iteration) {
    registration_step_from_pose(&step, result.correction * initial_guess);
    LinearSystem6 system;
    registration_build_linear_system<USE_COVARIANCE, KERNEL, false>(map, source, step, pool, &system);
    if (system.correspondence_count == 0.0) break;
    const Eigen::Matrix<float, 6, 1> dx = linear_system_solve(system, settings.damping);
    result.correction = Sophus::SE3f::exp(dx) * result.correction;
    result.last_iteration = iteration;
    result.status = solver_status_from_step(dx, settings.convergence_criterion);
    result.time_ms = elapsed_ms_since(start);
    if (result.status != types::SolverStatus::NOT_CONVERGED) break;
    if (result.time_ms >= settings.max_time_ms) break;
  }
  return result;
}

/// Max |JTJ_ii|: scale of the initial Levenberg-Marquardt lambda.
inline f32 linear_system_diagonal_max(const LinearSystem6 & system)
{
  f32 diagonal_max = 0.0F;
  for (u32 row = 0; row < 6U; ++row) diagonal_max = std::max(diagonal_max, std::fabs(static_cast<f32>(system.jtj[row][row])));
  return diagonal_max;
}

/// Gain ratio denominator dx . (lambda dx - JTr) in f32 as FAR-LIO.
inline f32 levenberg_marquardt_predicted_gain(const LinearSystem6 & system, const Eigen::Matrix<float, 6, 1> & dx,
  const f32 lambda)
{
  f32 gain = 0.0F;
  for (u32 row = 0; row < 6U; ++row) gain += dx(row) * (lambda * dx(row) - static_cast<f32>(system.jtr[row]));
  return gain;
}

inline void lm_transform_frame(SourceCloud * source, const Sophus::SE3f & delta,
  const f32 * x, const f32 * y, const f32 * z)
{
  for (u32 point_index = 0; point_index < source->count; ++point_index) {
    const Eigen::Vector3f point = delta * Eigen::Vector3f(x[point_index], y[point_index], z[point_index]);
    for (u32 axis = 0; axis < 3U; ++axis) source->matched_frame[axis][point_index] = point[axis];
  }
}

/// Levenberg-Marquardt loop of RegistrationHandler::solve_levenbergmarquardt on the fused kernel.
template <bool USE_COVARIANCE, types::RobustKernelType KERNEL>
inline RegistrationResult registration_solve_levenberg_marquardt(const VoxelStore & map, SourceCloud * source,
  const Sophus::SE3f & initial_guess, const f32 correspondence_threshold, const f32 kernel_scale,
  const SolverSettings & settings, tum_turbo::WorkerPool * pool)
{
  const auto start = std::chrono::steady_clock::now();
  RegistrationResult result{Sophus::SE3f(), 0.0, 0.0, 0, 0, 0.0F, types::SolverStatus::NOT_CONVERGED};
  RegistrationStep step{};
  step.distance_squared_threshold = correspondence_threshold * correspondence_threshold;
  step.kernel_scale = kernel_scale;
  lm_transform_frame(source, initial_guess, source->x, source->y, source->z);
  source_cloud_invalidate_cache(source);
  f32 lambda = 0.0F;
  for (s64 iteration = 0; iteration < settings.max_iterations; ++iteration) {
    const Sophus::SE3f pose = result.correction * initial_guess;
    registration_step_from_pose(&step, pose);
    LinearSystem6 system;
    registration_build_linear_system<USE_COVARIANCE, KERNEL, true>(map, source, step, pool, &system);
    if (system.correspondence_count == 0.0) break;
    const f32 current_error = static_cast<f32>(system.error);
    result.error = system.error;
    if (iteration == 0) {
      lambda = std::max(static_cast<f32>(settings.damping) * linear_system_diagonal_max(system), LM_LAMBDA_MIN);
    }
    bool step_accepted = false;
    f32 lambda_growth = static_cast<f32>(settings.damping_scale);
    for (s64 inner_iteration = 0; inner_iteration < settings.max_inner_iterations; ++inner_iteration) {
      const Eigen::Matrix<float, 6, 1> dx = linear_system_solve(system, lambda);
      const Sophus::SE3f delta = Sophus::SE3f::exp(dx);
      const f32 candidate_error = static_cast<f32>(registration_evaluate_error(source, delta, pool));
      const f32 rho = (current_error - candidate_error) / levenberg_marquardt_predicted_gain(system, dx, lambda);
      result.last_inner_iteration = inner_iteration;
      const types::SolverStatus candidate_status = solver_status_from_step(dx, settings.convergence_criterion);
      if (rho < 0.0F) {
        if (candidate_status == types::SolverStatus::CONVERGED) {
          result.status = candidate_status;
          step_accepted = true;
          break;
        }
        lambda = std::max(lambda_growth * lambda, LM_LAMBDA_MIN);
        lambda_growth *= 2.0F;
        continue;
      }
      result.correction = delta * result.correction;
      lm_transform_frame(source, delta, source->matched_frame[0], source->matched_frame[1], source->matched_frame[2]);
      result.status = candidate_status;
      const f32 shrink = 1.0F - std::pow(2.0F * rho - 1.0F, 3.0F);
      lambda = std::max(lambda * std::max(1.0F / 3.0F, shrink), LM_LAMBDA_MIN);
      step_accepted = true;
      break;
    }
    if (!step_accepted) break;
    result.last_iteration = iteration;
    result.time_ms = elapsed_ms_since(start);
    if (result.status != types::SolverStatus::NOT_CONVERGED) break;
    if (result.time_ms >= settings.max_time_ms) break;
  }
  result.damping = lambda;
  return result;
}

/// Dispatch on the configured solver.
template <bool USE_COVARIANCE, types::RobustKernelType KERNEL>
inline RegistrationResult registration_solve(const VoxelStore & map, SourceCloud * source,
  const Sophus::SE3f & initial_guess, const f32 correspondence_threshold, const f32 kernel_scale,
  const SolverSettings & settings, tum_turbo::WorkerPool * pool)
{
  if (settings.solver_type == SolverType::LEVENBERG_MARQUARDT) {
    return registration_solve_levenberg_marquardt<USE_COVARIANCE, KERNEL>(
      map, source, initial_guess, correspondence_threshold, kernel_scale, settings, pool);
  }
  return registration_solve_gauss_newton<USE_COVARIANCE, KERNEL>(
    map, source, initial_guess, correspondence_threshold, kernel_scale, settings, pool);
}
}  // namespace tam::core::state::turbo
