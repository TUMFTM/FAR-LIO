// Mostly adopted from Casey Muratoris Handmade Hero API and extended for different kinds of problems

#pragma once

#include "tum_turbo_base/types.hpp"

#include <array>
#include <limits>
#include <math.h>

#if defined(__BMI2__)
#include <immintrin.h>
#endif

// ---- IEEE-754 binary16 conversion (round to nearest even), shared by both backends ---------
constexpr u32 F16_SIGN_BIT = 0x8000U;
constexpr u32 F16_EXPONENT_MASK = 0x7C00U;
constexpr u32 F16_QUIET_BIT = 0x0200U;
constexpr u32 F32_ABSOLUTE_MASK = 0x7FFFFFFFU;
constexpr u32 F32_INFINITY_BITS = 0x7F800000U;
constexpr u32 F32_F16_OVERFLOW_BITS = 0x477FF000U;   // 65520: the first value that rounds to infinity
constexpr u32 F32_F16_NORMAL_MIN_BITS = 0x38800000U; // 2^-14
constexpr u32 F32_F16_HALF_MIN_BITS = 0x33000000U;   // 2^-25: rounds to zero (tie to even)
constexpr u32 F32_F16_REBIAS_BITS = 0x38000000U;     // (127 - 15) << 23

static inline u16 F32ToF16Bits(f32 value)
{
  u32 bits;
  __builtin_memcpy(&bits, &value, sizeof(bits));
  const u32 sign = (bits >> 16U) & F16_SIGN_BIT;
  const u32 absolute = bits & F32_ABSOLUTE_MASK;
  if (absolute > F32_INFINITY_BITS) {
    return static_cast<u16>(sign | F16_EXPONENT_MASK | F16_QUIET_BIT | ((absolute >> 13U) & 0x3FFU));
  }
  if (absolute >= F32_F16_OVERFLOW_BITS) return static_cast<u16>(sign | F16_EXPONENT_MASK);
  if (absolute >= F32_F16_NORMAL_MIN_BITS) {
    const u32 rebased = absolute - F32_F16_REBIAS_BITS;
    return static_cast<u16>(sign | ((rebased + 0xFFFU + ((rebased >> 13U) & 1U)) >> 13U));
  }
  if (absolute <= F32_F16_HALF_MIN_BITS) return static_cast<u16>(sign);
  // subnormal half: the 24-bit significand in units of 2^-24, shift in [14, 24]
  const u32 exponent = absolute >> 23U;
  const u32 significand = (absolute & 0x7FFFFFU) | 0x800000U;
  const u32 shift = 126U - exponent;
  u32 quotient = significand >> shift;
  const u32 remainder = significand & ((1U << shift) - 1U);
  const u32 halfway = 1U << (shift - 1U);
  if (remainder > halfway || (remainder == halfway && (quotient & 1U) != 0U)) ++quotient;
  return static_cast<u16>(sign | quotient);
}

static inline f32 F16BitsToF32(u16 half_bits)
{
  const u32 sign = (static_cast<u32>(half_bits) & F16_SIGN_BIT) << 16U;
  const u32 exponent = (static_cast<u32>(half_bits) >> 10U) & 0x1FU;
  const u32 mantissa = static_cast<u32>(half_bits) & 0x3FFU;
  u32 bits;
  if (exponent == 0x1FU) {
    bits = sign | F32_INFINITY_BITS | (mantissa != 0U ? 0x400000U : 0U) | (mantissa << 13U);
  } else if (exponent != 0U) {
    bits = sign | ((exponent + 112U) << 23U) | (mantissa << 13U);
  } else {
    // zero or subnormal: mantissa * 2^-24 is exact in f32
    const f32 magnitude = static_cast<f32>(mantissa) * 5.9604644775390625e-8f;
    __builtin_memcpy(&bits, &magnitude, sizeof(bits));
    bits |= sign;
  }
  f32 value;
  __builtin_memcpy(&value, &bits, sizeof(value));
  return value;
}

// The backend follows the TUM_TURBO_SIMD build option of tum_turbo_base: AVX2 by default,
// SCALAR (one lane) when TUM_TURBO_SIMD_SCALAR is defined. Masks hold all-ones or all-zeros
// per lane; integer lanes are 32-bit two's complement.
#if !defined(TUM_TURBO_SIMD_SCALAR)
#if !defined(__AVX2__) || !defined(__FMA__)
#error "tum_turbo_base AVX2 backend requires -mavx2 -mfma; link tum_turbo_base::tum_turbo_base"
#endif
#include <immintrin.h>

#define SIMD_BACKEND_AVX2 1
// Backend-specific mangling keeps AVX2 and scalar lane types apart if both end up in one program.
inline namespace turbo_simd_avx2 {
constexpr s32 LANES = 8;

struct lane_i32 { __m256i value; };
struct lane_f32 { __m256 value; };
struct mask { __m256i value; };

// ---- construction, loads and stores --------------------------------------------------------
static inline lane_i32 Set1I32(s32 value) { return {_mm256_set1_epi32(value)}; }
static inline lane_i32 SetZeroI32() { return {_mm256_setzero_si256()}; }
static inline lane_f32 Set1F32(f32 value) { return {_mm256_set1_ps(value)}; }
static inline lane_f32 SetZeroF32() { return {_mm256_setzero_ps()}; }
static inline lane_i32 LaneIndexI32() { return {_mm256_setr_epi32(0, 1, 2, 3, 4, 5, 6, 7)}; }
static inline lane_f32 LaneIndexF32() { return {_mm256_setr_ps(0, 1, 2, 3, 4, 5, 6, 7)}; }
static inline lane_f32 LoadUnalignedF32(const f32* values) { return {_mm256_loadu_ps(values)}; }
static inline lane_i32 LoadUnalignedI32(const s32* values)
{
  return {_mm256_loadu_si256(reinterpret_cast<const __m256i*>(values))};
}
static inline lane_i32 LoadUnalignedU32(const u32* values)
{
  return {_mm256_loadu_si256(reinterpret_cast<const __m256i*>(values))};
}
static inline void StoreUnalignedF32(f32* values, lane_f32 lanes) { _mm256_storeu_ps(values, lanes.value); }
static inline void StoreUnalignedI32(s32* values, lane_i32 lanes)
{
  _mm256_storeu_si256(reinterpret_cast<__m256i*>(values), lanes.value);
}
// values must be 32-byte aligned.
static inline void StoreAlignedI32(s32* values, lane_i32 lanes)
{
  _mm256_store_si256(reinterpret_cast<__m256i*>(values), lanes.value);
}
static inline void StoreUnalignedU32(u32* values, lane_i32 lanes)
{
  _mm256_storeu_si256(reinterpret_cast<__m256i*>(values), lanes.value);
}
// Zero-extend one u16 per lane.
static inline lane_i32 LoadU16AsI32(const u16* values)
{
  return {_mm256_cvtepu16_epi32(_mm_loadu_si128(reinterpret_cast<const __m128i*>(values)))};
}
// Narrow lanes holding values in [0, 65535] to one u16 each.
static inline void StoreI32AsU16(u16* values, lane_i32 lanes)
{
  const __m256i packed = _mm256_permute4x64_epi64(_mm256_packus_epi32(lanes.value, lanes.value), 0x08);
  _mm_storeu_si128(reinterpret_cast<__m128i*>(values), _mm256_castsi256_si128(packed));
}
// Select lanes whose u64 word is zero.
static inline mask ZeroU64(const u64* values)
{
  const __m256i lower = _mm256_cmpeq_epi64(
    _mm256_loadu_si256(reinterpret_cast<const __m256i*>(values)), _mm256_setzero_si256());
  const __m256i upper = _mm256_cmpeq_epi64(
    _mm256_loadu_si256(reinterpret_cast<const __m256i*>(values + 4)), _mm256_setzero_si256());
  // low dwords of both: [l0 l1 u0 u1 | l2 l3 u2 u3], then 64-bit chunks reordered 0 2 1 3
  const __m256 interleaved = _mm256_shuffle_ps(_mm256_castsi256_ps(lower), _mm256_castsi256_ps(upper), 0x88);
  return {_mm256_permute4x64_epi64(_mm256_castps_si256(interleaved), 0xD8)};
}
template <int SCALE = 4> static inline lane_f32 GatherF32(const f32* base, lane_i32 indices)
{
  return {_mm256_i32gather_ps(base, indices.value, SCALE)};
}
// One 32-bit field per lane at base + byte offset: fields of packed records of any stride.
static inline lane_f32 GatherBytesF32(const u8* base, lane_i32 byte_offsets)
{
  return {_mm256_i32gather_ps(reinterpret_cast<const float*>(base), byte_offsets.value, 1)};
}
static inline lane_i32 GatherBytesI32(const u8* base, lane_i32 byte_offsets)
{
  return {_mm256_i32gather_epi32(reinterpret_cast<const int*>(base), byte_offsets.value, 1)};
}

// ---- float arithmetic ----------------------------------------------------------------------
static inline lane_f32 Add(lane_f32 left, lane_f32 right) { return {_mm256_add_ps(left.value, right.value)}; }
static inline lane_f32 Subtract(lane_f32 left, lane_f32 right) { return {_mm256_sub_ps(left.value, right.value)}; }
static inline lane_f32 Multiply(lane_f32 left, lane_f32 right) { return {_mm256_mul_ps(left.value, right.value)}; }
static inline lane_f32 Divide(lane_f32 left, lane_f32 right) { return {_mm256_div_ps(left.value, right.value)}; }
static inline lane_f32 SquareRoot(lane_f32 value) { return {_mm256_sqrt_ps(value.value)}; }
static inline lane_f32 Minimum(lane_f32 left, lane_f32 right) { return {_mm256_min_ps(left.value, right.value)}; }
static inline lane_f32 Maximum(lane_f32 left, lane_f32 right) { return {_mm256_max_ps(left.value, right.value)}; }
static inline lane_f32 Absolute(lane_f32 value)
{
  return {_mm256_and_ps(value.value, _mm256_castsi256_ps(_mm256_set1_epi32(0x7fffffff)))};
}
// first * second + third with a single rounding.
static inline lane_f32 MultiplyAdd(lane_f32 first, lane_f32 second, lane_f32 third)
{
  return {_mm256_fmadd_ps(first.value, second.value, third.value)};
}
// third - first * second with a single rounding.
static inline lane_f32 NegativeMultiplyAdd(lane_f32 first, lane_f32 second, lane_f32 third)
{
  return {_mm256_fnmadd_ps(first.value, second.value, third.value)};
}
static inline lane_i32 FloorToI32(lane_f32 value) { return {_mm256_cvtps_epi32(_mm256_floor_ps(value.value))}; }
// Nearest-even rounding without exceptions: bitwise equal to lrintf in the default rounding mode.
static inline lane_i32 RoundNearestI32(lane_f32 value)
{
  return {_mm256_cvtps_epi32(_mm256_round_ps(value.value, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC))};
}
static inline lane_f32 ConvertToF32(lane_i32 value) { return {_mm256_cvtepi32_ps(value.value)}; }
static inline lane_i32 BitCastToI32(lane_f32 value) { return {_mm256_castps_si256(value.value)}; }
static inline lane_f32 BitCastToF32(lane_i32 value) { return {_mm256_castsi256_ps(value.value)}; }

// ---- integer arithmetic --------------------------------------------------------------------
static inline lane_i32 Add(lane_i32 left, lane_i32 right) { return {_mm256_add_epi32(left.value, right.value)}; }
static inline lane_i32 Subtract(lane_i32 left, lane_i32 right) { return {_mm256_sub_epi32(left.value, right.value)}; }
static inline lane_i32 Minimum(lane_i32 left, lane_i32 right) { return {_mm256_min_epi32(left.value, right.value)}; }
static inline lane_i32 Maximum(lane_i32 left, lane_i32 right) { return {_mm256_max_epi32(left.value, right.value)}; }
static inline lane_i32 BitAnd(lane_i32 left, lane_i32 right) { return {_mm256_and_si256(left.value, right.value)}; }
static inline lane_i32 Multiply(lane_i32 left, lane_i32 right) { return {_mm256_mullo_epi32(left.value, right.value)}; }
static inline lane_i32 BitOr(lane_i32 left, lane_i32 right) { return {_mm256_or_si256(left.value, right.value)}; }
static inline lane_i32 BitXor(lane_i32 left, lane_i32 right) { return {_mm256_xor_si256(left.value, right.value)}; }
template <int BITS> static inline lane_i32 ShiftLeft(lane_i32 value) { return {_mm256_slli_epi32(value.value, BITS)}; }
template <int BITS> static inline lane_i32 ShiftRightLogical(lane_i32 value)
{
  return {_mm256_srli_epi32(value.value, BITS)};
}
// Sign-propagating shift: floor division by 2^BITS.
template <int BITS> static inline lane_i32 ShiftRightArithmetic(lane_i32 value)
{
  return {_mm256_srai_epi32(value.value, BITS)};
}
// Each lane shifted right by its own count in [0, 31].
static inline lane_i32 ShiftRightLogicalVariable(lane_i32 value, lane_i32 bits)
{
  return {_mm256_srlv_epi32(value.value, bits.value)};
}
// Inclusive running sum across lanes in index order.
static inline lane_i32 InclusivePrefixSum(lane_i32 value)
{
  __m256i sum = _mm256_add_epi32(value.value, _mm256_slli_si256(value.value, 4));
  sum = _mm256_add_epi32(sum, _mm256_slli_si256(sum, 8));
  // lane 3 broadcast within its half, moved to the upper half with the lower half zeroed
  const __m256i half_totals = _mm256_shuffle_epi32(sum, 0xFF);
  return {_mm256_add_epi32(sum, _mm256_permute2x128_si256(half_totals, half_totals, 0x08))};
}
static inline s32 LastLane(lane_i32 value) { return _mm256_extract_epi32(value.value, 7); }

// ---- comparisons and masks -----------------------------------------------------------------
static inline mask Equal(lane_f32 left, lane_f32 right)
{
  return {_mm256_castps_si256(_mm256_cmp_ps(left.value, right.value, _CMP_EQ_OQ))};
}
static inline mask LessThan(lane_f32 left, lane_f32 right)
{
  return {_mm256_castps_si256(_mm256_cmp_ps(left.value, right.value, _CMP_LT_OQ))};
}
static inline mask LessEqual(lane_f32 left, lane_f32 right)
{
  return {_mm256_castps_si256(_mm256_cmp_ps(left.value, right.value, _CMP_LE_OQ))};
}
// !(left < right): also true when either side is NaN.
static inline mask NotLessThan(lane_f32 left, lane_f32 right)
{
  return {_mm256_castps_si256(_mm256_cmp_ps(left.value, right.value, _CMP_NLT_UQ))};
}
static inline mask Equal(lane_i32 left, lane_i32 right) { return {_mm256_cmpeq_epi32(left.value, right.value)}; }
static inline mask LessThan(lane_i32 left, lane_i32 right) { return {_mm256_cmpgt_epi32(right.value, left.value)}; }
static inline mask GreaterThan(lane_i32 left, lane_i32 right) { return {_mm256_cmpgt_epi32(left.value, right.value)}; }
static inline mask NoLanes() { return {_mm256_setzero_si256()}; }
static inline mask AllLanes() { return {_mm256_set1_epi32(-1)}; }
static inline mask And(mask left, mask right) { return {_mm256_and_si256(left.value, right.value)}; }
static inline mask Or(mask left, mask right) { return {_mm256_or_si256(left.value, right.value)}; }
static inline mask Not(mask value) { return {_mm256_xor_si256(value.value, _mm256_set1_epi32(-1))}; }
// (~clear) & keep.
static inline mask AndNot(mask clear, mask keep) { return {_mm256_andnot_si256(clear.value, keep.value)}; }
static inline lane_f32 AndNot(lane_f32 clear, lane_f32 keep) { return {_mm256_andnot_ps(clear.value, keep.value)}; }
// Inactive lanes become +0.0 with one AND instead of a variable blend.
static inline lane_f32 MaskApply(mask selection, lane_f32 value)
{
  return {_mm256_and_ps(_mm256_castsi256_ps(selection.value), value.value)};
}
static inline u32 MaskBits(mask value) { return (u32)_mm256_movemask_ps(_mm256_castsi256_ps(value.value)); }
static inline bool Any(mask value) { return _mm256_testz_si256(value.value, value.value) == 0; }
static inline lane_f32 Select(mask selection, lane_f32 when_true, lane_f32 when_false)
{
  return {_mm256_blendv_ps(when_false.value, when_true.value, _mm256_castsi256_ps(selection.value))};
}
static inline lane_i32 Select(mask selection, lane_i32 when_true, lane_i32 when_false)
{
  return {_mm256_blendv_epi8(when_false.value, when_true.value, selection.value)};
}

// ---- lane movement and reductions ----------------------------------------------------------
// Lane i of the result is lane order[i] of the input.
static inline lane_f32 PermuteF32(lane_f32 lanes, lane_i32 order)
{
  return {_mm256_permutevar8x32_ps(lanes.value, order.value)};
}
static inline lane_i32 PermuteI32(lane_i32 lanes, lane_i32 order)
{
  return {_mm256_permutevar8x32_epi32(lanes.value, order.value)};
}
static inline f32 HorizontalSumF32(lane_f32 lanes)
{
  const __m128 halves = _mm_add_ps(_mm256_castps256_ps128(lanes.value), _mm256_extractf128_ps(lanes.value, 1));
  const __m128 pairs = _mm_add_ps(halves, _mm_movehl_ps(halves, halves));
  return _mm_cvtss_f32(_mm_add_ss(pairs, _mm_shuffle_ps(pairs, pairs, 0x55)));
}
static inline f32 HorizontalMinimumF32(lane_f32 lanes)
{
  const __m128 halves = _mm_min_ps(_mm256_castps256_ps128(lanes.value), _mm256_extractf128_ps(lanes.value, 1));
  const __m128 pairs = _mm_min_ps(halves, _mm_movehl_ps(halves, halves));
  return _mm_cvtss_f32(_mm_min_ss(pairs, _mm_shuffle_ps(pairs, pairs, 0x55)));
}
static inline f32 HorizontalMaximumF32(lane_f32 lanes)
{
  const __m128 halves = _mm_max_ps(_mm256_castps256_ps128(lanes.value), _mm256_extractf128_ps(lanes.value, 1));
  const __m128 pairs = _mm_max_ps(halves, _mm_movehl_ps(halves, halves));
  return _mm_cvtss_f32(_mm_max_ss(pairs, _mm_shuffle_ps(pairs, pairs, 0x55)));
}

// Four simultaneous HorizontalSumF32, each with the same summation order: out[i] = sum of lanes of the i-th input.
static inline void HorizontalSum4F32(lane_f32 first, lane_f32 second, lane_f32 third, lane_f32 fourth, f32* sums)
{
  // [h_first | h_second] and [h_third | h_fourth] with h = lower half + upper half
  const __m256 halves_01 = _mm256_add_ps(_mm256_permute2f128_ps(first.value, second.value, 0x20),
                                         _mm256_permute2f128_ps(first.value, second.value, 0x31));
  const __m256 halves_23 = _mm256_add_ps(_mm256_permute2f128_ps(third.value, fourth.value, 0x20),
                                         _mm256_permute2f128_ps(third.value, fourth.value, 0x31));
  // [h0 + h2 and h1 + h3 of first, third | of second, fourth]
  const __m256 pairs = _mm256_add_ps(_mm256_unpacklo_ps(halves_01, halves_23), _mm256_unpackhi_ps(halves_01, halves_23));
  const __m256 totals = _mm256_add_ps(pairs, _mm256_permute_ps(pairs, 0x4E));
  _mm_storeu_ps(sums, _mm_unpacklo_ps(_mm256_castps256_ps128(totals), _mm256_extractf128_ps(totals, 1)));
}

// ---- partial loads and stores --------------------------------------------------------------
// Lane masks for count in [0, LANES]: PARTIAL_LANE_MASKS + LANES - count.
alignas(32) inline constexpr s32 PARTIAL_LANE_MASKS[16] = {-1, -1, -1, -1, -1, -1, -1, -1, 0, 0, 0, 0, 0, 0, 0, 0};

static inline __m256i PartialLaneMask(s32 count)
{
  Assert(count >= 0);
  Assert(count <= LANES);
  return _mm256_loadu_si256(reinterpret_cast<const __m256i*>(PARTIAL_LANE_MASKS + LANES - count));
}
// Load the first count values without reading past them; the other lanes hold fill.
static inline lane_f32 LoadPartialF32(const f32* values, s32 count, f32 fill)
{
  if (count >= LANES) return {_mm256_loadu_ps(values)};
  const __m256i lanes = PartialLaneMask(count < 0 ? 0 : count);
  return {_mm256_blendv_ps(_mm256_set1_ps(fill), _mm256_maskload_ps(values, lanes), _mm256_castsi256_ps(lanes))};
}
// Store the first count lanes without writing past them.
static inline void StorePartialF32(f32* values, lane_f32 lanes, s32 count)
{
  if (count >= LANES) {
    _mm256_storeu_ps(values, lanes.value);
    return;
  }
  _mm256_maskstore_ps(values, PartialLaneMask(count < 0 ? 0 : count), lanes.value);
}

// ---- narrow stores and conversions -----------------------------------------------------------
// One byte per lane, 1 where the mask bit is set: writes LANES bytes.
static inline void StoreMaskBytes(u8* target, u32 mask_bits)
{
  Assert(mask_bits < (1U << LANES));
#if defined(__BMI2__)
  const u64 bytes = _pdep_u64(mask_bits, 0x0101010101010101ULL);
  __builtin_memcpy(target, &bytes, sizeof(bytes));
#else
  for (s32 lane = 0; lane < LANES; ++lane) target[lane] = static_cast<u8>((mask_bits >> lane) & 1U);
#endif
}
// Narrow lanes holding values in [0, 255] to one byte each: writes LANES bytes.
static inline void StoreI32AsU8(u8* target, lane_i32 lanes)
{
  const __m256i words = _mm256_packus_epi32(lanes.value, lanes.value);
  const __m256i bytes = _mm256_packus_epi16(words, words);
  const __m128i joined = _mm_unpacklo_epi32(_mm256_castsi256_si128(bytes), _mm256_extracti128_si256(bytes, 1));
  _mm_storel_epi64(reinterpret_cast<__m128i*>(target), joined);
}
// Lane i of low_words and high_words as the halves of target[i] (little endian).
static inline void StoreU32PairsAsU64(u64* target, lane_i32 low_words, lane_i32 high_words)
{
  const __m256i pairs_0145 = _mm256_unpacklo_epi32(low_words.value, high_words.value);
  const __m256i pairs_2367 = _mm256_unpackhi_epi32(low_words.value, high_words.value);
  _mm256_storeu_si256(reinterpret_cast<__m256i*>(target), _mm256_permute2x128_si256(pairs_0145, pairs_2367, 0x20));
  _mm256_storeu_si256(reinterpret_cast<__m256i*>(target + 4), _mm256_permute2x128_si256(pairs_0145, pairs_2367, 0x31));
}
// IEEE binary16 bits of each lane, round to nearest even.
static inline void StoreF16Batch(u16* target, lane_f32 lanes)
{
#if defined(__F16C__)
  _mm_storeu_si128(reinterpret_cast<__m128i*>(target), _mm256_cvtps_ph(lanes.value, _MM_FROUND_TO_NEAREST_INT));
#else
  alignas(32) f32 values[LANES];
  _mm256_store_ps(values, lanes.value);
  for (s32 lane = 0; lane < LANES; ++lane) target[lane] = F32ToF16Bits(values[lane]);
#endif
}
static inline lane_f32 LoadF16Batch(const u16* source)
{
#if defined(__F16C__)
  return {_mm256_cvtph_ps(_mm_loadu_si128(reinterpret_cast<const __m128i*>(source)))};
#else
  alignas(32) f32 values[LANES];
  for (s32 lane = 0; lane < LANES; ++lane) values[lane] = F16BitsToF32(source[lane]);
  return {_mm256_load_ps(values)};
#endif
}
// (s32)floor((f64(value) - origin) / divisor) per lane, in f64 as the scalar expression.
static inline lane_i32 FloorOffsetDivideF64ToI32(lane_f32 value, f64 origin, f64 divisor)
{
  const __m256d origins = _mm256_set1_pd(origin);
  const __m256d divisors = _mm256_set1_pd(divisor);
  const __m256d lower = _mm256_cvtps_pd(_mm256_castps256_ps128(value.value));
  const __m256d upper = _mm256_cvtps_pd(_mm256_extractf128_ps(value.value, 1));
  const __m128i lower_cells = _mm256_cvttpd_epi32(_mm256_floor_pd(_mm256_div_pd(_mm256_sub_pd(lower, origins), divisors)));
  const __m128i upper_cells = _mm256_cvttpd_epi32(_mm256_floor_pd(_mm256_div_pd(_mm256_sub_pd(upper, origins), divisors)));
  return {_mm256_set_m128i(upper_cells, lower_cells)};
}

// ---- packed XYZ records ----------------------------------------------------------------------
// Eight packed XYZ points (24 floats) to SoA with in-lane shuffles: halves hold points 0-3 and 4-7.
static inline void LoadPackedPoint3Batch(const f32* packed_points, lane_f32* x, lane_f32* y, lane_f32* z)
{
  // [x0 y0 z0 x1 | x4 y4 z4 x5], [y1 z1 x2 y2 | y5 z5 x6 y6], [z2 x3 y3 z3 | z6 x7 y7 z7]
  const __m256 points_03 = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_loadu_ps(packed_points + 0)), _mm_loadu_ps(packed_points + 12), 1);
  const __m256 points_14 = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_loadu_ps(packed_points + 4)), _mm_loadu_ps(packed_points + 16), 1);
  const __m256 points_25 = _mm256_insertf128_ps(_mm256_castps128_ps256(_mm_loadu_ps(packed_points + 8)), _mm_loadu_ps(packed_points + 20), 1);
  const __m256 x2_y2_x3_y3 = _mm256_shuffle_ps(points_14, points_25, _MM_SHUFFLE(2, 1, 3, 2));
  const __m256 y0_z0_y1_z1 = _mm256_shuffle_ps(points_03, points_14, _MM_SHUFFLE(1, 0, 2, 1));
  x->value = _mm256_shuffle_ps(points_03, x2_y2_x3_y3, _MM_SHUFFLE(2, 0, 3, 0));
  y->value = _mm256_shuffle_ps(y0_z0_y1_z1, x2_y2_x3_y3, _MM_SHUFFLE(3, 1, 2, 0));
  z->value = _mm256_shuffle_ps(y0_z0_y1_z1, points_25, _MM_SHUFFLE(3, 0, 3, 1));
}
// Interleave coordinate lanes into contiguous XYZ records: the inverse shuffles, then three 32-byte stores.
static inline void StorePackedPoint3Batch(f32* packed_points, lane_f32 point_x, lane_f32 point_y, lane_f32 point_z)
{
  const __m256 x0_x2_y0_y2 = _mm256_shuffle_ps(point_x.value, point_y.value, _MM_SHUFFLE(2, 0, 2, 0));
  const __m256 y1_y3_z1_z3 = _mm256_shuffle_ps(point_y.value, point_z.value, _MM_SHUFFLE(3, 1, 3, 1));
  const __m256 z0_z2_x1_x3 = _mm256_shuffle_ps(point_z.value, point_x.value, _MM_SHUFFLE(3, 1, 2, 0));
  const __m256 points_03 = _mm256_shuffle_ps(x0_x2_y0_y2, z0_z2_x1_x3, _MM_SHUFFLE(2, 0, 2, 0));
  const __m256 points_14 = _mm256_shuffle_ps(y1_y3_z1_z3, x0_x2_y0_y2, _MM_SHUFFLE(3, 1, 2, 0));
  const __m256 points_25 = _mm256_shuffle_ps(z0_z2_x1_x3, y1_y3_z1_z3, _MM_SHUFFLE(3, 1, 3, 1));
  _mm256_storeu_ps(packed_points + 0, _mm256_permute2f128_ps(points_03, points_14, 0x20));
  _mm256_storeu_ps(packed_points + 8, _mm256_permute2f128_ps(points_25, points_03, 0x30));
  _mm256_storeu_ps(packed_points + 16, _mm256_permute2f128_ps(points_14, points_25, 0x31));
}
// Four leading f32 fields of eight records stride_bytes apart (stride >= 16, no gather): 4 x 4 transposes per half.
static inline void LoadStridedPoint4Batch(const u8* records, uptr stride_bytes, lane_f32* x, lane_f32* y, lane_f32* z, lane_f32* w)
{
  Assert(stride_bytes >= 4U * sizeof(f32));
  const auto record = [records, stride_bytes](uptr record_index) {
    return _mm_loadu_ps(reinterpret_cast<const f32*>(records + record_index * stride_bytes));
  };
  const __m256 records_04 = _mm256_insertf128_ps(_mm256_castps128_ps256(record(0)), record(4), 1);
  const __m256 records_15 = _mm256_insertf128_ps(_mm256_castps128_ps256(record(1)), record(5), 1);
  const __m256 records_26 = _mm256_insertf128_ps(_mm256_castps128_ps256(record(2)), record(6), 1);
  const __m256 records_37 = _mm256_insertf128_ps(_mm256_castps128_ps256(record(3)), record(7), 1);
  const __m256 x01_y01 = _mm256_unpacklo_ps(records_04, records_15);
  const __m256 z01_w01 = _mm256_unpackhi_ps(records_04, records_15);
  const __m256 x23_y23 = _mm256_unpacklo_ps(records_26, records_37);
  const __m256 z23_w23 = _mm256_unpackhi_ps(records_26, records_37);
  x->value = _mm256_shuffle_ps(x01_y01, x23_y23, _MM_SHUFFLE(1, 0, 1, 0));
  y->value = _mm256_shuffle_ps(x01_y01, x23_y23, _MM_SHUFFLE(3, 2, 3, 2));
  z->value = _mm256_shuffle_ps(z01_w01, z23_w23, _MM_SHUFFLE(1, 0, 1, 0));
  w->value = _mm256_shuffle_ps(z01_w01, z23_w23, _MM_SHUFFLE(3, 2, 3, 2));
}
// XYZ of eight records stride_bytes apart (e.g. 16 B PointXYZIRC, 32 B PointXYZIRCAEDT).
static inline void LoadStridedPoint3Batch(const u8* records, uptr stride_bytes, lane_f32* x, lane_f32* y, lane_f32* z)
{
  lane_f32 unused_w;
  LoadStridedPoint4Batch(records, stride_bytes, x, y, z, &unused_w);
}
// Eight contiguous 16-byte XYZW records to SoA.
static inline void LoadPackedPoint4Batch(const f32* packed_points, lane_f32* x, lane_f32* y, lane_f32* z, lane_f32* w)
{
  LoadStridedPoint4Batch(reinterpret_cast<const u8*>(packed_points), 4U * sizeof(f32), x, y, z, w);
}

// Interleave four field lanes into eight contiguous 16-byte XYZW records (e.g. PointXYZIRC with
// the attribute word as W).
static inline void StorePackedPoint4Batch(f32* packed_points, lane_f32 point_x, lane_f32 point_y, lane_f32 point_z,
                                          lane_f32 point_w)
{
  const __m256 xy_low = _mm256_unpacklo_ps(point_x.value, point_y.value);   // x0 y0 x1 y1 | x4 y4 x5 y5
  const __m256 xy_high = _mm256_unpackhi_ps(point_x.value, point_y.value);  // x2 y2 x3 y3 | x6 y6 x7 y7
  const __m256 zw_low = _mm256_unpacklo_ps(point_z.value, point_w.value);
  const __m256 zw_high = _mm256_unpackhi_ps(point_z.value, point_w.value);
  const __m256 points_0_4 = _mm256_shuffle_ps(xy_low, zw_low, 0x44);
  const __m256 points_1_5 = _mm256_shuffle_ps(xy_low, zw_low, 0xEE);
  const __m256 points_2_6 = _mm256_shuffle_ps(xy_high, zw_high, 0x44);
  const __m256 points_3_7 = _mm256_shuffle_ps(xy_high, zw_high, 0xEE);
  _mm256_storeu_ps(packed_points + 0, _mm256_permute2f128_ps(points_0_4, points_1_5, 0x20));
  _mm256_storeu_ps(packed_points + 8, _mm256_permute2f128_ps(points_2_6, points_3_7, 0x20));
  _mm256_storeu_ps(packed_points + 16, _mm256_permute2f128_ps(points_0_4, points_1_5, 0x31));
  _mm256_storeu_ps(packed_points + 24, _mm256_permute2f128_ps(points_2_6, points_3_7, 0x31));
}

}  // namespace turbo_simd_avx2

#else
#define SIMD_BACKEND_SCALAR 1
inline namespace turbo_simd_scalar {
constexpr s32 LANES = 1;

struct lane_i32 { s32 value; };
struct lane_f32 { f32 value; };
struct mask { u32 bits; };

// ---- construction, loads and stores --------------------------------------------------------
static inline lane_i32 Set1I32(s32 value) { return {value}; }
static inline lane_i32 SetZeroI32() { return {0}; }
static inline lane_f32 Set1F32(f32 value) { return {value}; }
static inline lane_f32 SetZeroF32() { return {0.0f}; }
static inline lane_i32 LaneIndexI32() { return {0}; }
static inline lane_f32 LaneIndexF32() { return {0.0f}; }
static inline lane_f32 LoadUnalignedF32(const f32* values) { return {*values}; }
static inline lane_i32 LoadUnalignedI32(const s32* values) { return {*values}; }
static inline lane_i32 LoadUnalignedU32(const u32* values) { return {static_cast<s32>(*values)}; }
static inline void StoreUnalignedF32(f32* values, lane_f32 lanes) { *values = lanes.value; }
static inline void StoreUnalignedI32(s32* values, lane_i32 lanes) { *values = lanes.value; }
static inline void StoreAlignedI32(s32* values, lane_i32 lanes) { *values = lanes.value; }
static inline void StoreUnalignedU32(u32* values, lane_i32 lanes) { *values = static_cast<u32>(lanes.value); }
static inline lane_i32 LoadU16AsI32(const u16* values) { return {static_cast<s32>(*values)}; }
static inline void StoreI32AsU16(u16* values, lane_i32 lanes) { *values = static_cast<u16>(lanes.value); }
static inline mask ZeroU64(const u64* values) { return {(u32)-(u32)(*values == 0U)}; }
template <int SCALE = 4> static inline lane_f32 GatherF32(const f32* base, lane_i32 indices)
{
  static_assert(SCALE == 4, "scalar gather indexes f32 elements");
  return {base[indices.value]};
}
static inline lane_f32 GatherBytesF32(const u8* base, lane_i32 byte_offsets)
{
  f32 value;
  __builtin_memcpy(&value, base + byte_offsets.value, sizeof(value));
  return {value};
}
static inline lane_i32 GatherBytesI32(const u8* base, lane_i32 byte_offsets)
{
  s32 value;
  __builtin_memcpy(&value, base + byte_offsets.value, sizeof(value));
  return {value};
}

// ---- float arithmetic ----------------------------------------------------------------------
static inline lane_f32 Add(lane_f32 left, lane_f32 right) { return {left.value + right.value}; }
static inline lane_f32 Subtract(lane_f32 left, lane_f32 right) { return {left.value - right.value}; }
static inline lane_f32 Multiply(lane_f32 left, lane_f32 right) { return {left.value * right.value}; }
static inline lane_f32 Divide(lane_f32 left, lane_f32 right) { return {left.value / right.value}; }
static inline lane_f32 SquareRoot(lane_f32 value) { return {sqrtf(value.value)}; }
static inline lane_f32 Minimum(lane_f32 left, lane_f32 right) { return {left.value < right.value ? left.value : right.value}; }
static inline lane_f32 Maximum(lane_f32 left, lane_f32 right) { return {left.value > right.value ? left.value : right.value}; }
static inline lane_f32 Absolute(lane_f32 value) { return {fabsf(value.value)}; }
// Single rounding as in the AVX2 backend (fmaf), so both backends give identical results.
static inline lane_f32 MultiplyAdd(lane_f32 first, lane_f32 second, lane_f32 third)
{
  return {fmaf(first.value, second.value, third.value)};
}
static inline lane_f32 NegativeMultiplyAdd(lane_f32 first, lane_f32 second, lane_f32 third)
{
  return {fmaf(-first.value, second.value, third.value)};
}
static inline lane_i32 FloorToI32(lane_f32 value) { return {(s32)floorf(value.value)}; }
static inline lane_i32 RoundNearestI32(lane_f32 value) { return {static_cast<s32>(lrintf(value.value))}; }
static inline lane_f32 ConvertToF32(lane_i32 value) { return {static_cast<f32>(value.value)}; }
static inline lane_i32 BitCastToI32(lane_f32 value)
{
  s32 bits;
  __builtin_memcpy(&bits, &value.value, sizeof(bits));
  return {bits};
}
static inline lane_f32 BitCastToF32(lane_i32 value)
{
  f32 number;
  __builtin_memcpy(&number, &value.value, sizeof(number));
  return {number};
}

// ---- integer arithmetic --------------------------------------------------------------------
static inline lane_i32 Add(lane_i32 left, lane_i32 right)
{
  return {static_cast<s32>(static_cast<u32>(left.value) + static_cast<u32>(right.value))};
}
static inline lane_i32 Subtract(lane_i32 left, lane_i32 right)
{
  return {static_cast<s32>(static_cast<u32>(left.value) - static_cast<u32>(right.value))};
}
static inline lane_i32 Minimum(lane_i32 left, lane_i32 right) { return {left.value < right.value ? left.value : right.value}; }
static inline lane_i32 Maximum(lane_i32 left, lane_i32 right) { return {left.value > right.value ? left.value : right.value}; }
static inline lane_i32 BitAnd(lane_i32 left, lane_i32 right) { return {left.value & right.value}; }
static inline lane_i32 Multiply(lane_i32 left, lane_i32 right)
{
  return {static_cast<s32>(static_cast<u32>(left.value) * static_cast<u32>(right.value))};
}
static inline lane_i32 BitOr(lane_i32 left, lane_i32 right) { return {left.value | right.value}; }
static inline lane_i32 BitXor(lane_i32 left, lane_i32 right) { return {left.value ^ right.value}; }
template <int BITS> static inline lane_i32 ShiftLeft(lane_i32 value)
{
  return {static_cast<s32>(static_cast<u32>(value.value) << BITS)};
}
template <int BITS> static inline lane_i32 ShiftRightLogical(lane_i32 value)
{
  return {static_cast<s32>(static_cast<u32>(value.value) >> BITS)};
}
template <int BITS> static inline lane_i32 ShiftRightArithmetic(lane_i32 value) { return {value.value >> BITS}; }
static inline lane_i32 ShiftRightLogicalVariable(lane_i32 value, lane_i32 bits)
{
  return {static_cast<s32>(static_cast<u32>(value.value) >> static_cast<u32>(bits.value))};
}
static inline lane_i32 InclusivePrefixSum(lane_i32 value) { return value; }
static inline s32 LastLane(lane_i32 value) { return value.value; }

// ---- comparisons and masks -----------------------------------------------------------------
static inline mask Equal(lane_f32 left, lane_f32 right) { return {(u32)-(u32)(left.value == right.value)}; }
static inline mask LessThan(lane_f32 left, lane_f32 right) { return {(u32)-(u32)(left.value < right.value)}; }
static inline mask LessEqual(lane_f32 left, lane_f32 right) { return {(u32)-(u32)(left.value <= right.value)}; }
static inline mask NotLessThan(lane_f32 left, lane_f32 right) { return {(u32)-(u32)!(left.value < right.value)}; }
static inline mask Equal(lane_i32 left, lane_i32 right) { return {(u32)-(u32)(left.value == right.value)}; }
static inline mask LessThan(lane_i32 left, lane_i32 right) { return {(u32)-(u32)(left.value < right.value)}; }
static inline mask GreaterThan(lane_i32 left, lane_i32 right) { return {(u32)-(u32)(left.value > right.value)}; }
static inline mask NoLanes() { return {0U}; }
static inline mask AllLanes() { return {~0U}; }
static inline mask And(mask left, mask right) { return {left.bits & right.bits}; }
static inline mask Or(mask left, mask right) { return {left.bits | right.bits}; }
static inline mask Not(mask value) { return {~value.bits}; }
static inline mask AndNot(mask clear, mask keep) { return {~clear.bits & keep.bits}; }
static inline lane_f32 AndNot(lane_f32 clear, lane_f32 keep)
{
  u32 clear_bits;
  u32 keep_bits;
  __builtin_memcpy(&clear_bits, &clear.value, sizeof(clear_bits));
  __builtin_memcpy(&keep_bits, &keep.value, sizeof(keep_bits));
  const u32 result_bits = ~clear_bits & keep_bits;
  f32 result;
  __builtin_memcpy(&result, &result_bits, sizeof(result));
  return {result};
}
static inline lane_f32 MaskApply(mask selection, lane_f32 value) { return {selection.bits != 0U ? value.value : 0.0f}; }
static inline u32 MaskBits(mask value) { return value.bits & 1U; }
static inline bool Any(mask value) { return value.bits != 0U; }
static inline lane_f32 Select(mask selection, lane_f32 when_true, lane_f32 when_false)
{
  return {selection.bits != 0U ? when_true.value : when_false.value};
}
static inline lane_i32 Select(mask selection, lane_i32 when_true, lane_i32 when_false)
{
  return {selection.bits != 0U ? when_true.value : when_false.value};
}

// ---- lane movement and reductions ----------------------------------------------------------
static inline lane_f32 PermuteF32(lane_f32 lanes, lane_i32 order)
{
  (void)order;
  return lanes;
}
static inline lane_i32 PermuteI32(lane_i32 lanes, lane_i32 order)
{
  (void)order;
  return lanes;
}
static inline f32 HorizontalSumF32(lane_f32 lanes) { return lanes.value; }
static inline f32 HorizontalMinimumF32(lane_f32 lanes) { return lanes.value; }
static inline f32 HorizontalMaximumF32(lane_f32 lanes) { return lanes.value; }
static inline void HorizontalSum4F32(lane_f32 first, lane_f32 second, lane_f32 third, lane_f32 fourth, f32* sums)
{
  sums[0] = first.value;
  sums[1] = second.value;
  sums[2] = third.value;
  sums[3] = fourth.value;
}

// ---- partial loads and stores --------------------------------------------------------------
static inline lane_f32 LoadPartialF32(const f32* values, s32 count, f32 fill) { return {count >= 1 ? *values : fill}; }
static inline void StorePartialF32(f32* values, lane_f32 lanes, s32 count)
{
  if (count >= 1) *values = lanes.value;
}

// ---- narrow stores and conversions -----------------------------------------------------------
static inline void StoreMaskBytes(u8* target, u32 mask_bits)
{
  Assert(mask_bits < (1U << LANES));
  *target = static_cast<u8>(mask_bits & 1U);
}
static inline void StoreI32AsU8(u8* target, lane_i32 lanes) { *target = static_cast<u8>(lanes.value); }
static inline void StoreU32PairsAsU64(u64* target, lane_i32 low_words, lane_i32 high_words)
{
  *target = static_cast<u64>(static_cast<u32>(low_words.value)) | (static_cast<u64>(static_cast<u32>(high_words.value)) << 32U);
}
static inline void StoreF16Batch(u16* target, lane_f32 lanes) { *target = F32ToF16Bits(lanes.value); }
static inline lane_f32 LoadF16Batch(const u16* source) { return {F16BitsToF32(*source)}; }
static inline lane_i32 FloorOffsetDivideF64ToI32(lane_f32 value, f64 origin, f64 divisor)
{
  return {static_cast<s32>(floor((static_cast<f64>(value.value) - origin) / divisor))};
}

// ---- packed XYZ records ----------------------------------------------------------------------
static inline void LoadPackedPoint3Batch(const f32* packed_points, lane_f32* x, lane_f32* y, lane_f32* z)
{
  *x = {packed_points[0]};
  *y = {packed_points[1]};
  *z = {packed_points[2]};
}
static inline void StorePackedPoint3Batch(f32* packed_points, lane_f32 point_x, lane_f32 point_y, lane_f32 point_z)
{
  packed_points[0] = point_x.value;
  packed_points[1] = point_y.value;
  packed_points[2] = point_z.value;
}
static inline void StorePackedPoint4Batch(f32* packed_points, lane_f32 point_x, lane_f32 point_y, lane_f32 point_z,
                                          lane_f32 point_w)
{
  packed_points[0] = point_x.value;
  packed_points[1] = point_y.value;
  packed_points[2] = point_z.value;
  packed_points[3] = point_w.value;
}
static inline void LoadStridedPoint4Batch(const u8* records, uptr stride_bytes, lane_f32* x, lane_f32* y, lane_f32* z, lane_f32* w)
{
  Assert(stride_bytes >= 4U * sizeof(f32));
  (void)stride_bytes;
  __builtin_memcpy(&x->value, records + 0U * sizeof(f32), sizeof(f32));
  __builtin_memcpy(&y->value, records + 1U * sizeof(f32), sizeof(f32));
  __builtin_memcpy(&z->value, records + 2U * sizeof(f32), sizeof(f32));
  __builtin_memcpy(&w->value, records + 3U * sizeof(f32), sizeof(f32));
}
static inline void LoadStridedPoint3Batch(const u8* records, uptr stride_bytes, lane_f32* x, lane_f32* y, lane_f32* z)
{
  Assert(stride_bytes >= 3U * sizeof(f32));
  (void)stride_bytes;
  __builtin_memcpy(&x->value, records + 0U * sizeof(f32), sizeof(f32));
  __builtin_memcpy(&y->value, records + 1U * sizeof(f32), sizeof(f32));
  __builtin_memcpy(&z->value, records + 2U * sizeof(f32), sizeof(f32));
}
static inline void LoadPackedPoint4Batch(const f32* packed_points, lane_f32* x, lane_f32* y, lane_f32* z, lane_f32* w)
{
  *x = {packed_points[0]};
  *y = {packed_points[1]};
  *z = {packed_points[2]};
  *w = {packed_points[3]};
}
}  // namespace turbo_simd_scalar
#endif

// ---- backend-independent helpers -------------------------------------------------------------
// Prefetch the cache line of address into all cache levels for reading.
static inline void PrefetchRead(const void* address) { __builtin_prefetch(address, 0, 3); }
// Prefetch the cache line of address into all cache levels for writing.
static inline void PrefetchWrite(const void* address) { __builtin_prefetch(address, 1, 3); }

// Bit i set iff byte i of the eight bytes at bytes is nonzero.
static inline u32 NonZeroByteMask8(const u8* bytes)
{
  constexpr u64 LOW_SEVEN_BITS = 0x7F7F7F7F7F7F7F7FULL;
  constexpr u64 HIGH_BITS = 0x8080808080808080ULL;
  u64 word;
  __builtin_memcpy(&word, bytes, sizeof(word));
  // high bit of each byte set iff the byte is nonzero
  const u64 nonzero = (word | ((word & LOW_SEVEN_BITS) + LOW_SEVEN_BITS)) & HIGH_BITS;
#if defined(__BMI2__)
  return static_cast<u32>(_pext_u64(nonzero, HIGH_BITS));
#else
  // byte i's bit lands at 56 + i; all other partial products stay carry-free below bit 56 or above 63
  return static_cast<u32>(((nonzero >> 7U) * 0x0102040810204080ULL) >> 56U);
#endif
}

// Low bits of source scattered to the set bits of selector, lowest first (BMI2 PDEP).
static inline u64 DepositBitsU64(u64 source, u64 selector)
{
#if defined(__BMI2__)
  return _pdep_u64(source, selector);
#else
  u64 result = 0U;
  for (u32 bit_count = 0U; bit_count < 64U && selector != 0U; ++bit_count) {
    const u64 lowest_bit = selector & (~selector + 1U);
    result |= (source & 1U) != 0U ? lowest_bit : 0U;
    source >>= 1U;
    selector &= selector - 1U;
  }
  return result;
#endif
}

// Finite lanes; NaN and both infinities are rejected.
static inline mask IsFinite(lane_f32 value)
{
  return LessEqual(Absolute(value), Set1F32(std::numeric_limits<f32>::max()));
}
// Lanes in [0, count) of a batch; count may exceed LANES.
static inline mask LanesBelow(s32 count) { return LessThan(LaneIndexI32(), Set1I32(count)); }

// Build stable lane permutations for each eight-bit selection mask at compile time.
constexpr std::array<s32, 256U * 8U> MakeCompressionIndices()
{
  std::array<s32, 256U * 8U> indices{};
  for (u32 selection = 0U; selection < 256U; ++selection) {
    u32 target_lane = 0U;
    for (u32 source_lane = 0U; source_lane < 8U; ++source_lane) {
      if ((selection & (1U << source_lane)) != 0U) {
        indices[selection * 8U + target_lane++] = static_cast<s32>(source_lane);
      }
    }
  }
  return indices;
}

inline constexpr auto COMPRESSION_INDICES = MakeCompressionIndices();

// Reuse one stable compaction permutation across all fields of a SIMD batch; pair with
// PermuteF32 before a full-width store into a buffer with LANES - 1 padding elements.
static inline lane_i32 CompressionOrder(u32 selected_lanes)
{
  Assert(selected_lanes < (1U << LANES));
  return LoadUnalignedI32(COMPRESSION_INDICES.data() + selected_lanes * 8U);
}

static inline lane_f32 SimdAtan2(lane_f32 y, lane_f32 x)
{
  const lane_f32 ZERO = SetZeroF32();
  const lane_f32 ONE = Set1F32(1.0f);
  const lane_f32 PI_OVER_FOUR = Set1F32(0.78539816339744830962f);
  const lane_f32 PI_OVER_TWO = Set1F32(1.57079632679489661923f);
  const lane_f32 PI = Set1F32(3.14159265358979323846f);
  const lane_f32 TWO_PI = Set1F32(6.28318530717958647692f);
  const lane_f32 MINIMUM_DIVISOR = Set1F32(1.17549435e-38f);
  const lane_f32 absolute_y = Absolute(y);
  const lane_f32 absolute_x = Absolute(x);
  const lane_f32 ratio = Divide(Minimum(absolute_y, absolute_x), Maximum(Maximum(absolute_y, absolute_x), MINIMUM_DIVISOR));
  const lane_f32 approximation = Multiply(ratio, Subtract(PI_OVER_FOUR,
      Multiply(Subtract(ratio, ONE), MultiplyAdd(Set1F32(0.0663f), ratio, Set1F32(0.2447f)))));
  const lane_f32 first_quadrant = Select(LessEqual(absolute_y, absolute_x), approximation, Subtract(PI_OVER_TWO, approximation));
  const lane_f32 upper_half = Select(LessThan(x, ZERO), Subtract(PI, first_quadrant), first_quadrant);
  const lane_f32 lower_half = Select(LessThan(x, ZERO), Add(PI, first_quadrant), Subtract(TWO_PI, first_quadrant));
  return Select(LessThan(y, ZERO), lower_half, upper_half);
}

// atan(r) = r P(r^2) on [0, 1], P of degree 7 (minimax of the absolute error, 3.7e-8 rad; 1.4e-7 rad in f32).
constexpr f32 ATAN_EXACT_COEFFICIENTS[8] = {9.999993443e-01f, -3.332985938e-01f, 1.994656622e-01f, -1.390862912e-01f,
                                            9.642197192e-02f, -5.591231957e-02f, 2.186295390e-02f, -4.054565914e-03f};

// atan2(y, x) in [-pi, pi] as std::atan2 (signed zeros, axes, (0, 0), infinities, NaN): max |error| < 1e-6 rad.
static inline lane_f32 SimdAtan2Exact(lane_f32 y, lane_f32 x)
{
  const lane_f32 zero = SetZeroF32();
  const lane_f32 absolute_y = Absolute(y);
  const lane_f32 absolute_x = Absolute(x);
  const lane_f32 numerator = Minimum(absolute_y, absolute_x);
  const lane_f32 denominator = Maximum(absolute_y, absolute_x);
  // equal magnitudes (also both infinite) give 1, a zero denominator 0
  lane_f32 ratio = Select(Equal(numerator, denominator), Set1F32(1.0f), Divide(numerator, denominator));
  ratio = Select(Equal(denominator, zero), zero, ratio);
  const lane_f32 ratio_squared = Multiply(ratio, ratio);
  lane_f32 polynomial = Set1F32(ATAN_EXACT_COEFFICIENTS[7]);
  for (s32 coefficient_index = 6; coefficient_index >= 0; --coefficient_index) {
    polynomial = MultiplyAdd(polynomial, ratio_squared, Set1F32(ATAN_EXACT_COEFFICIENTS[coefficient_index]));
  }
  const lane_f32 octant = Multiply(ratio, polynomial);
  const lane_f32 quadrant = Select(LessThan(absolute_x, absolute_y), Subtract(Set1F32(1.57079632679489661923f), octant), octant);
  const lane_i32 sign_bit = Set1I32(S32Min);
  // x with its sign bit set (also -0) mirrors into the left half-plane
  const mask x_negative = Equal(BitAnd(BitCastToI32(x), sign_bit), sign_bit);
  const lane_f32 half_plane = Select(x_negative, Subtract(Set1F32(3.14159265358979323846f), quadrant), quadrant);
  const lane_f32 signed_angle = BitCastToF32(BitOr(BitCastToI32(half_plane), BitAnd(BitCastToI32(y), sign_bit)));
  const mask is_nan = Not(And(Equal(x, x), Equal(y, y)));
  return Select(is_nan, Add(x, y), signed_angle);
}

static inline lane_f32 SimdExp2(lane_f32 x)
{
  const lane_f32 clamped = Minimum(Maximum(x, Set1F32(-126.0f)), Set1F32(127.0f));
  const lane_i32 whole = FloorToI32(Add(clamped, Set1F32(0.5f)));
  const lane_f32 fraction = Subtract(clamped, ConvertToF32(whole));
  lane_f32 power = Set1F32(1.54653125e-4f);
  power = MultiplyAdd(power, fraction, Set1F32(1.33952798e-3f));
  power = MultiplyAdd(power, fraction, Set1F32(9.61803995e-3f));
  power = MultiplyAdd(power, fraction, Set1F32(5.55034068e-2f));
  power = MultiplyAdd(power, fraction, Set1F32(2.40226511e-1f));
  power = MultiplyAdd(power, fraction, Set1F32(6.93147200e-1f));
  power = MultiplyAdd(power, fraction, Set1F32(1.0f));
  const lane_f32 scale = BitCastToF32(ShiftLeft<23>(Add(whole, Set1I32(127))));
  return Multiply(power, scale);
}

static inline lane_f32 SimdExp(lane_f32 x) { return SimdExp2(Multiply(x, Set1F32(1.44269504088896340736f))); }
