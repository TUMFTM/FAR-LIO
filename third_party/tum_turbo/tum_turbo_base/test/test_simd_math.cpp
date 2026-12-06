// Copyright 2026 Technical University of Munich.
// SPDX-License-Identifier: Apache-2.0
#include "tum_turbo_base/morton.hpp"
#include "tum_turbo_base/simd.hpp"

#include <gtest/gtest.h>

#include <sys/mman.h>
#include <unistd.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

namespace
{

std::vector<f32> Apply(lane_f32 (*function)(lane_f32), const std::vector<f32> & input)
{
  std::vector<f32> output(input.size() + LANES);
  std::vector<f32> padded(input);
  padded.resize(input.size() + LANES, 0.0f);
  for (uptr index = 0; index < input.size(); index += LANES) {
    StoreUnalignedF32(output.data() + index, function(LoadUnalignedF32(padded.data() + index)));
  }
  output.resize(input.size());
  return output;
}

TEST(SimdMath, Exp2MatchesWithinRelativeTolerance)
{
  std::vector<f32> input;
  for (f32 value = -30.0f; value <= 30.0f; value += 0.0137f) input.push_back(value);
  const std::vector<f32> output = Apply(SimdExp2, input);
  for (uptr index = 0; index < input.size(); ++index) {
    const f32 expected = std::exp2(input[index]);
    EXPECT_NEAR(output[index], expected, 2e-6f * expected) << input[index];
  }
}

TEST(SimdMath, ExpMatchesWithinRelativeTolerance)
{
  std::vector<f32> input;
  for (f32 value = -20.0f; value <= 5.0f; value += 0.0071f) input.push_back(value);
  const std::vector<f32> output = Apply(SimdExp, input);
  for (uptr index = 0; index < input.size(); ++index) {
    const f32 expected = std::exp(input[index]);
    EXPECT_NEAR(output[index], expected, 5e-6f * expected) << input[index];
  }
}

TEST(SimdMath, Exp2ClampsOutOfRangeArguments)
{
  const std::vector<f32> output = Apply(SimdExp2, {-500.0f, 500.0f});
  EXPECT_NEAR(output[0], std::exp2(-126.0f), 1e-44f);
  EXPECT_NEAR(output[1], std::exp2(127.0f), 1e32f);
}

u32 Bits(f32 value)
{
  u32 bits;
  std::memcpy(&bits, &value, sizeof(bits));
  return bits;
}

f32 FromBits(u32 bits)
{
  f32 value;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

std::vector<f32> Atan2Lanes(const std::vector<f32> & y, const std::vector<f32> & x)
{
  std::vector<f32> padded_y(y);
  std::vector<f32> padded_x(x);
  padded_y.resize(y.size() + LANES, 0.0f);
  padded_x.resize(x.size() + LANES, 1.0f);
  std::vector<f32> output(y.size() + LANES);
  for (uptr index = 0; index < y.size(); index += LANES) {
    StoreUnalignedF32(output.data() + index, SimdAtan2Exact(LoadUnalignedF32(padded_y.data() + index), LoadUnalignedF32(padded_x.data() + index)));
  }
  output.resize(y.size());
  return output;
}

TEST(SimdMath, Atan2ExactWithinMicroRadian)
{
  std::vector<f32> y;
  std::vector<f32> x;
  // every direction on circles of very different radii
  for (const f32 radius : {1e-30f, 1e-3f, 1.0f, 37.5f, 1e6f, 1e30f}) {
    for (u32 step = 0; step < 20000U; ++step) {
      const f64 angle = -3.14159265358979323846 + 6.28318530717958647692 * step / 20000.0;
      y.push_back(static_cast<f32>(radius * std::sin(angle)));
      x.push_back(static_cast<f32>(radius * std::cos(angle)));
    }
  }
  const f32 maximum = std::numeric_limits<f32>::max();
  const f32 denormal = std::numeric_limits<f32>::denorm_min();
  const f32 infinity = std::numeric_limits<f32>::infinity();
  // axes, signed zeros, (0, 0), extremes, infinities
  const f32 special[][2] = {{0.0f, 1.0f}, {0.0f, -1.0f}, {-0.0f, 1.0f}, {-0.0f, -1.0f}, {1.0f, 0.0f}, {-1.0f, 0.0f}, {1.0f, -0.0f},
                            {0.0f, 0.0f}, {-0.0f, 0.0f}, {0.0f, -0.0f}, {-0.0f, -0.0f}, {maximum, maximum}, {-maximum, maximum},
                            {maximum, 1.0f}, {1.0f, -maximum}, {denormal, denormal}, {denormal, 2.0f * denormal}, {-denormal, -3.0f * denormal},
                            {infinity, 1.0f}, {1.0f, -infinity}, {-infinity, infinity}, {infinity, -infinity}, {3.0f, 3.0f},
                            {-2.0f, 2.0f}, {1e-38f, -1e-38f}};
  for (const auto & pair : special) {
    y.push_back(pair[0]);
    x.push_back(pair[1]);
  }
  const std::vector<f32> output = Atan2Lanes(y, x);
  f64 error_max = 0.0;
  for (uptr index = 0; index < y.size(); ++index) {
    const f64 expected = std::atan2(static_cast<f64>(y[index]), static_cast<f64>(x[index]));
    const f64 error = std::fabs(output[index] - expected);
    error_max = std::max(error_max, error);
    ASSERT_LT(error, 1e-6) << "y " << y[index] << " x " << x[index] << " got " << output[index];
    ASSERT_EQ(std::signbit(output[index]), std::signbit(expected)) << "y " << y[index] << " x " << x[index];
  }
  const std::vector<f32> nan_output = Atan2Lanes({std::numeric_limits<f32>::quiet_NaN(), 1.0f}, {1.0f, std::numeric_limits<f32>::quiet_NaN()});
  EXPECT_TRUE(std::isnan(nan_output[0]));
  EXPECT_TRUE(std::isnan(nan_output[1]));
  RecordProperty("atan2_exact_max_error_rad", std::to_string(error_max));
}

TEST(SimdMath, PackedAndStridedPointBatchesRoundTrip)
{
  constexpr u32 POINTS = 64U;
  std::mt19937 random(3U);
  std::uniform_real_distribution<f32> coordinate(-100.0f, 100.0f);
  std::vector<f32> packed(3U * POINTS);
  for (f32 & value : packed) value = coordinate(random);
  packed[4] = -0.0f;
  packed[7] = std::numeric_limits<f32>::quiet_NaN();
  // 16-byte and 32-byte records with the same XYZ and a marker word after it
  std::vector<f32> records_16(4U * POINTS);
  std::vector<f32> records_32(8U * POINTS);
  for (u32 point = 0; point < POINTS; ++point) {
    for (u32 axis = 0; axis < 3U; ++axis) {
      records_16[4U * point + axis] = packed[3U * point + axis];
      records_32[8U * point + axis] = packed[3U * point + axis];
    }
    records_16[4U * point + 3U] = static_cast<f32>(point);
    records_32[8U * point + 3U] = -static_cast<f32>(point);
  }
  std::vector<f32> stored(3U * POINTS, 9.0f);
  for (u32 point = 0; point < POINTS; point += LANES) {
    lane_f32 x;
    lane_f32 y;
    lane_f32 z;
    lane_f32 w;
    LoadPackedPoint3Batch(packed.data() + 3U * point, &x, &y, &z);
    StorePackedPoint3Batch(stored.data() + 3U * point, x, y, z);
    f32 lanes[3][LANES];
    StoreUnalignedF32(lanes[0], x);
    StoreUnalignedF32(lanes[1], y);
    StoreUnalignedF32(lanes[2], z);
    for (const uptr stride : {uptr{16}, uptr{32}}) {
      const f32 * base = stride == 16U ? records_16.data() + 4U * point : records_32.data() + 8U * point;
      LoadStridedPoint3Batch(reinterpret_cast<const u8 *>(base), stride, &x, &y, &z);
      f32 strided[3][LANES];
      StoreUnalignedF32(strided[0], x);
      StoreUnalignedF32(strided[1], y);
      StoreUnalignedF32(strided[2], z);
      ASSERT_EQ(std::memcmp(strided, lanes, sizeof(lanes)), 0) << "stride " << stride << " point " << point;
    }
    LoadPackedPoint4Batch(records_16.data() + 4U * point, &x, &y, &z, &w);
    f32 fourth[LANES];
    StoreUnalignedF32(fourth, w);
    for (s32 lane = 0; lane < LANES; ++lane) ASSERT_EQ(fourth[lane], static_cast<f32>(point + static_cast<u32>(lane)));
    for (s32 lane = 0; lane < LANES; ++lane) {
      for (u32 axis = 0; axis < 3U; ++axis) ASSERT_EQ(Bits(lanes[axis][lane]), Bits(packed[3U * (point + static_cast<u32>(lane)) + axis]));
    }
  }
  ASSERT_EQ(std::memcmp(stored.data(), packed.data(), packed.size() * sizeof(f32)), 0);
}

TEST(SimdMath, PartialLoadsAndStoresStayInBounds)
{
  // the values end exactly at a protected page: any read or write past them faults
  const long page_bytes = sysconf(_SC_PAGESIZE);
  ASSERT_GT(page_bytes, 0L);
  u8 * pages = static_cast<u8 *>(mmap(nullptr, 2U * static_cast<uptr>(page_bytes), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
  ASSERT_NE(pages, MAP_FAILED);
  ASSERT_EQ(mprotect(pages + page_bytes, static_cast<uptr>(page_bytes), PROT_NONE), 0);
  f32 * page_end = reinterpret_cast<f32 *>(pages + page_bytes);
  for (s32 count = 0; count <= LANES; ++count) {
    f32 * values = page_end - count;
    for (s32 index = 0; index < count; ++index) values[index] = static_cast<f32>(index + 1);
    f32 lanes[LANES];
    StoreUnalignedF32(lanes, LoadPartialF32(values, count, -7.0f));
    for (s32 lane = 0; lane < LANES; ++lane) ASSERT_EQ(lanes[lane], lane < count ? static_cast<f32>(lane + 1) : -7.0f) << "count " << count;
    StorePartialF32(values, Set1F32(42.0f), count);
    for (s32 index = 0; index < count; ++index) ASSERT_EQ(values[index], 42.0f);
  }
  // a store of fewer lanes leaves the values after them
  f32 * values = page_end - LANES;
  for (s32 index = 0; index < LANES; ++index) values[index] = 1.0f;
  StorePartialF32(values, Set1F32(2.0f), LANES > 1 ? 3 : 1);
  for (s32 index = 0; index < LANES; ++index) ASSERT_EQ(values[index], index < (LANES > 1 ? 3 : 1) ? 2.0f : 1.0f);
  munmap(pages, 2U * static_cast<uptr>(page_bytes));
}

TEST(SimdMath, MaskBytesAndNarrowStores)
{
  for (u32 bits = 0; bits < (1U << LANES); ++bits) {
    u8 bytes[LANES + 1];
    bytes[LANES] = 0xAB;
    StoreMaskBytes(bytes, bits);
    for (s32 lane = 0; lane < LANES; ++lane) ASSERT_EQ(bytes[lane], (bits >> lane) & 1U) << "bits " << bits;
    ASSERT_EQ(bytes[LANES], 0xAB);
  }
  s32 labels[LANES];
  for (s32 lane = 0; lane < LANES; ++lane) labels[lane] = lane * 36 + 3;
  u8 narrowed[LANES + 1];
  narrowed[LANES] = 0xCD;
  StoreI32AsU8(narrowed, LoadUnalignedI32(labels));
  for (s32 lane = 0; lane < LANES; ++lane) ASSERT_EQ(narrowed[lane], static_cast<u8>(labels[lane]));
  ASSERT_EQ(narrowed[LANES], 0xCD);
  s32 low[LANES];
  s32 high[LANES];
  for (s32 lane = 0; lane < LANES; ++lane) {
    low[lane] = -lane - 1;
    high[lane] = lane * 1000 + 7;
  }
  u64 pairs[LANES];
  StoreU32PairsAsU64(pairs, LoadUnalignedI32(low), LoadUnalignedI32(high));
  for (s32 lane = 0; lane < LANES; ++lane) {
    ASSERT_EQ(pairs[lane], static_cast<u64>(static_cast<u32>(low[lane])) | (static_cast<u64>(static_cast<u32>(high[lane])) << 32U));
  }
  const mask clear = LessThan(LaneIndexI32(), Set1I32(3));
  const mask keep = LessThan(LaneIndexI32(), Set1I32(6));
  EXPECT_EQ(MaskBits(AndNot(clear, keep)), MaskBits(And(Not(clear), keep)));
}

TEST(SimdMath, HorizontalSum4MatchesHorizontalSum)
{
  std::mt19937 random(8U);
  std::uniform_real_distribution<f32> value(-1e4f, 1e4f);
  for (u32 trial = 0; trial < 1000U; ++trial) {
    f32 inputs[4][LANES];
    for (auto & row : inputs) {
      for (f32 & entry : row) entry = value(random);
    }
    const lane_f32 first = LoadUnalignedF32(inputs[0]);
    const lane_f32 second = LoadUnalignedF32(inputs[1]);
    const lane_f32 third = LoadUnalignedF32(inputs[2]);
    const lane_f32 fourth = LoadUnalignedF32(inputs[3]);
    f32 sums[4];
    HorizontalSum4F32(first, second, third, fourth, sums);
    ASSERT_EQ(Bits(sums[0]), Bits(HorizontalSumF32(first)));
    ASSERT_EQ(Bits(sums[1]), Bits(HorizontalSumF32(second)));
    ASSERT_EQ(Bits(sums[2]), Bits(HorizontalSumF32(third)));
    ASSERT_EQ(Bits(sums[3]), Bits(HorizontalSumF32(fourth)));
  }
}

TEST(SimdMath, F16ConversionExact)
{
  // every half: to f32 and back is the identity (NaN payloads quieted)
  for (u32 half = 0; half <= 0xFFFFU; ++half) {
    const f32 widened = F16BitsToF32(static_cast<u16>(half));
    const bool is_nan = (half & 0x7C00U) == 0x7C00U && (half & 0x3FFU) != 0U;
    ASSERT_EQ(F32ToF16Bits(widened), is_nan ? (half | 0x200U) : half) << "half " << half;
  }
  // f32 rounding: ties to even, overflow, subnormals, against the batch kernels on both backends
  std::vector<f32> inputs = {65504.0f, 65519.99f, 65520.0f, 1e9f, -1e9f, 5.960464477539063e-8f, 2.98023223876953125e-8f, 2.9802326e-8f,
                             6.103515625e-5f, 6.1035156e-5f, 1.0009765625f, 1.00048828125f, 1.00146484375f, -0.0f, 0.0f,
                             std::numeric_limits<f32>::infinity(), -std::numeric_limits<f32>::infinity(), std::numeric_limits<f32>::quiet_NaN(),
                             FromBits(0x7F800001U), std::numeric_limits<f32>::denorm_min()};
  for (u32 bits = 0; bits < 0xFFFF0000U; bits += 0x1357U) inputs.push_back(FromBits(bits));
  while (inputs.size() % static_cast<uptr>(LANES) != 0U) inputs.push_back(1.0f);
  for (uptr index = 0; index < inputs.size(); index += LANES) {
    u16 halves[LANES];
    StoreF16Batch(halves, LoadUnalignedF32(inputs.data() + index));
    f32 widened[LANES];
    StoreUnalignedF32(widened, LoadF16Batch(halves));
    for (s32 lane = 0; lane < LANES; ++lane) {
      ASSERT_EQ(halves[lane], F32ToF16Bits(inputs[index + lane])) << "input bits " << Bits(inputs[index + lane]);
      ASSERT_EQ(Bits(widened[lane]), Bits(F16BitsToF32(halves[lane])));
    }
  }
  EXPECT_EQ(F32ToF16Bits(1.0f), 0x3C00U);
  EXPECT_EQ(F32ToF16Bits(65520.0f), 0x7C00U);
  EXPECT_EQ(F32ToF16Bits(65519.99f), 0x7BFFU);
  EXPECT_EQ(F32ToF16Bits(2.98023223876953125e-8f), 0x0000U);  // 2^-25: tie to even zero
  EXPECT_EQ(F32ToF16Bits(2.9802326e-8f), 0x0001U);
  EXPECT_EQ(F32ToF16Bits(1.00048828125f), 0x3C00U);            // tie to even below
  EXPECT_EQ(F32ToF16Bits(1.00146484375f), 0x3C02U);            // tie to even above
}

TEST(SimdMath, PrefixSumAndZeroWords)
{
  s32 values[LANES];
  for (s32 lane = 0; lane < LANES; ++lane) values[lane] = lane * lane - 3;
  s32 sums[LANES];
  StoreUnalignedI32(sums, InclusivePrefixSum(LoadUnalignedI32(values)));
  s32 running = 0;
  for (s32 lane = 0; lane < LANES; ++lane) {
    running += values[lane];
    ASSERT_EQ(sums[lane], running);
  }
  for (u32 pattern = 0; pattern < (1U << LANES); ++pattern) {
    u64 words[LANES];
    for (s32 lane = 0; lane < LANES; ++lane) words[lane] = (pattern >> lane) & 1U ? 0U : (1ULL << (lane * 7 + 3));
    ASSERT_EQ(MaskBits(ZeroU64(words)), pattern);
  }
}

TEST(SimdMath, RoundNearestMatchesLrintf)
{
  std::vector<f32> values = {0.0f, -0.0f, 0.5f, 1.5f, 2.5f, -0.5f, -1.5f, -2.5f, 0.49999997f, -0.49999997f,
                             8388607.5f, -8388608.5f, 2147483520.0f, -2147483648.0f, 1e-30f, -1e-30f};
  std::mt19937 generator(7U);
  std::uniform_real_distribution<f32> distribution(-1.0e6f, 1.0e6f);
  for (u32 sample = 0; sample < 4096U; ++sample) values.push_back(distribution(generator));
  while (values.size() % LANES != 0U) values.push_back(0.25f);
  for (uptr index = 0; index < values.size(); index += LANES) {
    alignas(32) s32 rounded[LANES];
    StoreAlignedI32(rounded, RoundNearestI32(LoadUnalignedF32(values.data() + index)));
    for (s32 lane = 0; lane < LANES; ++lane) {
      ASSERT_EQ(rounded[lane], static_cast<s32>(lrintf(values[index + lane]))) << values[index + lane];
    }
  }
}

TEST(SimdMath, IntegerShiftsBitsAndCompare)
{
  std::mt19937 generator(11U);
  std::uniform_int_distribution<s32> distribution(S32Min, S32Max);
  for (u32 sample = 0; sample < 1024U; ++sample) {
    s32 left[LANES];
    s32 right[LANES];
    for (s32 lane = 0; lane < LANES; ++lane) {
      left[lane] = distribution(generator);
      right[lane] = (lane & 1) != 0 ? left[lane] : distribution(generator);
    }
    const lane_i32 left_lanes = LoadUnalignedI32(left);
    const lane_i32 right_lanes = LoadUnalignedI32(right);
    s32 shifted_right[LANES];
    s32 shifted_left[LANES];
    s32 conjunction[LANES];
    s32 disjunction[LANES];
    StoreUnalignedI32(shifted_right, ShiftRightArithmetic<2>(left_lanes));
    StoreUnalignedI32(shifted_left, ShiftLeft<4>(left_lanes));
    StoreUnalignedI32(conjunction, BitAnd(left_lanes, right_lanes));
    StoreUnalignedI32(disjunction, BitOr(left_lanes, right_lanes));
    const u32 greater_bits = MaskBits(GreaterThan(left_lanes, right_lanes));
    for (s32 lane = 0; lane < LANES; ++lane) {
      ASSERT_EQ(shifted_right[lane], left[lane] >> 2);
      ASSERT_EQ(shifted_left[lane], static_cast<s32>(static_cast<u32>(left[lane]) << 4U));
      ASSERT_EQ(conjunction[lane], left[lane] & right[lane]);
      ASSERT_EQ(disjunction[lane], left[lane] | right[lane]);
      ASSERT_EQ((greater_bits >> lane) & 1U, left[lane] > right[lane] ? 1U : 0U);
    }
  }
}

TEST(SimdMath, MaskApplyZeroesInactiveLanes)
{
  f32 values[LANES];
  for (s32 lane = 0; lane < LANES; ++lane) values[lane] = (lane % 3 == 0) ? NAN : -1.25f * static_cast<f32>(lane + 1);
  for (u32 bits = 0; bits < (1U << LANES); ++bits) {
    s32 selected[LANES];
    for (s32 lane = 0; lane < LANES; ++lane) selected[lane] = static_cast<s32>((bits >> lane) & 1U);
    const mask active = Equal(LoadUnalignedI32(selected), Set1I32(1));
    f32 applied[LANES];
    StoreUnalignedF32(applied, MaskApply(active, LoadUnalignedF32(values)));
    for (s32 lane = 0; lane < LANES; ++lane) {
      u32 expected_bits = 0U;
      if (selected[lane] != 0) std::memcpy(&expected_bits, &values[lane], sizeof(expected_bits));
      u32 applied_bits;
      std::memcpy(&applied_bits, &applied[lane], sizeof(applied_bits));
      ASSERT_EQ(applied_bits, expected_bits) << "bits " << bits << " lane " << lane;
    }
  }
}

TEST(SimdMath, NonZeroByteMask8AllPatterns)
{
  constexpr u8 NONZERO_VALUES[4] = {0x01U, 0x7FU, 0x80U, 0xFFU};
  for (u32 pattern = 0; pattern < 256U; ++pattern) {
    for (u32 value_index = 0; value_index < 4U; ++value_index) {
      u8 bytes[8];
      for (u32 byte_index = 0; byte_index < 8U; ++byte_index) {
        const bool is_nonzero = ((pattern >> byte_index) & 1U) != 0U;
        bytes[byte_index] = is_nonzero ? NONZERO_VALUES[(value_index + byte_index) % 4U] : 0U;
      }
      ASSERT_EQ(NonZeroByteMask8(bytes), pattern);
    }
  }
}

TEST(SimdMath, DepositBitsAndMortonMatchReference)
{
  std::mt19937_64 generator(13U);
  for (u32 sample = 0; sample < 4096U; ++sample) {
    const u64 source = generator();
    const u64 selector = sample == 0U ? ~0ULL : (sample == 1U ? 0ULL : generator() & generator());
    u64 expected = 0U;
    u32 source_bit = 0U;
    for (u32 bit = 0; bit < 64U; ++bit) {
      if (((selector >> bit) & 1U) != 0U) {
        expected |= ((source >> source_bit++) & 1U) << bit;
      }
    }
    ASSERT_EQ(DepositBitsU64(source, selector), expected);
    const u32 x = static_cast<u32>(source) & 0x1FFFFFU;
    const u32 y = static_cast<u32>(source >> 21U) & 0x1FFFFFU;
    const u32 z = static_cast<u32>(source >> 42U) & 0x1FFFFFU;
    u64 morton = 0U;
    for (u32 bit = 0; bit < 21U; ++bit) {
      morton |= static_cast<u64>((x >> bit) & 1U) << (3U * bit + 2U);
      morton |= static_cast<u64>((y >> bit) & 1U) << (3U * bit + 1U);
      morton |= static_cast<u64>((z >> bit) & 1U) << (3U * bit);
    }
    ASSERT_EQ(MortonEncode3D21(x, y, z), morton);
  }
}

TEST(SimdMath, PrefetchLeavesMemoryUnchanged)
{
  std::vector<u64> words(64U);
  for (uptr index = 0; index < words.size(); ++index) words[index] = index * 0x9E3779B97F4A7C15ULL;
  for (uptr index = 0; index < words.size(); index += 8U) {
    PrefetchRead(&words[index]);
    PrefetchWrite(&words[index]);
  }
  for (uptr index = 0; index < words.size(); ++index) ASSERT_EQ(words[index], index * 0x9E3779B97F4A7C15ULL);
}

}  // namespace
