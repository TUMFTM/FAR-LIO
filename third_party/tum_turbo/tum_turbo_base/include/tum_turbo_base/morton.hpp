#pragma once

#include "tum_turbo_base/simd.hpp"
#include "tum_turbo_base/types.hpp"

/**
 * @brief Interleave the low 21 bits of three coordinates into a 63-bit Morton key.
 * @param x X lattice coordinate.
 * @param y Y lattice coordinate.
 * @param z Z lattice coordinate.
 * @return Morton key ordered as XYZ within each three-bit group.
 * @complexity O(1) with BMI2, otherwise O(63).
 * @note Thread-safety: safe.
 */
[[nodiscard]] static inline u64 MortonEncode3D21(u32 x, u32 y, u32 z) {
  constexpr u64 Z_MASK = 0x1249249249249249ULL;
  constexpr u64 Y_MASK = Z_MASK << 1U;
  constexpr u64 X_MASK = Z_MASK << 2U;
  return DepositBitsU64(x, X_MASK) | DepositBitsU64(y, Y_MASK) | DepositBitsU64(z, Z_MASK);
}
