#pragma once

#include <float.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>

#define file_scope static
#define global_scope static

// Fatal check kept in every build type.
#define AlwaysAssert(Expression)                                                                                         \
  do {                                                                                                                   \
    if (!(Expression)) {                                                                                                 \
      __builtin_trap();                                                                                                  \
    }                                                                                                                    \
  } while (0)

#ifndef Assert
#if !defined(NDEBUG) || defined(TUM_TURBO_ENABLE_ASSERTS)
#define Assert(Expression) AlwaysAssert(Expression)
#else
// Unevaluated in Release: no code, but operands still count as used.
#define Assert(Expression) ((void)sizeof((Expression) ? 1 : 0))
#endif
#endif

typedef int8_t s8;
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;

#if defined(__clang__)
typedef _Float16 f16;
#else
// Storage representation for builds where _Float16 is not a C++ language type.
typedef u16 f16;
#endif
typedef float f32;
typedef double f64;

typedef uintptr_t uptr;
typedef intptr_t sptr;
typedef uptr memory_index;

#define U8Max 255
#define U16Max 65535
#define S32Min ((s32)0x80000000)
#define S32Max ((s32)0x7fffffff)
#define U32Max ((u32)-1)
#define U64Max ((u64)-1)
#define F32Max FLT_MAX
#define F32Min (-FLT_MAX)

#define AlignPow2(Value, Alignment) (((Value) + (Alignment)-1) & ~((Alignment)-1))
#define Kilobytes(Value) ((Value)*1024ULL)
#define Megabytes(Value) (Kilobytes(Value) * 1024ULL)
#define Gigabytes(Value) (Megabytes(Value) * 1024ULL)

struct Point {
  f32 x;
  f32 y;
  f32 z;
};

struct Box {
  Point min_point;
  Point max_point;
};

template <typename Type> struct slice {
  uptr Count;
  Type* Data;
};

template <typename Type> using cslice = slice<const Type>;

template <typename Type> constexpr slice<Type> MakeSlice(Type* data, uptr count) {
  return {count, data};
}

template <typename Type, uptr COUNT> constexpr slice<Type> MakeSlice(Type (&values)[COUNT]) {
  return {COUNT, values};
}

template <typename Type> constexpr bool IsEmpty(slice<Type> values) {
  return values.Count == 0;
}

template <typename Type> constexpr Type& SliceAt(slice<Type> values, uptr index) {
  Assert(index < values.Count);
  return values.Data[index];
}
