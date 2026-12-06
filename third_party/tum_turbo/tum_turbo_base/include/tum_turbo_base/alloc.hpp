#pragma once

#include "tum_turbo_base/types.hpp"

#include <assert.h>
#include <stdlib.h>
#include <string.h>

#ifdef __linux__
#include <sys/mman.h>
#endif

// One cache line; independent of the backend so arena layouts match in every translation unit.
constexpr uptr CACHE_LINE_BYTES = 64U;
constexpr uptr SIMD_ALIGN = CACHE_LINE_BYTES;
constexpr uptr HUGE_PAGE_BYTES = 2U * 1024U * 1024U;  // x86-64 transparent huge page
static_assert((CACHE_LINE_BYTES & (CACHE_LINE_BYTES - 1U)) == 0U, "cache line is a power of two");
static_assert(HUGE_PAGE_BYTES % CACHE_LINE_BYTES == 0U, "huge page holds whole cache lines");

struct arena_block {
  arena_block* Previous;
  u8* Base;
  uptr Size;
  uptr Used;
  bool OwnsMemory;
};

struct memory_arena {
  arena_block* CurrentBlock;
  uptr MinimumBlockSize;
  u32 Flags;
  s32 TemporaryAllocationDepth;
};

struct temporary_memory {
  memory_arena* Arena;
  arena_block* Block;
  uptr Used;
};

enum : u32 { ArenaFlag_ClearToZero = 1U };

static inline void ArenaInit(memory_arena* arena, uptr minimum_block_size, u32 flags = 0) {
  Assert(arena != 0);
  arena->CurrentBlock = 0;
  arena->MinimumBlockSize = minimum_block_size;
  arena->Flags = flags;
  arena->TemporaryAllocationDepth = 0;
}

static inline void ArenaInitWithBlock(memory_arena* arena, void* memory, uptr size, u32 flags = 0) {
  Assert(arena != 0 && memory != 0 && size != 0);
  ArenaInit(arena, 0, flags);
  arena_block* block = (arena_block*)malloc(sizeof(arena_block));
  Assert(block != 0);
  *block = {0, (u8*)memory, size, 0, false};
  arena->CurrentBlock = block;
}

static inline uptr ArenaAlignmentOffset(const memory_arena* arena, uptr alignment) {
  if (!arena->CurrentBlock) return 0;
  const uptr address = (uptr)arena->CurrentBlock->Base + arena->CurrentBlock->Used;
  const uptr mask = alignment - 1U;
  return (address & mask) ? alignment - (address & mask) : 0;
}

// Blocks of at least one huge page start on a huge page and ask for THP; madvise failure leaves 4 KiB pages.
static inline void* ArenaAllocateMemory(uptr size, uptr alignment) {
  Assert(size != 0U);
  Assert((alignment & (alignment - 1U)) == 0U);
  void* memory = 0;
  if (size >= HUGE_PAGE_BYTES && alignment < HUGE_PAGE_BYTES) alignment = HUGE_PAGE_BYTES;
  if (posix_memalign(&memory, alignment, size) != 0) return 0;
#if defined(__linux__) && defined(MADV_HUGEPAGE)
  if (size >= HUGE_PAGE_BYTES) (void)madvise(memory, size, MADV_HUGEPAGE);
#endif
  return memory;
}

static inline arena_block* ArenaAllocateBlock(uptr size, uptr alignment, arena_block* previous) {
  if (alignment < SIMD_ALIGN) alignment = SIMD_ALIGN;
  void* memory = ArenaAllocateMemory(size, alignment);
  if (!memory) return 0;
  arena_block* block = (arena_block*)malloc(sizeof(arena_block));
  if (!block) {
    free(memory);
    return 0;
  }
  *block = {previous, (u8*)memory, size, 0, true};
  return block;
}

static inline void* ArenaPushSize(memory_arena* arena, uptr size, uptr alignment = SIMD_ALIGN) {
  Assert(arena != 0 && size != 0 && alignment != 0 && (alignment & (alignment - 1U)) == 0);
  if (alignment < SIMD_ALIGN) alignment = SIMD_ALIGN;
  const uptr alignment_offset = ArenaAlignmentOffset(arena, alignment);
  Assert(size <= U64Max - alignment_offset);
  const uptr required_size = size + alignment_offset;
  if (!arena->CurrentBlock || required_size > arena->CurrentBlock->Size - arena->CurrentBlock->Used) {
    const uptr minimum_block_size = arena->MinimumBlockSize ? arena->MinimumBlockSize : Megabytes(1);
    Assert(size <= U64Max - (alignment - 1U));
    const uptr requested_size = AlignPow2(size, alignment);
    const uptr block_size = requested_size > minimum_block_size ? requested_size : minimum_block_size;
    arena_block* block = ArenaAllocateBlock(block_size, alignment, arena->CurrentBlock);
    Assert(block != 0);
    arena->CurrentBlock = block;
  }
  const uptr final_alignment_offset = ArenaAlignmentOffset(arena, alignment);
  u8* result = arena->CurrentBlock->Base + arena->CurrentBlock->Used + final_alignment_offset;
  arena->CurrentBlock->Used += final_alignment_offset + size;
  if (arena->Flags & ArenaFlag_ClearToZero) memset(result, 0, size);
  return result;
}

template <typename Type> static inline Type* PushArrayT(memory_arena* arena, uptr count) {
  Assert(count != 0 && count <= U64Max / sizeof(Type));
  return (Type*)ArenaPushSize(arena, count * sizeof(Type), alignof(Type));
}

#define PushArray(Arena, Count, Type) PushArrayT<Type>((Arena), (Count))

// ---- two-pass sizing: the bytes ArenaPushSize takes from a CACHE_LINE_BYTES-aligned block ----
static inline void ArenaMeasureBytes(uptr* total_bytes, uptr size, uptr alignment = CACHE_LINE_BYTES) {
  Assert(total_bytes != 0);
  Assert(alignment != 0U);
  Assert((alignment & (alignment - 1U)) == 0U);
  Assert(alignment <= CACHE_LINE_BYTES);
  if (alignment < CACHE_LINE_BYTES) alignment = CACHE_LINE_BYTES;
  const uptr aligned_bytes = AlignPow2(*total_bytes, alignment);
  Assert(aligned_bytes >= *total_bytes);
  Assert(size <= U64Max - aligned_bytes);
  *total_bytes = aligned_bytes + size;
}

template <typename Type>
static inline void ArenaMeasurePush(uptr* total_bytes, uptr count, uptr alignment = CACHE_LINE_BYTES) {
  Assert(count <= U64Max / sizeof(Type));
  Assert(alignof(Type) <= CACHE_LINE_BYTES);
  ArenaMeasureBytes(total_bytes, count * sizeof(Type), alignment > alignof(Type) ? alignment : alignof(Type));
}

static inline temporary_memory BeginTemporaryMemory(memory_arena* arena) {
  ++arena->TemporaryAllocationDepth;
  return {arena, arena->CurrentBlock, arena->CurrentBlock ? arena->CurrentBlock->Used : 0};
}

static inline void EndTemporaryMemory(temporary_memory temporary) {
  memory_arena* arena = temporary.Arena;
  while (arena->CurrentBlock && arena->CurrentBlock != temporary.Block) {
    arena_block* block = arena->CurrentBlock;
    arena->CurrentBlock = block->Previous;
    if (block->OwnsMemory) free(block->Base);
    free(block);
  }
  if (arena->CurrentBlock) arena->CurrentBlock->Used = temporary.Used;
  Assert(arena->TemporaryAllocationDepth > 0);
  --arena->TemporaryAllocationDepth;
}

static inline void ArenaClear(memory_arena* arena) {
  while (arena->CurrentBlock) {
    arena_block* block = arena->CurrentBlock;
    arena->CurrentBlock = block->Previous;
    if (block->OwnsMemory) free(block->Base);
    free(block);
  }
  arena->TemporaryAllocationDepth = 0;
}
