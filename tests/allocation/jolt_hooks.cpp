// Counting Jolt's allocations: wraps Jolt's allocation hooks (installed by the first world's registry lease) with
// per-thread counters. Test-only; links Jolt directly.

#include "allocation/jolt_hooks.hpp"

// clang-format off
#include <Jolt/Jolt.h>
// clang-format on

namespace {

thread_local std::size_t t_jolt_allocations = 0;

JPH::AllocateFunction g_allocate = nullptr;
JPH::ReallocateFunction g_reallocate = nullptr;
JPH::AlignedAllocateFunction g_aligned_allocate = nullptr;

void* counted_allocate(std::size_t size) {
    ++t_jolt_allocations;
    return g_allocate(size);
}

void* counted_reallocate(void* block, std::size_t old_size, std::size_t new_size) {
    ++t_jolt_allocations;
    return g_reallocate(block, old_size, new_size);
}

void* counted_aligned_allocate(std::size_t size, std::size_t alignment) {
    ++t_jolt_allocations;
    return g_aligned_allocate(size, alignment);
}

} // namespace

void bytee::tests::count_jolt_allocations() noexcept {
    if (g_allocate != nullptr) {
        return;
    }
    g_allocate = JPH::Allocate;
    g_reallocate = JPH::Reallocate;
    g_aligned_allocate = JPH::AlignedAllocate;
    JPH::Allocate = counted_allocate;
    JPH::Reallocate = counted_reallocate;
    JPH::AlignedAllocate = counted_aligned_allocate;
}

std::size_t bytee::tests::jolt_allocations_on_this_thread() noexcept {
    return t_jolt_allocations;
}
