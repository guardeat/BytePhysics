#pragma once

// Counting Jolt's own allocations (Jolt allocates through its allocation hooks, not operator new). Test-only.

#include <concepts>
#include <cstddef>

namespace bytee::tests {

// From now on, Jolt's allocations are counted (call after a world exists: its registry lease installs Jolt's hooks).
void count_jolt_allocations() noexcept;
// Jolt allocations made by the calling thread since counting started.
[[nodiscard]] std::size_t jolt_allocations_on_this_thread() noexcept;

// The Jolt allocations `function` makes on the calling thread.
template <class Function_>
    requires std::invocable<Function_&>
[[nodiscard]] std::size_t jolt_allocations_of(Function_&& function) {
    const std::size_t start = jolt_allocations_on_this_thread();
    function();
    return jolt_allocations_on_this_thread() - start;
}

} // namespace bytee::tests
