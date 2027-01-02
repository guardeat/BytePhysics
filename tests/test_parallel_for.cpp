// ParallelFor: refers to anything with a parallel_for.

#include "support/loops.hpp"

#include <bytee/physics/parallel_for.hpp>

#include <doctest/doctest.h>

#include <cstddef>
#include <type_traits>
#include <vector>

namespace physics = bytee::physics;
using bytee::tests::SerialLoops;
using bytee::tests::ThreadLoops;

static_assert(physics::ParallelLoops<SerialLoops>);
static_assert(physics::ParallelLoops<ThreadLoops>);
static_assert(!physics::ParallelLoops<int>);
static_assert(std::is_convertible_v<SerialLoops&, physics::ParallelFor>);
static_assert(!std::is_convertible_v<SerialLoops, physics::ParallelFor>); // it would be gone when it is used
static_assert(!std::is_convertible_v<int&, physics::ParallelFor>);

TEST_CASE("A ParallelFor runs the loops of what it was made from") {
    ThreadLoops jobs;
    const physics::ParallelFor parallel_for = jobs;
    REQUIRE(parallel_for.has_threads());
    std::vector<int> visits(100, 0);
    parallel_for(visits.size(), 7, [&visits](std::size_t begin, std::size_t end) {
        for (std::size_t i = begin; i < end; ++i) {
            ++visits[i];
        }
    });
    CHECK(visits == std::vector<int>(100, 1));
}

TEST_CASE("A ParallelFor made from nothing has no threads") {
    CHECK(!physics::ParallelFor{}.has_threads());
}
