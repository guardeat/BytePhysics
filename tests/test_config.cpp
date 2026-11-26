// BYTEE_PHYSICS_ASSERT when enabled (this translation unit follows the build's setting).

#include <bytee/physics/config.hpp>

#include <doctest/doctest.h>

TEST_CASE("Passing asserts evaluate their condition once and do nothing else") {
    int evaluations = 0;
    BYTEE_PHYSICS_ASSERT(++evaluations == 1, "unused {}", 42);
#if defined(BYTEE_PHYSICS_ENABLE_ASSERTS)
    CHECK(evaluations == 1);
#else
    CHECK(evaluations == 0);
#endif
}
