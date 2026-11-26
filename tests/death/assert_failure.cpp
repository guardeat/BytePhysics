// A failing BYTEE_PHYSICS_ASSERT reports the condition, a formatted message and the location, then aborts.
//
// Asserts are forced on in this file whatever the build uses, so the macro is tested in every preset. Safe because the
// file includes nothing but config.hpp, whose only function is the same either way. The expected report
// (tests/CMakeLists.txt) names the assert's line: keep it on line 18.
#undef BYTEE_PHYSICS_DISABLE_ASSERTS
#ifndef BYTEE_PHYSICS_ENABLE_ASSERTS
    #define BYTEE_PHYSICS_ENABLE_ASSERTS
#endif

#include "cases.hpp"

#include <bytee/physics/config.hpp>

void bytee::tests::death::assert_failure() {
    const int joint = 7;
    const int count = 4;
    BYTEE_PHYSICS_ASSERT(joint < count, "joint {} out of range [0, {})", joint, count);
}
