// ids.hpp: strong ids.

#include <bytee/physics/ids.hpp>

#include <doctest/doctest.h>

#include <type_traits>

namespace physics = bytee::physics;

TEST_CASE("A default id is invalid; an id with a generation is valid") {
    CHECK_FALSE(physics::BodyId{}.is_valid());
    const physics::BodyId body{3, 1};
    CHECK(body.is_valid());
    CHECK(body.index() == 3);
    CHECK(body.generation() == 1);
}

TEST_CASE("Ids compare by index and generation") {
    CHECK(physics::BodyId{3, 1} == physics::BodyId{3, 1});
    CHECK(physics::BodyId{3, 1} != physics::BodyId{3, 2}); // the same slot reused: a stale id never matches
    CHECK(physics::BodyId{2, 9} < physics::BodyId{3, 1});
}

TEST_CASE("Ids of different kinds are different types") {
    static_assert(!std::is_convertible_v<physics::BodyId, physics::ConstraintId>);
    static_assert(!std::is_convertible_v<physics::ArticulationId, physics::CharacterId>);
    static_assert(!std::is_convertible_v<std::uint32_t, physics::BodyId>);
    static_assert(std::is_trivially_copyable_v<physics::BodyId> && sizeof(physics::BodyId) == 8);
}
