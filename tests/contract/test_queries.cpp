// Contract: queries on an empty world hit nothing, and empty spans are allowed.

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <array>

namespace physics = bytee::physics;
namespace math = bytee::math;

TEST_CASE("Queries in an empty world hit nothing") {
    const physics::World world = *physics::World::create();
    CHECK_FALSE(world.raycast({}, -math::axis::y, 10.0f).has_value());
    std::array<physics::Hit, 4> hits{};
    CHECK(world.raycast_all({}, math::axis::x, 10.0f, hits) == 0);
    CHECK_FALSE(world.shape_cast(physics::Sphere{}, {}, math::axis::z, 10.0f).has_value());
    std::array<physics::BodyId, 4> bodies{};
    CHECK(world.overlap(physics::Box{}, {}, bodies) == 0);
    CHECK(world.overlap(physics::Box{}, {}, std::span<physics::BodyId>{}) == 0);
}

TEST_CASE("Layer masks") {
    physics::CollisionMatrix layers;
    const physics::Layer a = *layers.add("a");
    const physics::Layer b = *layers.add("b");
    CHECK(physics::LayerMask{}.contains(a));
    const physics::LayerMask only_a{a};
    CHECK(only_a.contains(a));
    CHECK_FALSE(only_a.contains(b));
    CHECK_FALSE(physics::LayerMask::none().contains(physics::Layer{}));
    physics::LayerMask mask = physics::LayerMask::none();
    mask.add(b).add(a).remove(a);
    CHECK(mask == physics::LayerMask{b});
}
