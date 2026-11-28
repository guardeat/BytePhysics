// Contract: characters — creation, ids, capacity, validation, teleporting.

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <limits>

namespace physics = bytee::physics;
namespace math = bytee::math;

TEST_CASE("Characters are created, found by id and destroyed") {
    physics::World world = *physics::World::create({.capacity = {.characters = 1}});
    const math::Quat facing = math::from_axis_angle(math::axis::y, 1.0f);
    const physics::CharacterId player = *world.create_character({.position = {1.0f, 2.0f, 3.0f}, .rotation = facing});
    CHECK(world.contains(player));
    CHECK(world.character_count() == 1);
    const physics::CharacterState state = world.character(player);
    CHECK(math::approx_equal(state.position, math::Vec3{1.0f, 2.0f, 3.0f}, 1e-4f));
    CHECK(math::approx_same_rotation(state.rotation, facing, 1e-5f));
    CHECK_FALSE(state.ground.has_value()); // nothing under it

    CHECK(world.create_character({}).error().code == physics::ErrorCode::CapacityExceeded);

    world.set_character_transform(player, {5.0f, 0.0f, 0.0f}, math::Quat{});
    CHECK(math::approx_equal(world.character(player).position, math::Vec3{5.0f, 0.0f, 0.0f}, 1e-4f));
    CHECK(math::approx_equal(world.character(player).velocity, math::Vec3{}));

    world.destroy_character(player);
    CHECK_FALSE(world.contains(player));
    CHECK(world.character_count() == 0);
}

TEST_CASE("Impossible character descriptions are refused") {
    physics::World world = *physics::World::create();
    const auto refused = [&world](const physics::CharacterDesc& desc) {
        const physics::Result<physics::CharacterId> character = world.create_character(desc);
        return !character.has_value() && character.error().code == physics::ErrorCode::InvalidArgument;
    };
    CHECK(refused({.capsule = {.radius = 0.0f}}));
    CHECK(refused({.position = {std::numeric_limits<float>::infinity(), 0.0f, 0.0f}}));
    CHECK(refused({.rotation = {0.0f, 0.0f, 0.0f, 0.0f}}));
    CHECK(refused({.layer = physics::Layer{9}}));
    CHECK(refused({.max_slope = 0.0f}));
    CHECK(refused({.max_slope = 2.0f}));
    CHECK(refused({.step_height = -0.1f}));
    CHECK(refused({.mass = 0.0f}));
    CHECK(refused({.max_push_force = -1.0f}));
    CHECK(world.character_count() == 0);
}
