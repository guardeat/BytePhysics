// Jolt: runtime changes behave — a puppet goes limp and back, layers and materials take effect, characters are seen.

#include "support/scene.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <algorithm>

namespace physics = bytee::physics;
namespace math = bytee::math;
using bytee::tests::add_floor;
using bytee::tests::k_step;
using bytee::tests::run;

TEST_CASE("A kinematic body set dynamic falls; set kinematic again it stays put") {
    physics::World world = *physics::World::create();
    const physics::BodyId puppet = *world.create_body(
        {.transform = {.translation = {0.0f, 5.0f, 0.0f}}, .motion = physics::MotionType::Kinematic});
    run(world, 0.5f);
    CHECK(world.transform(puppet).translation.y == doctest::Approx(5.0f));
    world.set_motion_type(puppet, physics::MotionType::Dynamic);
    run(world, 0.5f);
    const float fallen = world.transform(puppet).translation.y;
    CHECK(fallen < 4.0f);
    world.set_motion_type(puppet, physics::MotionType::Kinematic);
    world.set_linear_velocity(puppet, {});
    run(world, 0.5f);
    CHECK(world.transform(puppet).translation.y == doctest::Approx(fallen).epsilon(1e-3));
}

TEST_CASE("A body moved to a layer that does not collide falls through the floor") {
    physics::CollisionMatrix layers;
    const physics::Layer ghosts = *layers.add("ghosts");
    layers.set(ghosts, physics::Layer{}, false);
    physics::World world = *physics::World::create({.layers = layers});
    add_floor(world);
    const physics::BodyId ball = *world.create_body(
        {.shape = physics::Sphere{.radius = 0.2f}, .transform = {.translation = {0.0f, 0.5f, 0.0f}}});
    run(world, 1.0f);
    CHECK(world.transform(ball).translation.y == doctest::Approx(0.2f).epsilon(0.05));
    world.set_layer(ball, ghosts);
    world.wake(ball);
    run(world, 1.0f);
    CHECK(world.transform(ball).translation.y < -1.0f);
}

TEST_CASE("A new material makes a ball bounce") {
    physics::World world = *physics::World::create();
    add_floor(world);
    const physics::BodyId ball = *world.create_body(
        {.shape = physics::Sphere{.radius = 0.1f}, .transform = {.translation = {0.0f, 2.0f, 0.0f}}});
    world.set_material(ball, {.restitution = 0.9f});
    run(world, 0.65f); // just past the first touch
    float peak = 0.0f;
    for (int i = 0; i < 60; ++i) {
        world.step(k_step);
        peak = std::max(peak, world.transform(ball).translation.y);
    }
    CHECK(peak > 1.0f);
}

TEST_CASE("Queries and contact events see a character's body") {
    physics::World world = *physics::World::create();
    add_floor(world);
    const physics::CharacterId player = *world.create_character({});
    const physics::BodyId body = world.character_body(player);
    world.move_character(player, {}, k_step);
    const std::optional<physics::Hit> hit = world.raycast({0.0f, 5.0f, 0.0f}, -math::axis::y, 10.0f);
    REQUIRE(hit.has_value());
    CHECK(hit->body == body);
    CHECK(hit->point.y == doctest::Approx(1.8f).epsilon(0.03));

    const physics::BodyId crate = *world.create_body(
        {.shape = physics::Box{.half_extents = {0.2f, 0.2f, 0.2f}}, .transform = {.translation = {0.0f, 3.0f, 0.0f}}});
    bool touched = false;
    for (int i = 0; i < 90 && !touched; ++i) {
        world.move_character(player, {}, k_step);
        world.step(k_step);
        touched = std::ranges::any_of(world.contacts(), [&](const physics::ContactEvent& contact) {
            return (contact.a == body && contact.b == crate) || (contact.a == crate && contact.b == body);
        });
    }
    CHECK(touched);
}
