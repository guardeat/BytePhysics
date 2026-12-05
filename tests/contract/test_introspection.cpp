// Contract: what bodies are made of, listing them, and changing them at runtime.

#include "support/ragdoll.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <vector>

namespace physics = bytee::physics;
namespace math = bytee::math;
namespace ragdoll = bytee::tests::ragdoll;

TEST_CASE("A body reports its shape, shape offset and material") {
    physics::World world = *physics::World::create();
    const physics::BodyId crate = *world.create_body({.shape = physics::Box{.half_extents = {1.0f, 2.0f, 3.0f}},
                                                      .material = {.friction = 0.9f, .restitution = 0.2f}});
    REQUIRE(std::holds_alternative<physics::Box>(world.shape(crate)));
    CHECK(std::get<physics::Box>(world.shape(crate)).half_extents.z == 3.0f);
    CHECK(world.shape_offset(crate) == math::Transform{});
    CHECK(world.material(crate).friction == 0.9f);
    CHECK(world.material(crate).restitution == 0.2f);
    CHECK_FALSE(world.is_sensor(crate));
    CHECK(world.is_sensor(*world.create_body({.motion = physics::MotionType::Static, .sensor = true})));

    const auto parts = bytee::tests::humanoid_parts();
    const physics::ArticulationId body = *world.create_articulation({.parts = parts});
    const physics::BodyId head = world.part_body(body, ragdoll::k_head);
    CHECK(std::holds_alternative<physics::Capsule>(world.shape(head)));
    CHECK(world.shape_offset(head) == parts[ragdoll::k_head].shape_offset);
}

TEST_CASE("list_bodies lists every living body, parts and character bodies included") {
    physics::World world = *physics::World::create();
    const physics::BodyId crate = *world.create_body({});
    const auto parts = bytee::tests::humanoid_parts();
    const physics::ArticulationId body = *world.create_articulation({.parts = parts});
    const physics::CharacterId player = *world.create_character({});
    REQUIRE(world.body_count() == 1 + ragdoll::k_parts + 1);

    std::vector<physics::BodyId> all(world.body_count());
    CHECK(world.list_bodies(all) == all.size());
    const auto listed = [&all](physics::BodyId id) { return std::ranges::find(all, id) != all.end(); };
    CHECK(listed(crate));
    CHECK(listed(world.part_body(body, ragdoll::k_spine)));
    CHECK(listed(world.character_body(player)));

    std::array<physics::BodyId, 2> few{};
    CHECK(world.list_bodies(few) == 2);
}

TEST_CASE("Motion type, layer and material change at runtime") {
    physics::CollisionMatrix layers;
    const physics::Layer ghosts = *layers.add("ghosts");
    physics::World world = *physics::World::create({.layers = layers});
    const physics::BodyId puppet =
        *world.create_body({.shape = physics::Sphere{.radius = 0.5f}, .motion = physics::MotionType::Kinematic});
    world.set_motion_type(puppet, physics::MotionType::Dynamic);
    CHECK(world.motion_type(puppet) == physics::MotionType::Dynamic);
    CHECK(world.mass(puppet) == doctest::Approx(1000.0f * physics::volume(physics::Sphere{.radius = 0.5f})));
    world.set_motion_type(puppet, physics::MotionType::Kinematic);
    CHECK(world.motion_type(puppet) == physics::MotionType::Kinematic);

    world.set_layer(puppet, ghosts);
    CHECK(world.layer(puppet) == ghosts);
    world.set_material(puppet, {.friction = 0.1f, .restitution = 0.9f});
    CHECK(world.material(puppet).restitution == 0.9f);
}

TEST_CASE("A character has a kinematic capsule body at its capsule's center") {
    physics::World world = *physics::World::create({.gravity = {}});
    const physics::CharacterId player =
        *world.create_character({.capsule = {.radius = 0.3f, .half_height = 0.6f}, .position = {2.0f, 0.0f, 0.0f}});
    const physics::BodyId body = world.character_body(player);
    CHECK(world.contains(body));
    CHECK(world.motion_type(body) == physics::MotionType::Kinematic);
    CHECK(std::holds_alternative<physics::Capsule>(world.shape(body)));
    CHECK(math::approx_equal(world.transform(body).translation, math::Vec3{2.0f, 0.9f, 0.0f}, 0.03f));

    world.move_character(player, {1.0f, 0.0f, 0.0f}, 0.5f);
    CHECK(world.transform(body).translation.x == doctest::Approx(2.5f).epsilon(0.02));

    world.destroy_character(player);
    CHECK_FALSE(world.contains(body));
    CHECK(world.body_count() == 0);
}

TEST_CASE("A character needs room for its body") {
    physics::World world = *physics::World::create({.capacity = {.bodies = 1}});
    static_cast<void>(*world.create_body({}));
    CHECK(world.create_character({}).error().code == physics::ErrorCode::CapacityExceeded);
    CHECK(world.character_count() == 0);
}
