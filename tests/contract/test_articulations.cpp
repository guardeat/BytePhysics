// Contract: articulations — creation, parts as bodies, drive / read / teleport spans, validation, capacity.

#include "support/ragdoll.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <array>

namespace physics = bytee::physics;
namespace math = bytee::math;
namespace ragdoll = bytee::tests::ragdoll;
using bytee::tests::humanoid_parts;

TEST_CASE("An articulation's parts are bodies of the world, destroyed with it") {
    physics::CollisionMatrix layers;
    const physics::Layer characters = *layers.add("characters");
    physics::World world = *physics::World::create({.layers = layers});
    const auto parts = humanoid_parts();
    const physics::ArticulationId body = *world.create_articulation({.parts = parts, .layer = characters});
    CHECK(world.contains(body));
    CHECK(world.articulation_count() == 1);
    CHECK(world.part_count(body) == ragdoll::k_parts);
    CHECK(world.body_count() == ragdoll::k_parts);
    const physics::BodyId head = world.part_body(body, ragdoll::k_head);
    CHECK(world.contains(head));
    CHECK(world.layer(head) == characters);
    CHECK(world.motion_type(head) == physics::MotionType::Dynamic);
    CHECK(world.mass(head) > 0.0f); // Jolt may rebalance part masses (PartDesc::mass)
    CHECK(math::approx_equal(world.transform(head), parts[ragdoll::k_head].transform, 1e-5f));

    world.destroy_articulation(body);
    CHECK_FALSE(world.contains(body));
    CHECK_FALSE(world.contains(head));
    CHECK(world.body_count() == 0);
}

TEST_CASE("Drive, read and teleport take one entry per part") {
    physics::World world = *physics::World::create();
    const auto parts = humanoid_parts();
    const physics::ArticulationId body = *world.create_articulation({.parts = parts});
    world.drive(body, bytee::tests::hold(parts[ragdoll::k_pelvis].transform));

    std::array<math::Transform, ragdoll::k_parts> placed{};
    for (std::size_t i = 0; i < placed.size(); ++i) {
        placed[i] = parts[i].transform;
        placed[i].translation += math::Vec3{3.0f, 0.0f, 0.0f};
    }
    world.teleport(body, placed);
    std::array<math::Transform, ragdoll::k_parts> read{};
    world.read(body, read);
    for (std::size_t i = 0; i < read.size(); ++i) {
        CHECK(math::approx_equal(read[i], placed[i], 1e-5f));
    }
    CHECK(world.max_speed(body) == doctest::Approx(0.0f));
}

TEST_CASE("Impossible articulation descriptions are refused") {
    physics::World world = *physics::World::create();
    const auto refused = [&world](std::span<const physics::PartDesc> parts) {
        const physics::Result<physics::ArticulationId> body = world.create_articulation({.parts = parts});
        return !body.has_value() && body.error().code == physics::ErrorCode::InvalidArgument;
    };
    CHECK(refused({}));
    auto parts = humanoid_parts();
    parts[ragdoll::k_pelvis].parent = 1u; // the root has no parent
    CHECK(refused(parts));
    parts = humanoid_parts();
    parts[ragdoll::k_spine].parent = ragdoll::k_head; // a later part
    CHECK(refused(parts));
    parts = humanoid_parts();
    parts[ragdoll::k_head].mass = 0.0f;
    CHECK(refused(parts));
    parts = humanoid_parts();
    parts[ragdoll::k_left_forearm].joint = physics::HingeLimits{.axis = {0.0f, 0.0f, 0.0f}};
    CHECK(refused(parts));
    parts = humanoid_parts();
    parts[ragdoll::k_spine].joint = physics::SwingTwistLimits{.swing = 4.0f};
    CHECK(refused(parts));
    parts = humanoid_parts();
    parts[ragdoll::k_spine].shape = physics::Sphere{.radius = -1.0f};
    CHECK(refused(parts));
    CHECK(world.articulation_count() == 0);
    CHECK(world.body_count() == 0);
}

TEST_CASE("Articulations are refused when the world is full") {
    const auto parts = humanoid_parts();
    physics::World few_bodies = *physics::World::create({.capacity = {.bodies = ragdoll::k_parts - 1}});
    CHECK(few_bodies.create_articulation({.parts = parts}).error().code == physics::ErrorCode::CapacityExceeded);
    CHECK(few_bodies.body_count() == 0);

    physics::World one = *physics::World::create({.capacity = {.articulations = 1}});
    REQUIRE(one.create_articulation({.parts = parts}).has_value());
    CHECK(one.create_articulation({.parts = parts}).error().code == physics::ErrorCode::CapacityExceeded);
    CHECK(one.body_count() == ragdoll::k_parts);
}
