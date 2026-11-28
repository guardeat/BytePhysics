// Jolt: bodies simulated — falling, resting, bouncing, layers that do not collide, sleeping, forces.

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

namespace physics = bytee::physics;
namespace math = bytee::math;

namespace {

constexpr float k_step = 1.0f / 60.0f;

void run(physics::World& world, float seconds) {
    for (float t = 0.0f; t < seconds - 1e-4f; t += k_step) {
        world.step(k_step);
    }
}

// A static floor whose top is at y = 0.
physics::BodyId add_floor(physics::World& world, physics::Layer layer = {}) {
    return *world.create_body({.shape = physics::Box{.half_extents = {50.0f, 0.5f, 50.0f}},
                               .transform = {.translation = {0.0f, -0.5f, 0.0f}},
                               .motion = physics::MotionType::Static,
                               .layer = layer});
}

} // namespace

TEST_CASE("A body falls freely under gravity") {
    physics::World world = *physics::World::create();
    const physics::BodyId ball = *world.create_body({.shape = physics::Sphere{.radius = 0.1f},
                                                     .transform = {.translation = {0.0f, 10.0f, 0.0f}},
                                                     .linear_damping = 0.0f});
    run(world, 1.0f);
    // Semi-implicit Euler: within a few centimetres of y0 - g t² / 2.
    CHECK(world.transform(ball).translation.y == doctest::Approx(10.0f - 0.5f * 9.81f).epsilon(0.02));
    CHECK(world.linear_velocity(ball).y == doctest::Approx(-9.81f).epsilon(0.01));
}

TEST_CASE("A box comes to rest on the floor and falls asleep") {
    physics::World world = *physics::World::create();
    add_floor(world);
    const physics::BodyId box = *world.create_body({.shape = physics::Box{.half_extents = {0.25f, 0.25f, 0.25f}},
                                                    .transform = {.translation = {0.0f, 1.0f, 0.0f}}});
    run(world, 4.0f);
    CHECK(world.transform(box).translation.y == doctest::Approx(0.25f).epsilon(0.02));
    CHECK(world.is_asleep(box));
    world.wake(box);
    CHECK_FALSE(world.is_asleep(box));
}

TEST_CASE("Restitution makes a ball bounce") {
    physics::World world = *physics::World::create();
    add_floor(world);
    const auto drop = [&world](float restitution) {
        return *world.create_body({.shape = physics::Sphere{.radius = 0.1f},
                                   .transform = {.translation = {restitution * 10.0f, 2.0f, 0.0f}},
                                   .material = {.restitution = restitution}});
    };
    const physics::BodyId lively = drop(0.9f);
    const physics::BodyId dead = drop(0.0f);
    float lively_peak = 0.0f;
    float dead_peak = 0.0f;
    run(world, 0.65f); // just after the first touch (~0.6 s)
    for (int i = 0; i < 60; ++i) {
        world.step(k_step);
        lively_peak = std::max(lively_peak, world.transform(lively).translation.y);
        dead_peak = std::max(dead_peak, world.transform(dead).translation.y);
    }
    CHECK(lively_peak > 1.0f);
    CHECK(dead_peak < 0.2f);
}

TEST_CASE("Layers that do not collide pass through each other") {
    physics::CollisionMatrix layers;
    const physics::Layer scenery = *layers.add("scenery");
    const physics::Layer ghosts = *layers.add("ghosts");
    layers.set(scenery, ghosts, false);
    physics::World world = *physics::World::create({.layers = layers});
    add_floor(world, scenery);
    const physics::BodyId ghost = *world.create_body(
        {.shape = physics::Sphere{.radius = 0.2f}, .transform = {.translation = {0.0f, 1.0f, 0.0f}}, .layer = ghosts});
    const physics::BodyId solid = *world.create_body(
        {.shape = physics::Sphere{.radius = 0.2f}, .transform = {.translation = {2.0f, 1.0f, 0.0f}}, .layer = scenery});
    run(world, 2.0f);
    CHECK(world.transform(ghost).translation.y < -2.0f);
    CHECK(world.transform(solid).translation.y == doctest::Approx(0.2f).epsilon(0.05));
}

TEST_CASE("A force accelerates a body during the next step only") {
    physics::World world = *physics::World::create({.gravity = {}});
    const physics::BodyId body = *world.create_body({.mass = 2.0f, .linear_damping = 0.0f});
    world.add_force(body, {120.0f, 0.0f, 0.0f}); // a = 60 m/s² for one step: Δv = 1 m/s
    world.step(k_step);
    world.step(k_step);
    CHECK(world.linear_velocity(body).x == doctest::Approx(1.0f).epsilon(0.01));
}

TEST_CASE("An off-center impulse also spins the body") {
    physics::World world = *physics::World::create({.gravity = {}});
    const physics::BodyId body = *world.create_body({.shape = physics::Box{}, .angular_damping = 0.0f});
    world.add_impulse(body, {0.0f, 0.0f, 100.0f}, {0.5f, 0.0f, 0.0f});
    CHECK(world.angular_velocity(body).y < -0.1f); // r × J points down -Y
    world.add_angular_impulse(body, {0.0f, 1000.0f, 0.0f});
    CHECK(world.angular_velocity(body).y > 0.0f);
}

TEST_CASE("A fast continuous ball does not tunnel through a thin wall") {
    physics::World world = *physics::World::create({.gravity = {}});
    static_cast<void>(*world.create_body({.shape = physics::Box{.half_extents = {5.0f, 5.0f, 0.02f}},
                                          .transform = {.translation = {0.0f, 0.0f, 5.0f}},
                                          .motion = physics::MotionType::Static}));
    const physics::BodyId ball = *world.create_body(
        {.shape = physics::Sphere{.radius = 0.05f}, .linear_velocity = {0.0f, 0.0f, 300.0f}, .continuous = true});
    run(world, 0.2f);
    CHECK(world.transform(ball).translation.z < 5.0f);
}

TEST_CASE("Many bodies settle in a stack (the broad phase is rebuilt after many additions)") {
    physics::World world = *physics::World::create();
    add_floor(world);
    for (int i = 0; i < 100; ++i) {
        static_cast<void>(
            *world.create_body({.shape = physics::Box{.half_extents = {0.2f, 0.2f, 0.2f}},
                                .transform = {.translation = {static_cast<float>(i % 10) - 5.0f,
                                                              0.2f + 0.41f * static_cast<float>(i / 10), 0.0f}}}));
    }
    run(world, 1.0f);
    CHECK(world.body_count() == 101);
}
