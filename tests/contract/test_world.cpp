// Contract: World creation, capacities and world-wide settings — the same behaviour from every implementation.

#include "support/loops.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <limits>

namespace physics = bytee::physics;
using bytee::tests::ThreadLoops;

TEST_CASE("A world is created from a description and stepped") {
    physics::CollisionMatrix layers;
    const physics::Layer props = *layers.add("props");
    physics::Result<physics::World> world = physics::World::create({.gravity = {0.0f, -3.0f, 0.0f}, .layers = layers});
    REQUIRE(world.has_value());
    CHECK(world->gravity().y == -3.0f);
    CHECK(world->layers().size() == 2);
    CHECK(world->layers().name(props) == "props");
    world->step(1.0f / 60.0f);
    world->step(0.25f); // longer than a collision step

    CHECK(world->contacts().empty());
    CHECK(world->contact_ends().empty());
    CHECK(world->dropped_contacts() == 0);

    world->set_gravity({0.0f, 0.0f, 0.0f});
    CHECK(world->gravity().y == 0.0f);
}

TEST_CASE("A default description makes a world") {
    physics::Result<physics::World> world = physics::World::create();
    REQUIRE(world.has_value());
    CHECK(world->gravity().y == doctest::Approx(-9.81f));
    CHECK(world->layers().size() == 1);
}

TEST_CASE("Worlds move and live independently") {
    physics::World a = *physics::World::create({.gravity = {0.0f, -1.0f, 0.0f}});
    physics::World b = *physics::World::create({.gravity = {0.0f, -2.0f, 0.0f}});
    physics::World moved = std::move(a);
    CHECK(moved.gravity().y == -1.0f);
    a = std::move(b);
    CHECK(a.gravity().y == -2.0f);
    a.step(0.01f);
    moved.step(0.01f);
}

TEST_CASE("Impossible descriptions are refused") {
    const auto refused = [](const physics::WorldDesc& desc) {
        const physics::Result<physics::World> world = physics::World::create(desc);
        return !world.has_value() && world.error().code == physics::ErrorCode::InvalidArgument;
    };
    CHECK(refused({.gravity = {0.0f, std::numeric_limits<float>::quiet_NaN(), 0.0f}}));
    CHECK(refused({.capacity = {.bodies = 0}}));
    CHECK(refused({.capacity = {.body_pairs = 0}}));
    CHECK(refused({.capacity = {.contact_constraints = 0}}));
    CHECK(refused({.capacity = {.contact_events = 0}}));
    CHECK(refused({.threads = 0}));
    CHECK(refused({.threads = physics::World::k_max_threads + 1}));
}

TEST_CASE("A world can step on the caller's threads") {
    ThreadLoops jobs;
    physics::World world = *physics::World::create();
    for (int i = 0; i < 10; ++i) {
        world.step(1.0f / 60.0f, jobs);
    }
}
