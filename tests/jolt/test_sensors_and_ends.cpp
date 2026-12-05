// Jolt: contact ends and sensors (trigger volumes).

#include "support/scene.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <algorithm>

namespace physics = bytee::physics;
namespace math = bytee::math;
using bytee::tests::add_floor;
using bytee::tests::k_step;
using bytee::tests::run;

namespace {

template <class Event_>
bool names(std::span<const Event_> events, physics::BodyId a, physics::BodyId b) {
    return std::ranges::any_of(
        events, [&](const Event_& event) { return (event.a == a && event.b == b) || (event.a == b && event.b == a); });
}

} // namespace

TEST_CASE("A body lifted off the floor reports that it stopped touching it") {
    physics::World world = *physics::World::create();
    const physics::BodyId floor = add_floor(world);
    const physics::BodyId box = *world.create_body(
        {.shape = physics::Box{.half_extents = {0.2f, 0.2f, 0.2f}}, .transform = {.translation = {0.0f, 0.25f, 0.0f}}});
    run(world, 0.5f); // resting
    CHECK(world.contact_ends().empty());
    world.set_transform(box, {.translation = {0.0f, 3.0f, 0.0f}});
    world.step(k_step);
    CHECK(names(world.contact_ends(), box, floor));
    world.step(k_step);
    CHECK(world.contact_ends().empty()); // reported once
}

TEST_CASE("A body destroyed while touching reports no end") {
    physics::World world = *physics::World::create();
    add_floor(world);
    const physics::BodyId box = *world.create_body(
        {.shape = physics::Box{.half_extents = {0.2f, 0.2f, 0.2f}}, .transform = {.translation = {0.0f, 0.25f, 0.0f}}});
    run(world, 0.5f);
    world.destroy_body(box);
    const physics::BodyId other =
        *world.create_body({.transform = {.translation = {5.0f, 5.0f, 0.0f}}}); // may reuse slots
    world.step(k_step);
    CHECK(world.contact_ends().empty());
    CHECK(world.contains(other));
}

TEST_CASE("A sensor reports a body passing through it without stopping it") {
    physics::World world = *physics::World::create();
    add_floor(world);
    const physics::BodyId trigger = *world.create_body({.shape = physics::Box{.half_extents = {1.0f, 0.5f, 1.0f}},
                                                        .transform = {.translation = {0.0f, 2.0f, 0.0f}},
                                                        .motion = physics::MotionType::Static,
                                                        .sensor = true});
    CHECK(world.is_sensor(trigger));
    const physics::BodyId ball = *world.create_body(
        {.shape = physics::Sphere{.radius = 0.1f}, .transform = {.translation = {0.0f, 4.0f, 0.0f}}});
    bool entered = false;
    bool left = false;
    for (int i = 0; i < 120; ++i) {
        world.step(k_step);
        entered = entered || names(world.contacts(), trigger, ball);
        left = left || (entered && names(world.contact_ends(), trigger, ball));
    }
    CHECK(entered);
    CHECK(left);
    CHECK(world.transform(ball).translation.y == doctest::Approx(0.1f).epsilon(0.05)); // fell through, onto the floor
}

TEST_CASE("Queries skip sensors unless asked") {
    physics::World world = *physics::World::create();
    const physics::BodyId floor = add_floor(world);
    const physics::BodyId trigger = *world.create_body({.shape = physics::Box{.half_extents = {1.0f, 0.5f, 1.0f}},
                                                        .transform = {.translation = {0.0f, 2.0f, 0.0f}},
                                                        .motion = physics::MotionType::Static,
                                                        .sensor = true});
    CHECK(world.raycast({0.0f, 5.0f, 0.0f}, -math::axis::y, 10.0f)->body == floor);
    CHECK(world.raycast({0.0f, 5.0f, 0.0f}, -math::axis::y, 10.0f, {.sensors = true})->body == trigger);
}
