// Jolt: contact events — reported once when bodies start touching, with the closing speed at first touch.

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>

namespace physics = bytee::physics;
namespace math = bytee::math;

namespace {

constexpr float k_step = 1.0f / 60.0f;

physics::BodyId add_floor(physics::World& world) {
    return *world.create_body({.shape = physics::Box{.half_extents = {50.0f, 0.5f, 50.0f}},
                               .transform = {.translation = {0.0f, -0.5f, 0.0f}},
                               .motion = physics::MotionType::Static});
}

physics::BodyId drop_ball(physics::World& world, math::Vec3 at) {
    return *world.create_body(
        {.shape = physics::Sphere{.radius = 0.1f}, .transform = {.translation = at}, .linear_damping = 0.0f});
}

bool involves(const physics::ContactEvent& contact, physics::BodyId a, physics::BodyId b) {
    return (contact.a == a && contact.b == b) || (contact.a == b && contact.b == a);
}

} // namespace

TEST_CASE("A falling ball reports one contact with the floor, at its impact speed") {
    physics::World world = *physics::World::create();
    const physics::BodyId floor = add_floor(world);
    const physics::BodyId ball = drop_ball(world, {0.0f, 1.1f, 0.0f}); // falls 1 m: ~4.4 m/s at impact
    int events = 0;
    for (int i = 0; i < 90; ++i) {
        world.step(k_step);
        for (const physics::ContactEvent& contact : world.contacts()) {
            ++events;
            CHECK(involves(contact, ball, floor));
            CHECK(contact.closing_speed == doctest::Approx(std::sqrt(2.0f * 9.81f)).epsilon(0.08));
            CHECK(contact.point.y == doctest::Approx(0.0f).epsilon(0.05));
            // The normal points from a into b.
            const float expected = contact.a == ball ? -1.0f : 1.0f;
            CHECK(contact.normal.y == doctest::Approx(expected).epsilon(1e-3));
        }
    }
    CHECK(events == 1); // resting afterwards is not a new contact
}

TEST_CASE("Each step's events replace the previous step's") {
    physics::World world = *physics::World::create();
    add_floor(world);
    drop_ball(world, {0.0f, 0.2f, 0.0f});
    int step = 0;
    while (world.contacts().empty() && step < 60) {
        world.step(k_step);
        ++step;
    }
    REQUIRE(world.contacts().size() == 1);
    world.step(k_step); // still touching: no new event
    CHECK(world.contacts().empty());
}

TEST_CASE("Events beyond the capacity are dropped and counted") {
    physics::World world = *physics::World::create({.capacity = {.contact_events = 2}});
    add_floor(world);
    for (int i = 0; i < 5; ++i) {
        drop_ball(world, {static_cast<float>(i), 0.105f, 0.0f}); // all touch the floor in the same step
    }
    std::uint32_t seen = 0;
    std::uint32_t dropped = 0;
    for (int i = 0; i < 10; ++i) {
        world.step(k_step);
        seen += static_cast<std::uint32_t>(world.contacts().size());
        dropped += world.dropped_contacts();
        CHECK(world.contacts().size() <= 2);
    }
    CHECK(seen == 2);
    CHECK(dropped == 3);
}

TEST_CASE("Contacts are collected on worker threads") {
    physics::World world = *physics::World::create({.threads = 4});
    const physics::BodyId floor = add_floor(world);
    for (int i = 0; i < 64; ++i) {
        drop_ball(world, {static_cast<float>(i % 8), 0.5f + 0.01f * static_cast<float>(i), static_cast<float>(i / 8)});
    }
    std::size_t events = 0;
    for (int i = 0; i < 60; ++i) {
        world.step(k_step);
        events += static_cast<std::size_t>(
            std::ranges::count_if(world.contacts(), [floor](const physics::ContactEvent& contact) {
                return contact.a == floor || contact.b == floor;
            }));
    }
    CHECK(events == 64);
}
