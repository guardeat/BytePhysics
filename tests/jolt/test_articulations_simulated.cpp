// Jolt: articulations simulated — limp ragdolls fall and rest, driven ones hold and follow their targets, contacts name
// parts, queries ignore a character's own parts.

#include "support/ragdoll.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <array>

namespace physics = bytee::physics;
namespace math = bytee::math;
namespace ragdoll = bytee::tests::ragdoll;
using bytee::tests::hold;
using bytee::tests::humanoid_parts;

namespace {

constexpr float k_step = 1.0f / 60.0f;

using Transforms = std::array<math::Transform, ragdoll::k_parts>;

physics::BodyId add_floor(physics::World& world) {
    return *world.create_body({.shape = physics::Box{.half_extents = {50.0f, 0.5f, 50.0f}},
                               .transform = {.translation = {0.0f, -0.5f, 0.0f}},
                               .motion = physics::MotionType::Static});
}

// A humanoid 0.6 m above a floor (feet at y = 0.6), or in the air with no floor; its motors stiff enough (20 Hz) that
// its weight sags it by millimeters when held.
struct Scene {
    explicit Scene(bool with_floor = true) {
        if (with_floor) {
            floor = add_floor(world);
        }
    }

    physics::World world = *physics::World::create();
    physics::BodyId floor;
    std::array<physics::PartDesc, ragdoll::k_parts> parts = humanoid_parts({0.0f, 1.5f, 0.0f});
    physics::ArticulationId body = *world.create_articulation({.parts = parts, .springs = {.frequency = 20.0f}});

    Transforms read() const {
        Transforms transforms{};
        world.read(body, transforms);
        return transforms;
    }
    // Steps for `seconds`, driving every frame (when given drives).
    void run(float seconds, std::span<const physics::PartDrive> drives = {}) {
        for (float t = 0.0f; t < seconds - 1e-4f; t += k_step) {
            if (!drives.empty()) {
                world.drive(body, drives);
            }
            world.step(k_step);
        }
    }
};

} // namespace

TEST_CASE("A limp articulation collapses onto the floor and falls asleep") {
    Scene scene;
    scene.run(5.0f);
    const Transforms rest = scene.read();
    CHECK(rest[ragdoll::k_head].translation.y < 0.5f);
    for (const math::Transform& part : rest) {
        CHECK(part.translation.y > -0.05f); // nothing fell through
    }
    CHECK(scene.world.max_speed(scene.body) < 0.05f);
    CHECK(scene.world.is_asleep(scene.body));
}

TEST_CASE("A fully driven articulation holds its pose in the air") {
    Scene scene{false};
    const auto drives = hold(scene.parts[ragdoll::k_pelvis].transform);
    scene.run(1.0f, drives);
    const Transforms held = scene.read();
    for (std::size_t i = 0; i < held.size(); ++i) {
        CHECK(math::approx_equal(held[i].translation, scene.parts[i].transform.translation, 0.01f));
    }
    CHECK_FALSE(scene.world.is_asleep(scene.body));
}

TEST_CASE("The anchored root follows its target") {
    Scene scene{false};
    math::Transform root = scene.parts[ragdoll::k_pelvis].transform;
    root.translation += math::Vec3{1.0f, 0.2f, 0.0f};
    root.rotation = math::from_axis_angle(math::axis::y, 0.5f);
    scene.run(2.0f, hold(root));
    const math::Transform pelvis = scene.read()[ragdoll::k_pelvis];
    CHECK(math::approx_equal(pelvis.translation, root.translation, 0.02f));
    CHECK(math::approx_same_rotation(pelvis.rotation, root.rotation, 0.02f));
}

TEST_CASE("A joint's drive sets the part's rotation relative to its parent, within its limits") {
    Scene scene{false};
    const auto elbow = [&scene] {
        const Transforms now = scene.read();
        return math::conjugate(now[ragdoll::k_left_upper_arm].rotation) * now[ragdoll::k_left_forearm].rotation;
    };
    auto drives = hold(scene.parts[ragdoll::k_pelvis].transform);
    const math::Quat bent = math::from_axis_angle(math::axis::x, -1.0f); // the elbow's limits are [-2.4, 0]
    drives[ragdoll::k_left_forearm].target.rotation = bent;
    scene.run(1.5f, drives);
    CHECK(math::approx_same_rotation(elbow(), bent, 0.02f));

    drives[ragdoll::k_left_forearm].target.rotation = math::from_axis_angle(math::axis::x, 1.0f); // past the limit
    scene.run(1.5f, drives);
    CHECK(math::angle_between(elbow(), math::Quat{}) < 0.05f);
}

TEST_CASE("Teleporting places every part and stops all motion") {
    Scene scene{false};
    scene.run(0.5f); // falling
    CHECK(scene.world.max_speed(scene.body) > 1.0f);
    Transforms placed{};
    for (std::size_t i = 0; i < placed.size(); ++i) {
        placed[i] = scene.parts[i].transform;
        placed[i].translation.x += 5.0f;
    }
    scene.world.teleport(scene.body, placed);
    CHECK(scene.world.max_speed(scene.body) == doctest::Approx(0.0f));
    CHECK(math::approx_equal(scene.read()[ragdoll::k_head].translation, placed[ragdoll::k_head].translation, 1e-5f));
}

TEST_CASE("Contact events name the parts that touched, never two parts of one articulation") {
    Scene scene;
    bool foot_touched = false;
    for (int i = 0; i < 180; ++i) {
        scene.world.step(k_step);
        for (const physics::ContactEvent& contact : scene.world.contacts()) {
            CHECK_FALSE((contact.part_a && contact.part_b)); // only the floor is not a part
            const std::optional<physics::PartRef> part = contact.part_a ? contact.part_a : contact.part_b;
            REQUIRE(part.has_value());
            CHECK(part->articulation == scene.body);
            CHECK(scene.world.part_body(scene.body, part->part) == (contact.part_a ? contact.a : contact.b));
            foot_touched = foot_touched || part->part == ragdoll::k_left_shin || part->part == ragdoll::k_right_shin;
        }
    }
    CHECK(foot_touched);
}

TEST_CASE("A query can ignore an articulation's own parts") {
    Scene scene;
    const math::Vec3 above_head{0.0f, 4.0f, 0.0f};
    const std::optional<physics::Hit> head = scene.world.raycast(above_head, -math::axis::y, 5.0f);
    REQUIRE(head.has_value());
    CHECK(head->body == scene.world.part_body(scene.body, ragdoll::k_head));
    const std::optional<physics::Hit> ground =
        scene.world.raycast(above_head, -math::axis::y, 5.0f, {.ignore_articulation = scene.body});
    REQUIRE(ground.has_value());
    CHECK(ground->body == scene.floor);
}

TEST_CASE("Impulses on a part's body push the articulation") {
    Scene scene;
    scene.world.add_impulse(scene.world.part_body(scene.body, ragdoll::k_spine), {0.0f, 0.0f, 60.0f});
    scene.run(0.25f);
    CHECK(scene.read()[ragdoll::k_spine].translation.z > 0.1f);
}

TEST_CASE("Destroying an articulation removes its bodies; many come and go") {
    physics::World world = *physics::World::create();
    const auto parts = humanoid_parts();
    for (int round = 0; round < 3; ++round) {
        std::array<physics::ArticulationId, 4> bodies{};
        for (physics::ArticulationId& body : bodies) {
            body = *world.create_articulation({.parts = parts});
        }
        world.step(k_step);
        for (const physics::ArticulationId body : bodies) {
            world.destroy_articulation(body);
        }
        CHECK(world.body_count() == 0);
    }
    // A world destroyed with articulations still in it releases them too (ASan checks).
    static_cast<void>(*world.create_articulation({.parts = parts}));
}
