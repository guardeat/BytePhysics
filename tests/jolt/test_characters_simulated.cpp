// Jolt: the character controller — standing, falling, walking, walls, stairs, slopes, platforms, pushing, jumping.

#include "support/scene.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

namespace physics = bytee::physics;
namespace math = bytee::math;

using bytee::tests::k_step;

namespace {

struct Scene {
    physics::World world = *physics::World::create();
    physics::BodyId floor = box({0.0f, -0.5f, 0.0f}, {50.0f, 0.5f, 50.0f});
    physics::CharacterId player = *world.create_character({});

    physics::BodyId box(math::Vec3 center, math::Vec3 half_extents, math::Quat rotation = {}) {
        return *world.create_body({.shape = physics::Box{.half_extents = half_extents},
                                   .transform = {.translation = center, .rotation = rotation},
                                   .motion = physics::MotionType::Static});
    }
    // Moves the character at `velocity` for `seconds`, stepping the world after each move.
    void walk(math::Vec3 velocity, float seconds) {
        for (float t = 0.0f; t < seconds - 1e-4f; t += k_step) {
            world.move_character(player, velocity, k_step);
            world.step(k_step);
        }
    }
    physics::CharacterState state() const { return world.character(player); }
};

} // namespace

TEST_CASE("A character stands on the floor") {
    Scene scene;
    scene.walk({}, 0.5f);
    const physics::CharacterState state = scene.state();
    REQUIRE(state.ground.has_value());
    CHECK(state.ground->body == scene.floor);
    CHECK(math::approx_equal(state.ground->normal, math::axis::y, 1e-3f));
    CHECK(state.position.y == doctest::Approx(0.0f).epsilon(0.01));
}

TEST_CASE("A character falls under gravity and lands") {
    Scene scene;
    scene.world.set_character_transform(scene.player, {0.0f, 3.0f, 0.0f}, math::Quat{});
    scene.walk({}, 0.3f);
    CHECK_FALSE(scene.state().ground.has_value());
    CHECK(scene.state().velocity.y < -2.0f);
    scene.walk({}, 1.5f);
    REQUIRE(scene.state().ground.has_value());
    CHECK(scene.state().position.y == doctest::Approx(0.0f).epsilon(0.01));
}

TEST_CASE("A character walks at its desired velocity") {
    Scene scene;
    scene.walk({}, 0.2f);
    scene.walk({2.0f, 0.0f, 0.0f}, 1.0f);
    CHECK(scene.state().position.x == doctest::Approx(2.0f + 0.0f).epsilon(0.05));
    CHECK(scene.state().velocity.x == doctest::Approx(2.0f).epsilon(0.02));
}

TEST_CASE("A wall stops a character; walking at it diagonally slides along it") {
    Scene scene;
    scene.box({2.0f, 1.0f, 0.0f}, {0.1f, 1.0f, 10.0f}); // a wall at x = 1.9 .. 2.1
    scene.walk({3.0f, 0.0f, 0.0f}, 2.0f);
    CHECK(scene.state().position.x == doctest::Approx(1.9f - 0.3f).epsilon(0.02)); // the capsule's radius from it
    scene.walk({3.0f, 0.0f, 3.0f}, 1.0f);
    CHECK(scene.state().position.x < 1.62f);
    CHECK(scene.state().position.z > 2.5f);
}

TEST_CASE("A character steps up low steps, not high ones") {
    Scene scene;
    scene.box({2.0f, 0.1f, 0.0f}, {0.5f, 0.1f, 1.0f}); // a 0.2 m step, x in [1.5, 2.5]
    scene.box({2.0f, 0.3f, 4.0f}, {0.5f, 0.3f, 1.0f}); // a 0.6 m ledge, z in [3, 5]
    scene.walk({2.0f, 0.0f, 0.0f}, 1.0f);
    CHECK(scene.state().position.y == doctest::Approx(0.2f).epsilon(0.03));
    scene.world.set_character_transform(scene.player, {2.0f, 0.0f, 1.5f}, math::Quat{});
    scene.walk({0.0f, 0.0f, 2.0f}, 1.5f);
    CHECK(scene.state().position.y < 0.05f);
    CHECK(scene.state().position.z < 3.0f - 0.25f);
}

TEST_CASE("A character walks up gentle slopes, not steep ones") {
    const auto climb = [](float slope) {
        Scene scene;
        // A long ramp rising along +X from x = 1.
        const float half_length = 5.0f;
        const math::Quat tilt = math::from_axis_angle(math::axis::z, slope);
        const math::Vec3 center = math::Vec3{1.0f, 0.0f, 0.0f} + tilt * math::Vec3{half_length, -0.05f, 0.0f};
        scene.box(center, {half_length, 0.05f, 2.0f}, tilt);
        scene.walk({2.0f, 0.0f, 0.0f}, 2.5f);
        return scene.state().position.y;
    };
    CHECK(climb(math::radians(25.0f)) > 1.0f);
    CHECK(climb(math::radians(65.0f)) < 0.4f);
}

TEST_CASE("A character rides a moving platform") {
    Scene scene;
    const physics::BodyId platform =
        *scene.world.create_body({.shape = physics::Box{.half_extents = {1.0f, 0.1f, 1.0f}},
                                  .transform = {.translation = {0.0f, 1.0f, 0.0f}},
                                  .motion = physics::MotionType::Kinematic});
    scene.world.set_character_transform(scene.player, {0.0f, 1.1f, 0.0f}, math::Quat{});
    math::Vec3 at{0.0f, 1.0f, 0.0f};
    for (int i = 0; i < 60; ++i) {
        at.x += 1.0f * k_step;
        scene.world.move_kinematic(platform, {.translation = at}, k_step);
        scene.world.move_character(scene.player, {}, k_step);
        scene.world.step(k_step);
    }
    const physics::CharacterState state = scene.state();
    REQUIRE(state.ground.has_value());
    CHECK(state.ground->body == platform);
    CHECK(state.position.x == doctest::Approx(1.0f).epsilon(0.1));
}

TEST_CASE("A character pushes a dynamic box it walks into") {
    Scene scene;
    const physics::BodyId crate = *scene.world.create_body({.shape = physics::Box{.half_extents = {0.3f, 0.3f, 0.3f}},
                                                            .transform = {.translation = {1.5f, 0.3f, 0.0f}},
                                                            .mass = 10.0f});
    scene.walk({1.5f, 0.0f, 0.0f}, 2.0f);
    CHECK(scene.world.transform(crate).translation.x > 2.0f);
}

TEST_CASE("A character jumps from the ground, not from the air") {
    Scene scene;
    scene.walk({}, 0.2f);
    float peak = 0.0f;
    for (int i = 0; i < 60; ++i) {
        scene.world.move_character(scene.player, {0.0f, 5.0f, 0.0f}, k_step); // holding jump
        scene.world.step(k_step);
        peak = std::max(peak, scene.state().position.y);
    }
    // v² / 2g = 1.27 m: one jump, not a climb into the sky.
    CHECK(peak == doctest::Approx(25.0f / (2.0f * 9.81f)).epsilon(0.1));
}

TEST_CASE("Characters do not walk through each other") {
    Scene scene;
    const physics::CharacterId other = *scene.world.create_character({.position = {2.0f, 0.0f, 0.0f}});
    for (int i = 0; i < 120; ++i) {
        scene.world.move_character(scene.player, {2.0f, 0.0f, 0.0f}, k_step);
        scene.world.move_character(other, {}, k_step);
        scene.world.step(k_step);
    }
    const float gap = scene.world.character(other).position.x - scene.state().position.x;
    CHECK(gap > 0.55f); // two radii, give or take the padding
}
