// Per-frame calls on Jolt allocate nothing (CLAUDE.md, performance rules): stepping, contacts, queries, body calls,
// articulation drive / read, character moves. Each scene is warmed up first (Jolt sizes some internal arrays on first
// use); afterwards a frame must not allocate — with one documented exception inside Jolt: its broad phase rebuilds
// the part of its tree that moving bodies changed during a step, allocating its node list through Jolt's allocator
// (QuadTree::UpdatePrepare; architecture §10). Both kinds are counted separately.

#include "allocation/allocation_counter.hpp"
#include "allocation/jolt_hooks.hpp"
#include "support/loops.hpp"
#include "support/ragdoll.hpp"
#include "support/resources.hpp"
#include "support/scene.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <array>
#include <vector>

namespace physics = bytee::physics;
namespace math = bytee::math;
using bytee::tests::allocations_of;
using bytee::tests::jolt_allocations_of;

using bytee::tests::k_step;

namespace {

// Falling and resting boxes on a floor, a humanoid and a character: contacts, sleeping and waking every frame.
struct Scene {
    physics::World world = *physics::World::create();
    physics::BodyId floor = *world.create_body({.shape = physics::Box{.half_extents = {50.0f, 0.5f, 50.0f}},
                                                .transform = {.translation = {0.0f, -0.5f, 0.0f}},
                                                .motion = physics::MotionType::Static});
    std::vector<physics::BodyId> boxes;
    std::array<physics::PartDesc, bytee::tests::ragdoll::k_parts> parts =
        bytee::tests::humanoid_parts({5.0f, 1.0f, 0.0f});
    physics::ArticulationId body = *world.create_articulation({.parts = parts});
    std::array<physics::PartDrive, bytee::tests::ragdoll::k_parts> drives = bytee::tests::hold(parts[0].transform);
    std::array<math::Transform, bytee::tests::ragdoll::k_parts> transforms{};
    physics::CharacterId player = *world.create_character({.position = {-5.0f, 0.0f, 0.0f}});

    Scene() {
        bytee::tests::count_jolt_allocations();
        for (int i = 0; i < 100; ++i) {
            boxes.push_back(
                *world.create_body({.shape = physics::Box{.half_extents = {0.2f, 0.2f, 0.2f}},
                                    .transform = {.translation = {static_cast<float>(i % 10) - 5.0f,
                                                                  1.0f + 0.5f * static_cast<float>(i / 10), 3.0f}}}));
        }
        for (int i = 0; i < 120; ++i) {
            frame();
        }
    }

    void frame() {
        world.drive(body, drives);
        world.move_character(player, {1.0f, 0.0f, 0.0f}, k_step);
        world.step(k_step);
        world.read(body, transforms);
    }
};

} // namespace

TEST_CASE("Counting sees allocations") {
    // The allocation escapes into `kept`: an optimizer may remove a new / delete pair whose memory is never observed,
    // which would hide the replacement instead of testing it.
    std::vector<int> kept;
    CHECK(allocations_of([&kept] { kept.resize(4); }) == 1);
    CHECK(kept.size() == 4);
}

TEST_CASE("A frame allocates nothing but Jolt's broad-phase update") {
    Scene scene;
    constexpr int k_frames = 30;
    std::size_t jolt = 0;
    CHECK(allocations_of([&] {
              jolt = jolt_allocations_of([&scene] {
                  for (int i = 0; i < k_frames; ++i) {
                      scene.frame();
                      static_cast<void>(scene.world.contacts());
                  }
              });
          }) == 0);
    CHECK(jolt <= 2 * k_frames); // the broad phase's node list: at most one per tree (static, moving) per step

    // Everything but the step allocates nothing at all.
    CHECK(jolt_allocations_of([&scene] {
              scene.world.drive(scene.body, scene.drives);
              scene.world.move_character(scene.player, {1.0f, 0.0f, 0.0f}, k_step);
              scene.world.read(scene.body, scene.transforms);
          }) == 0);
}

TEST_CASE("Body calls allocate nothing") {
    Scene scene;
    const physics::BodyId box = scene.boxes[42];
    const auto calls = [&] {
        const math::Transform where = scene.world.transform(box);
        scene.world.set_transform(box, where);
        scene.world.set_linear_velocity(box, {0.0f, 1.0f, 0.0f});
        scene.world.add_impulse(box, {1.0f, 0.0f, 0.0f});
        scene.world.add_impulse(box, {1.0f, 0.0f, 0.0f}, where.translation);
        scene.world.add_force(box, {0.0f, 10.0f, 0.0f});
        scene.world.wake(box);
        static_cast<void>(scene.world.is_asleep(box));
        static_cast<void>(scene.world.mass(box));
    };
    CHECK(allocations_of(calls) == 0);
    CHECK(jolt_allocations_of(calls) == 0);
}

TEST_CASE("Queries allocate nothing") {
    Scene scene;
    std::array<physics::Hit, 8> hits{};
    std::array<physics::BodyId, 16> bodies{};
    const std::array ignored{scene.floor};
    const auto corners = bytee::tests::cube_points(0.3f);
    const physics::ConvexHullId hull = *scene.world.create_convex_hull({.points = corners});
    const auto queries = [&] {
        static_cast<void>(scene.world.shape_cast(physics::ConvexHull{hull}, {.translation = {0.0f, 5.0f, 3.0f}},
                                                 -math::axis::y, 10.0f));
        static_cast<void>(scene.world.raycast({0.0f, 5.0f, 3.0f}, -math::axis::y, 10.0f));
        static_cast<void>(scene.world.raycast_all({-6.0f, 1.0f, 3.0f}, math::axis::x, 20.0f, hits));
        static_cast<void>(scene.world.raycast({5.0f, 5.0f, 0.0f}, -math::axis::y, 10.0f,
                                              {.ignore = ignored, .ignore_articulation = scene.body}));
        static_cast<void>(
            scene.world.shape_cast(physics::Capsule{}, {.translation = {0.0f, 5.0f, 3.0f}}, -math::axis::y, 10.0f));
        static_cast<void>(scene.world.overlap(physics::Box{.half_extents = {6.0f, 2.0f, 1.0f}},
                                              {.translation = {0.0f, 1.0f, 3.0f}}, bodies));
    };
    CHECK(allocations_of(queries) == 0);
    CHECK(jolt_allocations_of(queries) == 0);
}

TEST_CASE("Sharing a step's work allocates nothing either") {
    bytee::tests::SerialLoops jobs; // on this thread alone: the counters are per thread
    physics::World world = *physics::World::create();
    bytee::tests::count_jolt_allocations();
    for (int i = 0; i < 1000; ++i) { // enough to be worth several threads
        static_cast<void>(world.create_body({.transform = {.translation = {2.0f * static_cast<float>(i % 32), 100.0f,
                                                                           2.0f * static_cast<float>(i / 32)}}}));
    }
    world.step(k_step, jobs);
    constexpr int k_steps = 30;
    std::size_t jolt = 0;
    CHECK(allocations_of([&] {
              jolt = jolt_allocations_of([&] {
                  for (int i = 0; i < k_steps; ++i) {
                      world.step(k_step, jobs);
                  }
              });
          }) == 0);
    CHECK(jolt <= 2 * k_steps); // the broad phase's node lists, as above
}
