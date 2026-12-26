// Per-frame calls on the scripted implementation allocate nothing: downstream libraries can check their own
// zero-allocation frames on it.

#include "allocation/allocation_counter.hpp"
#include "support/ragdoll.hpp"

#include <bytee/physics/scripted.hpp>
#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <array>

namespace physics = bytee::physics;
namespace math = bytee::math;
using bytee::tests::allocations_of;

TEST_CASE("A scripted world's frame allocates nothing") {
    physics::World world = *physics::World::create();
    const physics::BodyId ground = *world.create_body({.motion = physics::MotionType::Static});
    const auto parts = bytee::tests::humanoid_parts();
    const physics::ArticulationId body = *world.create_articulation({.parts = parts});
    const physics::CharacterId player = *world.create_character({});
    const std::array hits{physics::Hit{.body = ground, .distance = 1.0f}};
    physics::scripted::set_ray_hits(world, hits);
    const std::array events{physics::ContactEvent{.a = ground, .b = world.part_body(body, 0)}};
    const auto drives = bytee::tests::hold(parts[0].transform);
    std::array<math::Transform, bytee::tests::ragdoll::k_parts> transforms{};
    std::array<physics::Hit, 4> all{};
    physics::scripted::set_contacts(world, events);
    CHECK(allocations_of([&] {
              for (int i = 0; i < 10; ++i) {
                  world.drive(body, drives);
                  world.move_character(player, {1.0f, 0.0f, 0.0f}, 0.1f);
                  world.step(0.1f);
                  static_cast<void>(world.contacts());
                  world.read(body, transforms);
                  static_cast<void>(world.raycast({}, -math::axis::y, 5.0f));
                  static_cast<void>(world.raycast_all({}, -math::axis::y, 5.0f, all));
              }
          }) == 0);
}
