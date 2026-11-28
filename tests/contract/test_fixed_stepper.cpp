// Contract: a FixedStepper steps any world.

#include <bytee/physics/fixed_stepper.hpp>
#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

namespace physics = bytee::physics;

TEST_CASE("A FixedStepper steps a world in fixed steps") {
    physics::World world = *physics::World::create();
    const physics::BodyId ball = *world.create_body({.gravity_scale = 0.0f});
    world.set_linear_velocity(ball, {1.0f, 0.0f, 0.0f});
    physics::FixedStepper stepper{{.step = 1.0f / 60.0f}};
    std::uint32_t steps = 0;
    for (int frame = 0; frame < 10; ++frame) {
        steps += stepper.advance(world, 1.0f / 30.0f);
    }
    CHECK(steps == 20);
}
