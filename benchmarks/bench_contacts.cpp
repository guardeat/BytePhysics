// Contact collection: many balls hitting the floor in the same step, timed per event (step included).

#include "scene.hpp"
#include "suites.hpp"

namespace bytee::benchmarks {

void run_contacts(Harness& harness) {
    const std::size_t count = harness.size(2000, 200);
    physics::World world = *physics::World::create({.capacity = capacity_for(count)});
    add_floor(world);
    const std::vector<physics::BodyId> balls = add_grid(world, count, 0.21f, true);
    // Every ball touches the floor in the measured step: placed just above it again before each run.
    harness.measure("step reporting contacts", count, "event", [&] {
        for (std::size_t i = 0; i < balls.size(); ++i) {
            math::Transform where = world.transform(balls[i]);
            where.translation.y = 0.205f;
            world.set_transform(balls[i], where);
            world.set_linear_velocity(balls[i], {0.0f, -1.0f, 0.0f});
        }
        world.step(k_step);
        float checksum = 0.0f;
        for (const physics::ContactEvent& contact : world.contacts()) {
            checksum += contact.closing_speed;
        }
        return checksum;
    });
}

} // namespace bytee::benchmarks
