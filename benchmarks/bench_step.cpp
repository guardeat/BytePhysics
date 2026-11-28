// Stepping: a field of boxes falling and landing (lifted again before every run, so none is asleep).

#include "scene.hpp"
#include "suites.hpp"

namespace bytee::benchmarks {

void run_step(Harness& harness) {
    const std::size_t count = harness.size(2000, 200);
    for (const std::uint32_t threads : {0u, 4u}) {
        physics::World world = *physics::World::create({.capacity = capacity_for(count), .threads = threads});
        add_floor(world);
        const std::vector<physics::BodyId> boxes = add_grid(world, count, 0.5f, false);
        world.step(k_step);
        constexpr std::size_t k_steps = 30;
        harness.measure(threads == 0 ? "step, boxes landing (1 thread)" : "step, boxes landing (4 threads)",
                        count * k_steps, "body", [&] {
                            for (const physics::BodyId box : boxes) {
                                math::Transform where = world.transform(box);
                                where.translation.y = 1.0f;
                                world.set_transform(box, where);
                                world.set_linear_velocity(box, {});
                            }
                            for (std::size_t i = 0; i < k_steps; ++i) {
                                world.step(k_step);
                            }
                            return world.transform(boxes.front()).translation.y;
                        });
    }
}

} // namespace bytee::benchmarks
