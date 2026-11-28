// Queries against a field of resting boxes.

#include "scene.hpp"
#include "suites.hpp"

#include <array>

namespace bytee::benchmarks {

void run_queries(Harness& harness) {
    const std::size_t count = harness.size(2000, 200);
    physics::World world = *physics::World::create({.capacity = capacity_for(count)});
    add_floor(world);
    static_cast<void>(add_grid(world, count, 0.2f, false));
    world.step(k_step);
    const std::size_t queries = harness.size(10'000, 1'000);
    const auto origin = [](std::size_t i) {
        return math::Vec3{static_cast<float>(i % 40) - 20.0f, 5.0f, static_cast<float>((i / 40) % 40) - 20.0f};
    };
    harness.measure("raycast (nearest)", queries, "query", [&] {
        float checksum = 0.0f;
        for (std::size_t i = 0; i < queries; ++i) {
            if (const std::optional<physics::Hit> hit = world.raycast(origin(i), -math::axis::y, 10.0f)) {
                checksum += hit->distance;
            }
        }
        return checksum;
    });
    std::array<physics::Hit, 8> hits{};
    harness.measure("raycast_all (8, horizontal)", queries, "query", [&] {
        float checksum = 0.0f;
        for (std::size_t i = 0; i < queries; ++i) {
            const math::Vec3 from{-30.0f, 0.2f, static_cast<float>(i % 40) - 20.0f};
            checksum += static_cast<float>(world.raycast_all(from, math::axis::x, 60.0f, hits));
        }
        return checksum;
    });
    harness.measure("shape_cast (capsule, down)", queries, "query", [&] {
        float checksum = 0.0f;
        for (std::size_t i = 0; i < queries; ++i) {
            if (const std::optional<physics::Hit> hit =
                    world.shape_cast(physics::Capsule{}, {.translation = origin(i)}, -math::axis::y, 10.0f)) {
                checksum += hit->distance;
            }
        }
        return checksum;
    });
    std::array<physics::BodyId, 32> bodies{};
    harness.measure("overlap (1 m sphere)", queries, "query", [&] {
        float checksum = 0.0f;
        for (std::size_t i = 0; i < queries; ++i) {
            math::Vec3 at = origin(i);
            at.y = 0.2f;
            checksum += static_cast<float>(world.overlap(physics::Sphere{.radius = 1.0f}, {.translation = at}, bodies));
        }
        return checksum;
    });
}

} // namespace bytee::benchmarks
