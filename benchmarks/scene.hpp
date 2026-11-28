#pragma once

// Benchmark scenes: a floor and a grid of boxes above it.

#include <bytee/physics/world.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace bytee::benchmarks {

inline constexpr float k_step = 1.0f / 60.0f;

// A static floor whose top is at y = 0.
inline physics::BodyId add_floor(physics::World& world) {
    return *world.create_body({.shape = physics::Box{.half_extents = {500.0f, 0.5f, 500.0f}},
                               .transform = {.translation = {0.0f, -0.5f, 0.0f}},
                               .motion = physics::MotionType::Static});
}

// `count` dynamic shapes in a square grid 1 m apart at `height` (spheres of radius 0.2 or boxes of 0.4 m).
inline std::vector<physics::BodyId> add_grid(physics::World& world, std::size_t count, float height, bool spheres) {
    std::vector<physics::BodyId> bodies;
    bodies.reserve(count);
    std::size_t side = 1;
    while (side * side < count) {
        ++side;
    }
    for (std::size_t i = 0; i < count; ++i) {
        const physics::Shape shape = spheres ? physics::Shape{physics::Sphere{.radius = 0.2f}}
                                             : physics::Shape{physics::Box{.half_extents = {0.2f, 0.2f, 0.2f}}};
        const float x = static_cast<float>(i % side) - 0.5f * static_cast<float>(side);
        const float z = static_cast<float>(i / side) - 0.5f * static_cast<float>(side);
        bodies.push_back(*world.create_body({.shape = shape, .transform = {.translation = {x, height, z}}}));
    }
    return bodies;
}

inline physics::WorldCapacity capacity_for(std::size_t bodies) {
    const auto count = static_cast<std::uint32_t>(bodies + 16);
    return {.bodies = count, .body_pairs = count * 8, .contact_constraints = count * 4, .contact_events = count * 2};
}

} // namespace bytee::benchmarks
