#pragma once

// Shared pieces of test scenes: the frame length, a floor, running a world for a while.

#include <bytee/physics/world.hpp>

namespace bytee::tests {

inline constexpr float k_step = 1.0f / 60.0f;

// A static 100 m × 100 m floor whose top is at y = 0.
inline physics::BodyId add_floor(physics::World& world, physics::Layer layer = {}) {
    return *world.create_body({.shape = physics::Box{.half_extents = {50.0f, 0.5f, 50.0f}},
                               .transform = {.translation = {0.0f, -0.5f, 0.0f}},
                               .motion = physics::MotionType::Static,
                               .layer = layer});
}

// Steps the world in k_step steps for `seconds`.
inline void run(physics::World& world, float seconds) {
    for (float t = 0.0f; t < seconds - 1e-4f; t += k_step) {
        world.step(k_step);
    }
}

} // namespace bytee::tests
