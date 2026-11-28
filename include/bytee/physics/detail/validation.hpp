#pragma once

// Internal to BytePhysics and its implementations: every rule a description or call must follow, checked once here
// and used by every implementation (so what is accepted never depends on the engine).

#include <bytee/physics/config.hpp>
#include <bytee/physics/error.hpp>
#include <bytee/physics/world.hpp>

#include <cmath>

namespace bytee::physics::detail {

[[nodiscard]] Result<void> validate(const WorldDesc& desc);

[[nodiscard]] inline bool is_finite(math::Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline void assert_step(float seconds) noexcept {
    BYTEE_PHYSICS_ASSERT(seconds > 0.0f && std::isfinite(seconds), "step of {} s: must be positive", seconds);
}

inline void assert_gravity(math::Vec3 gravity) noexcept {
    BYTEE_PHYSICS_ASSERT(is_finite(gravity), "gravity ({}, {}, {}) is not finite", gravity.x, gravity.y, gravity.z);
}

} // namespace bytee::physics::detail
