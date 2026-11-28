#pragma once

// Internal to BytePhysics and its implementations: every rule a description or call must follow, checked once here
// and used by every implementation (so what is accepted never depends on the engine).

#include <bytee/math/transform.hpp>
#include <bytee/physics/body.hpp>
#include <bytee/physics/config.hpp>
#include <bytee/physics/error.hpp>
#include <bytee/physics/shapes.hpp>
#include <bytee/physics/world.hpp>

#include <cmath>

namespace bytee::physics::detail {

[[nodiscard]] Result<void> validate(const WorldDesc& desc);
[[nodiscard]] Result<void> validate(const Shape& shape);
// Every rule of a body description; `layers` is the world's matrix.
[[nodiscard]] Result<void> validate(const BodyDesc& desc, const CollisionMatrix& layers);
// A valid dynamic body's mass (kg): the given one, or density × volume.
[[nodiscard]] float body_mass(const BodyDesc& desc) noexcept;

[[nodiscard]] inline bool is_finite(math::Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

[[nodiscard]] inline bool is_unit(math::Quat q) noexcept {
    return std::abs(math::length_squared(q) - 1.0f) < 1e-3f;
}

// Finite, with a unit rotation and unit scale (bodies do not scale).
[[nodiscard]] inline bool is_valid_transform(const math::Transform& t) noexcept {
    return is_finite(t.translation) && std::isfinite(t.rotation.w) && is_finite(t.rotation.xyz()) &&
           is_unit(t.rotation) && t.scale == math::Vec3{1.0f, 1.0f, 1.0f};
}

inline void assert_transform(const math::Transform& transform) noexcept {
    BYTEE_PHYSICS_ASSERT(is_valid_transform(transform),
                         "transform ({}, {}, {}) is not finite with a unit rotation and unit scale",
                         transform.translation.x, transform.translation.y, transform.translation.z);
}

inline void assert_query(math::Vec3 origin, math::Vec3 direction, float max_distance) noexcept {
    BYTEE_PHYSICS_ASSERT(is_finite(origin) && std::abs(math::length_squared(direction) - 1.0f) < 1e-3f &&
                             max_distance > 0.0f && std::isfinite(max_distance),
                         "query from ({}, {}, {}): the direction must be unit length and the distance {} positive",
                         origin.x, origin.y, origin.z, max_distance);
}

inline void assert_query_shape(const Shape& shape) noexcept {
    BYTEE_PHYSICS_ASSERT(validate(shape).has_value(), "query shape: {}", validate(shape).error().message);
}

inline void assert_step(float seconds) noexcept {
    BYTEE_PHYSICS_ASSERT(seconds > 0.0f && std::isfinite(seconds), "step of {} s: must be positive", seconds);
}

inline void assert_gravity(math::Vec3 gravity) noexcept {
    BYTEE_PHYSICS_ASSERT(is_finite(gravity), "gravity ({}, {}, {}) is not finite", gravity.x, gravity.y, gravity.z);
}

} // namespace bytee::physics::detail
