#pragma once

// Collision shapes: a body's geometry in its own local frame, centered on the body's origin. Sizes are in meters and
// must be positive and finite.
//
//   .shape = physics::Sphere{.radius = 0.11f}
//   .shape = physics::Box{.half_extents = {0.5f, 0.1f, 2.0f}}
//   .shape = physics::Capsule{.radius = 0.3f, .half_height = 0.6f} // 1.8 m tall

#include <bytee/math/vec.hpp>

#include <variant>

namespace bytee::physics {

struct Sphere {
    float radius = 0.5f;
};

struct Box {
    math::Vec3 half_extents{0.5f, 0.5f, 0.5f};
};

// A cylinder along the local Y axis capped by two hemispheres: 2 × (half_height + radius) tall.
struct Capsule {
    float radius = 0.3f;
    float half_height = 0.5f; // half the length of the cylinder part
};

using Shape = std::variant<Sphere, Box, Capsule>;

// Volume in m³ (the mass of a body described by its density is density × volume).
[[nodiscard]] float volume(const Shape& shape) noexcept;

} // namespace bytee::physics
