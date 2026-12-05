#pragma once

// Rigid bodies: a shape, a motion type, mass and surface properties (docs/architecture.md §6).
//
//   const physics::BodyId ball = *world.create_body({
//       .shape = physics::Sphere{.radius = 0.11f},
//       .transform = {.translation = {0.0f, 1.5f, 0.0f}},
//       .layer = props,
//       .mass = 0.45f,
//       .material = {.friction = 0.6f, .restitution = 0.6f},
//       .linear_velocity = {0.0f, 2.0f, 12.0f},
//   });

#include <bytee/math/transform.hpp>
#include <bytee/physics/layers.hpp>
#include <bytee/physics/shapes.hpp>

#include <cstdint>
#include <optional>

namespace bytee::physics {

enum class MotionType : std::uint8_t {
    Static,    // never moves (scenery)
    Kinematic, // moved by the user (World::move_kinematic), pushes dynamic bodies, is not pushed
    Dynamic,   // moved by the simulation
};

struct Material {
    float friction = 0.5f;    // ≥ 0; a touching pair uses the geometric mean of both bodies' values
    float restitution = 0.0f; // [0, 1]: 0 does not bounce, 1 bounces back at full speed (a pair uses the larger value)
};

struct BodyDesc {
    Shape shape;
    math::Transform transform; // world space, unit scale (shapes carry their size)
    MotionType motion = MotionType::Dynamic;
    Layer layer;
    std::optional<float> mass; // kg (> 0); none: density × the shape's volume. Ignored unless dynamic
    float density = 1000.0f;   // kg/m³ (> 0), used when `mass` is none
    Material material;
    float linear_damping = 0.05f;  // 1/s (≥ 0): velocity lost over time, as air drag
    float angular_damping = 0.05f; // 1/s (≥ 0)
    float gravity_scale = 1.0f;    // how much of the world's gravity the body feels
    math::Vec3 linear_velocity;    // m/s, world space; zero for static bodies
    math::Vec3 angular_velocity;   // rad/s, world space; zero for static bodies
    bool continuous = false;       // continuous collision: fast, small bodies (balls, bullets) never tunnel
    bool allow_sleeping = true;    // a body at rest sleeps (costs nothing) until touched or woken
    bool sensor = false;           // a trigger volume: reports the moving bodies it touches, never pushes them
    std::uint64_t user_data = 0;   // the user's own value, returned by World::user_data
};

} // namespace bytee::physics
