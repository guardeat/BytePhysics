#pragma once

// Characters: capsules moved by the character controller (docs/architecture.md §11). The user says how it wants to
// move; the controller says where it can: it slides along walls, steps up stairs, keeps to walkable slopes, stands on
// moving platforms and pushes dynamic bodies it walks into.
//
//   const physics::CharacterId player = *world.create_character({.position = spawn, .layer = characters});
//   // every frame, before or after the step:
//   world.move_character(player, desired_velocity, dt);
//   const physics::CharacterState state = world.character(player);

#include <bytee/math/quat.hpp>
#include <bytee/math/scalar.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/physics/ids.hpp>
#include <bytee/physics/layers.hpp>
#include <bytee/physics/shapes.hpp>

#include <optional>

namespace bytee::physics {

struct CharacterDesc {
    Capsule capsule{.radius = 0.3f, .half_height = 0.6f}; // upright; 1.8 m tall by default
    math::Vec3 position;                                  // world space: the bottom of the capsule (the feet)
    math::Quat rotation;                                  // facing, about +Y
    Layer layer;
    float max_slope = math::radians(50.0f); // the steepest walkable ground (radians, in (0, π/2))
    float step_height = 0.3f;               // stairs up to this height are stepped up (m, ≥ 0)
    float mass = 70.0f;                     // kg (> 0): how hard it pushes what it walks into
    float max_push_force = 500.0f;          // N (> 0): the most it pushes with
};

// What the character stands on.
struct Ground {
    math::Vec3 normal;          // unit, world space
    math::Vec3 velocity;        // m/s: a moving platform's velocity under the feet
    std::optional<BodyId> body; // none when standing on another character
};

struct CharacterState {
    math::Vec3 position; // the feet, world space
    math::Quat rotation;
    math::Vec3 velocity;          // m/s, what the last move achieved
    std::optional<Ground> ground; // walkable ground under the feet; none when airborne or on too steep a slope
};

} // namespace bytee::physics
