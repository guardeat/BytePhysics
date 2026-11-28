#pragma once

// Constraints: joints between two bodies, or a body and the world, with limits and motors (docs/architecture.md §7).
// `a` is the body the joint moves; `b` is what it hangs from (none: the world). Joint frames are given in world space
// at creation and belong to both bodies as they are then: angles and offsets are 0 in the pose the joint was created
// in, and motor targets describe a relative to b.
//
//   const physics::ConstraintId hinge = *world.create_constraint({
//       .a = door,                                     // .b none: the world
//       .joint = physics::HingeJoint{.anchor = {0.5f, 1.0f, 0.0f}, .axis = math::axis::y,
//                                    .limits = physics::Limits{.min = -1.5f, .max = 1.5f},
//                                    .motor = {.mode = physics::MotorMode::Position, .frequency = 4.0f}},
//   });
//   world.set_motor_target(hinge, 0.8f); // radians

#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/physics/ids.hpp>

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <variant>

namespace bytee::physics {

enum class MotorMode : std::uint8_t {
    Off,      // the joint moves freely within its limits
    Position, // a spring pulling toward a target position / angle / rotation
    Velocity, // driving at a target (angular) velocity
};

struct Motor {
    MotorMode mode = MotorMode::Off;
    float frequency = 2.0f; // Hz (> 0): a position motor's stiffness, independent of the bodies' masses
    float damping = 1.0f;   // damping ratio (≥ 0): 1 settles without overshooting
    float max_force = std::numeric_limits<float>::max(); // N for linear motors, N·m for angular ones (> 0)
};

// A range in radians (angular) or meters (linear): min ≤ max.
struct Limits {
    float min = 0.0f;
    float max = 0.0f;
};

// Keeps the two bodies as they are relative to each other.
struct FixedJoint {};

// Rotation about one axis; the angle is 0 as created, positive counterclockwise about the axis.
struct HingeJoint {
    math::Vec3 anchor;               // world space
    math::Vec3 axis = math::axis::y; // world space, unit
    std::optional<Limits> limits;    // radians in [-π, π]; none: turns freely
    Motor motor;                     // targets: an angle (Position) or angular velocity (Velocity)
};

// Rotation within a cone and a twist range about the cone's axis: shoulders, hips, necks.
struct SwingTwistJoint {
    math::Vec3 anchor;                     // world space
    math::Vec3 twist_axis = math::axis::y; // world space, unit: the cone's axis
    float swing = 0.5f;                    // the cone's half angle (radians, [0, π])
    Limits twist{-0.5f, 0.5f};             // radians in [-π, π]
    Motor motor;                           // target: a's rotation relative to b (Position), or angular velocity
};

// Each of the six axes (three translations, three rotations) of a frame locked, free or limited; motors on all.
struct LockedAxis {};
struct FreeAxis {};
using AxisLimit = std::variant<LockedAxis, FreeAxis, Limits>;

struct SixDofJoint {
    math::Vec3 anchor;                    // world space: the frame's origin
    math::Quat frame;                     // world space: the frame's axes
    std::array<AxisLimit, 3> translation; // along the frame's x, y, z (meters); default locked
    std::array<AxisLimit, 3> rotation;    // about the frame's x, y, z (radians); default locked
    Motor translation_motor;              // targets: an offset in the frame (Position) or a velocity
    Motor rotation_motor;                 // targets: a rotation relative to the frame (Position) or angular velocity
};

using Joint = std::variant<FixedJoint, HingeJoint, SwingTwistJoint, SixDofJoint>;

struct ConstraintDesc {
    BodyId a;                // the body the joint moves
    std::optional<BodyId> b; // what it hangs from; none: the world
    Joint joint;
};

} // namespace bytee::physics
