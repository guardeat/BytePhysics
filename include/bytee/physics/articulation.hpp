#pragma once

// Articulations: bodies joined in a tree, created, driven and read as one unit — a ragdoll (docs/architecture.md §8).
// Every frame a physical character makes one drive() call before the step and one read() call after it, whole
// articulations at a time.
//
//   const physics::ArticulationId body = *world.create_articulation({.parts = parts, .layer = characters});
//   world.drive(body, part_drives); // span<const PartDrive>, one per part
//   world.step(dt);
//   world.read(body, part_transforms); // span<math::Transform>, one per part

#include <bytee/math/transform.hpp>
#include <bytee/physics/body.hpp>
#include <bytee/physics/constraint.hpp>
#include <bytee/physics/layers.hpp>
#include <bytee/physics/shapes.hpp>

#include <cstdint>
#include <optional>
#include <span>
#include <variant>

namespace bytee::physics {

// How a part may rotate relative to its parent, about its own origin (the joint); axes in the part's frame. The
// creation pose is the joint's zero.
struct SwingTwistLimits {
    math::Vec3 twist_axis = math::axis::y; // unit: the cone's axis (along the bone)
    float swing = 0.5f;                    // the cone's half angle (radians, [0, π])
    Limits twist{-0.5f, 0.5f};             // radians in [-π, π]
};

struct HingeLimits {
    math::Vec3 axis = math::axis::x; // unit
    Limits limits{-1.0f, 1.0f};      // radians in [-π, π]
};

using PartJoint = std::variant<SwingTwistLimits, HingeLimits>;

struct PartDesc {
    math::Transform transform;           // world space: the part's frame, whose origin is its joint (unit scale)
    Shape shape;                         // collision geometry, placed by shape_offset
    math::Transform shape_offset;        // the shape's pose in the part's frame (unit scale)
    float mass = 1.0f;                   // kg (> 0); an implementation may even out extreme ratios between parts
                                         // for a stable simulation (Jolt does)
    std::optional<std::uint32_t> parent; // an earlier part; none for the root (part 0 only)
    PartJoint joint;                     // ignored for the root
};

// The springs every part's motor uses at full strength.
struct PartSprings {
    float frequency = 8.0f; // Hz (> 0), mass-independent
    float damping = 1.0f;   // damping ratio (≥ 0)
};

struct ArticulationDesc {
    std::span<const PartDesc> parts; // parents first; viewed during creation only
    Layer layer;                     // a part never collides with its parent or children
    Material material;
    PartSprings springs;
};

// Where a part's motor pulls it, and how hard. The root is anchored to the world by a six-DOF joint whose motors
// pull it to its target; every other part's joint pulls its rotation relative to its parent.
struct PartDrive {
    // The root: its world transform. Other parts: their rotation relative to the parent part (the translation is
    // ignored: joints keep parts together).
    math::Transform target;
    float strength = 0.0f; // [0, 1]: springs.frequency × strength; 0 turns the motor off (the part goes limp)
};

// A body that is a part of an articulation (contact events name them).
struct PartRef {
    ArticulationId articulation;
    std::uint32_t part = 0;

    friend constexpr bool operator==(const PartRef&, const PartRef&) noexcept = default;
};

} // namespace bytee::physics
