#pragma once

// Private to bytee::physics_scripted: what a World is made of when nothing is simulated (docs/architecture.md §4). It
// keeps what it is told and returns what a test scripts (scripted.hpp).

#include <bytee/physics/detail/world_core.hpp>
#include <bytee/physics/world.hpp>

#include <cstdint>
#include <optional>
#include <vector>

namespace bytee::physics::detail {

// A body as the scripted world keeps it: its state changes only when told (set_*, impulses, kinematic moves at the next
// step).
struct ScriptedBody {
    math::Transform transform;
    float mass = 0.0f; // kg, dynamic bodies
    math::Vec3 linear_velocity;
    math::Vec3 angular_velocity;
    std::optional<math::Transform> kinematic_target; // reached at the next step
    bool asleep = false;
};

// A constraint's joint, with motors changed as told.
struct ScriptedConstraint {
    Joint joint;
};

// What an articulation was told: its last drive, and how many drives and teleports it got.
struct ScriptedArticulation {
    std::vector<PartDrive> drives; // one per part, sized at creation
    std::uint32_t drive_count = 0;
    std::uint32_t teleport_count = 0;
};

// A character moves exactly at its desired velocity, through everything, standing on scripted ground.
struct ScriptedCharacter {
    math::Vec3 position;
    math::Quat rotation;
    math::Vec3 velocity;
    math::Vec3 center; // the capsule's center above the feet, where its body sits
    std::optional<Ground> ground;
};

// Meshes and convex hulls need nothing cooked in the scripted world.
struct ScriptedShapeResource {};

struct ScriptedData {
    using Body = ScriptedBody;
    using Constraint = ScriptedConstraint;
    using Articulation = ScriptedArticulation;
    using Character = ScriptedCharacter;
    using Mesh = ScriptedShapeResource;
    using ConvexHull = ScriptedShapeResource;
};

struct WorldImpl {
    WorldCore<ScriptedData> core;
    math::Vec3 gravity;

    // Scripted answers (scripted.hpp).
    std::vector<Hit> ray_hits;        // sorted nearest first
    std::vector<Hit> shape_cast_hits; // sorted nearest first
    std::vector<BodyId> overlaps;
    std::vector<ContactEvent> pending_contacts; // reported by the next step
    std::vector<ContactEvent> contacts;         // the last step's (reserved to capacity.contact_events)
    std::vector<ContactEnd> pending_ends;       // reported by the next step
    std::vector<ContactEnd> ends;               // the last step's (reserved to capacity.contact_events)
    std::uint32_t dropped_contacts = 0;
    std::uint64_t steps = 0;
    double seconds = 0.0;

    explicit WorldImpl(const WorldDesc& desc)
        : core(desc)
        , gravity(desc.gravity) {
        contacts.reserve(desc.capacity.contact_events);
        ends.reserve(desc.capacity.contact_events);
    }

    [[nodiscard]] ScriptedBody& body(BodyId id) noexcept { return core.bodies[id].engine; }
    [[nodiscard]] const ScriptedBody& body(BodyId id) const noexcept { return core.bodies[id].engine; }
};

// Whether a scripted answer naming `body` passes a query's filter.
[[nodiscard]] bool passes(const WorldImpl& impl, BodyId body, const QueryFilter& filter) noexcept;

} // namespace bytee::physics::detail
