#pragma once

// Private to bytee::physics_fake: what a World is made of when nothing is simulated (docs/architecture.md §4). The
// fake records what it is asked to do and returns what a test scripts.

#include <bytee/physics/detail/slot_map.hpp>
#include <bytee/physics/world.hpp>

#include <cstdint>
#include <optional>
#include <vector>

namespace bytee::physics::detail {

// A body as the fake keeps it: its state changes only when told (set_*, impulses, kinematic moves at the next step).
struct FakeBody {
    math::Transform transform;
    MotionType motion = MotionType::Dynamic;
    Layer layer;
    float mass = 0.0f; // kg, dynamic bodies
    math::Vec3 linear_velocity;
    math::Vec3 angular_velocity;
    std::optional<math::Transform> kinematic_target; // reached at the next step
    bool asleep = false;
    std::uint64_t user_data = 0;
    std::uint32_t constraints = 0; // constraints holding the body
    std::optional<PartRef> part;   // the articulation part the body is, if any
};

// A constraint as the fake keeps it: its description, with motors changed as told.
struct FakeConstraint {
    ConstraintDesc desc;
};

// An articulation as the fake keeps it: its parts' bodies and the last drive it was given.
struct FakeArticulation {
    std::vector<BodyId> parts;
    std::vector<PartDrive> drives; // one per part, sized at creation
};

// A character as the fake keeps it: it moves exactly at its desired velocity, through everything, never grounded.
struct FakeCharacter {
    math::Vec3 position;
    math::Quat rotation;
    math::Vec3 velocity;
    std::optional<Ground> ground; // scripted
};

struct WorldImpl {
    math::Vec3 gravity;
    CollisionMatrix layers;
    WorldCapacity capacity;
    SlotMap<BodyTag, FakeBody> bodies{capacity.bodies};
    SlotMap<ConstraintTag, FakeConstraint> constraints{capacity.constraints};
    SlotMap<ArticulationTag, FakeArticulation> articulations{capacity.articulations};
    SlotMap<CharacterTag, FakeCharacter> characters{capacity.characters};

    // Scripted answers (fake.hpp).
    std::vector<Hit> ray_hits;        // sorted nearest first
    std::vector<Hit> shape_cast_hits; // sorted nearest first
    std::vector<BodyId> overlaps;
    std::vector<ContactEvent> pending_contacts; // reported by the next step
    std::vector<ContactEvent> contacts;         // the last step's (at most capacity.contact_events)
    std::uint32_t dropped_contacts = 0;
    std::uint64_t steps = 0;
    double seconds = 0.0;
};

// Whether a scripted answer naming `body` passes a query's filter.
[[nodiscard]] bool passes(const WorldImpl& impl, BodyId body, const QueryFilter& filter) noexcept;

} // namespace bytee::physics::detail
