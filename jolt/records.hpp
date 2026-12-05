#pragma once

// Private to bytee::physics_jolt: what a Jolt world keeps per body, constraint, articulation and character, in the
// `engine` field of its WorldCore records.

#include "jolt.hpp"

#include <bytee/physics/articulation.hpp>
#include <bytee/physics/detail/world_core.hpp>
#include <bytee/physics/ids.hpp>
#include <bytee/physics/layers.hpp>

#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/CollisionGroup.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace bytee::physics::detail {

struct JoltBody {
    JPH::BodyID id;
};

struct JoltConstraint {
    JPH::Ref<JPH::TwoBodyConstraint> constraint;
};

// A Jolt body's user data is the BodyId it belongs to, so contacts and queries map Jolt bodies back to ids.
[[nodiscard]] constexpr std::uint64_t pack(BodyId body) noexcept {
    return std::uint64_t{body.index()} | (std::uint64_t{body.generation()} << 32u);
}
[[nodiscard]] constexpr BodyId unpack_body(std::uint64_t user_data) noexcept {
    return BodyId{static_cast<std::uint32_t>(user_data), static_cast<std::uint32_t>(user_data >> 32u)};
}

// An articulation in Jolt: a Jolt ragdoll whose root is anchored to the world by a six-DOF constraint.
// An articulation's Jolt collision group id (Jolt filters a ragdoll's parent / child pairs by it, so it must be unique
// in the system): its root body's Jolt id, unique among living bodies.
[[nodiscard]] inline JPH::CollisionGroup::GroupID collision_group(JPH::BodyID root) noexcept {
    return root.GetIndexAndSequenceNumber();
}

struct JoltArticulation {
    JPH::Ref<JPH::RagdollSettings> settings;
    JPH::Ref<JPH::Ragdoll> ragdoll;
    // The root's drive: motors pull it toward its target. The constraint frame is the root's world transform at
    // creation, so targets are offsets from it.
    JPH::Ref<JPH::SixDOFConstraint> anchor;
    math::Transform anchor_frame;
    std::vector<JPH::TwoBodyConstraint*> joints; // part i's joint to its parent at i - 1 (owned by the ragdoll)
    PartSprings springs;
};

struct JoltCharacter {
    JPH::Ref<JPH::CharacterVirtual> character;
    float step_height = 0.0f;
};

// Every living Jolt body's BodyId, by Jolt body index, for when Jolt names only a body's id (contact ends). Entries
// keep the full Jolt id (index and sequence number), so a reused slot never answers for the body that left it.
class JoltBodyIndex {
private:
    struct Entry {
        JPH::BodyID jolt;
        BodyId body;
    };
    std::vector<Entry> entries_; // by Jolt body index; sized to the world's body capacity

public:
    explicit JoltBodyIndex(std::uint32_t capacity)
        : entries_(capacity) {}

    void add(JPH::BodyID jolt, BodyId body) noexcept { entries_[jolt.GetIndex()] = {.jolt = jolt, .body = body}; }
    void remove(JPH::BodyID jolt) noexcept { entries_[jolt.GetIndex()] = {}; }
    [[nodiscard]] std::optional<BodyId> find(JPH::BodyID jolt) const noexcept {
        if (jolt.IsInvalid() || jolt.GetIndex() >= entries_.size() || entries_[jolt.GetIndex()].jolt != jolt) {
            return std::nullopt;
        }
        return entries_[jolt.GetIndex()].body;
    }
};

// A cooked mesh or convex hull, shared by the bodies using it.
struct JoltShapeResource {
    JPH::Ref<JPH::Shape> shape;
};

// What a Jolt world keeps per body, constraint, articulation, character, mesh and convex hull (in WorldCore records).
struct JoltData {
    using Body = JoltBody;
    using Constraint = JoltConstraint;
    using Articulation = JoltArticulation;
    using Character = JoltCharacter;
    using Mesh = JoltShapeResource;
    using ConvexHull = JoltShapeResource;
};

using JoltCore = WorldCore<JoltData>;

} // namespace bytee::physics::detail
