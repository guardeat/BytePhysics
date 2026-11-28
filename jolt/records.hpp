#pragma once

// Private to bytee::physics_jolt: what a world keeps per body, constraint and articulation (in its SlotMaps).

#include "jolt.hpp"

#include <bytee/physics/articulation.hpp>
#include <bytee/physics/ids.hpp>
#include <bytee/physics/layers.hpp>

#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/CollisionGroup.h>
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
    std::uint64_t user_data = 0;
    std::uint32_t constraints = 0; // constraints holding the body (it cannot be destroyed while any do)
    std::optional<PartRef> part;   // the articulation part the body is, if any
};

struct JoltConstraint {
    JPH::Ref<JPH::TwoBodyConstraint> constraint;
    std::size_t kind = 0; // the joint's index in Joint
    BodyId a;
    std::optional<BodyId> b;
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
    std::vector<BodyId> parts;                   // the parts' bodies, by part index
    std::vector<JPH::TwoBodyConstraint*> joints; // part i's joint to its parent at i - 1 (owned by the ragdoll)
    PartSprings springs;
};

struct JoltCharacter {
    JPH::Ref<JPH::CharacterVirtual> character;
    Layer layer;
    float step_height = 0.0f;
};

} // namespace bytee::physics::detail
