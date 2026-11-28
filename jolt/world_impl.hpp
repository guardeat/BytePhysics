#pragma once

// Private to bytee::physics_jolt: what a World is made of on Jolt (docs/architecture.md §10).

#include "contact_collector.hpp"
#include "jolt.hpp"
#include "layer_filters.hpp"
#include "registry.hpp"

#include <bytee/physics/detail/slot_map.hpp>
#include <bytee/physics/world.hpp>

#include <Jolt/Core/JobSystem.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <cstdint>
#include <memory>
#include <optional>

namespace bytee::physics::detail {

struct JoltBody {
    JPH::BodyID id;
    std::uint64_t user_data = 0;
    std::uint32_t constraints = 0; // constraints holding the body (it cannot be destroyed while any do)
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

struct WorldImpl {
    JoltRegistryLease registry; // first: Jolt is initialized before the members below and released after them
    CollisionMatrix layers;
    BroadPhaseLayers broad_phase_layers;
    ObjectVsBroadPhaseFilter object_vs_broad_phase;
    ObjectPairFilter object_pairs;
    JPH::TempAllocatorImpl temp_allocator;
    std::unique_ptr<JPH::JobSystem> job_system;
    ContactCollector contacts; // before the system: it refers to the collector until it goes
    JPH::PhysicsSystem system;
    SlotMap<BodyTag, JoltBody> bodies;
    SlotMap<ConstraintTag, JoltConstraint> constraints; // after the system: released before it
    std::uint32_t bodies_added = 0;                     // since the broad phase was last optimized

    // The interfaces for use outside a step (a world is used by one thread at a time: no locking needed).
    [[nodiscard]] JPH::BodyInterface& body_interface() noexcept { return system.GetBodyInterfaceNoLock(); }
    [[nodiscard]] const JPH::BodyInterface& body_interface() const noexcept { return system.GetBodyInterfaceNoLock(); }
    [[nodiscard]] const JPH::BodyLockInterfaceNoLock& body_locks() const noexcept {
        return system.GetBodyLockInterfaceNoLock();
    }
    [[nodiscard]] JPH::BodyID jolt_id(BodyId body) const noexcept { return bodies[body].id; }

    explicit WorldImpl(const WorldDesc& desc);
};

} // namespace bytee::physics::detail
