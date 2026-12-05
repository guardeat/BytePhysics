#pragma once

// Private to bytee::physics_jolt: what a World is made of on Jolt (docs/architecture.md §10).

#include "contact_collector.hpp"
#include "jolt.hpp"
#include "layer_filters.hpp"
#include "records.hpp"
#include "registry.hpp"

#include <bytee/physics/world.hpp>

#include <Jolt/Core/JobSystem.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/Ragdoll/Ragdoll.h>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace bytee::physics::detail {

struct WorldImpl {
    JoltRegistryLease registry; // first: Jolt is initialized before the members below and released after them
    BroadPhaseLayers broad_phase_layers;
    ObjectVsBroadPhaseFilter object_vs_broad_phase;
    ObjectPairFilter object_pairs;
    JPH::TempAllocatorImpl temp_allocator;
    std::unique_ptr<JPH::JobSystem> job_system;
    JoltBodyIndex body_index;
    ContactCollector contacts; // before the system: it refers to the collector until it goes
    JPH::PhysicsSystem system;
    JPH::CharacterVsCharacterCollisionSimple character_collision; // before the characters: they refer to it
    JoltCore core;                  // after the system: its constraints, ragdolls and characters are released before it
    std::uint32_t bodies_added = 0; // since the broad phase was last optimized

    explicit WorldImpl(const WorldDesc& desc);
    ~WorldImpl(); // removes the articulations from the system before their ragdolls destroy their bodies
    WorldImpl(const WorldImpl&) = delete;
    WorldImpl& operator=(const WorldImpl&) = delete;

    // The interfaces for use outside a step (a world is used by one thread at a time: no locking needed).
    [[nodiscard]] JPH::BodyInterface& body_interface() noexcept { return system.GetBodyInterfaceNoLock(); }
    [[nodiscard]] const JPH::BodyInterface& body_interface() const noexcept { return system.GetBodyInterfaceNoLock(); }
    [[nodiscard]] const JPH::BodyLockInterfaceNoLock& body_locks() const noexcept {
        return system.GetBodyLockInterfaceNoLock();
    }
    [[nodiscard]] JPH::BodyID jolt_id(BodyId body) const noexcept { return core.bodies[body].engine.id; }
};

} // namespace bytee::physics::detail
