#pragma once

// Private to bytee::physics_jolt: what a World is made of on Jolt (docs/architecture.md §10).

#include "jolt.hpp"
#include "layer_filters.hpp"
#include "registry.hpp"

#include <bytee/physics/world.hpp>

#include <Jolt/Core/JobSystem.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <memory>

namespace bytee::physics::detail {

struct WorldImpl {
    JoltRegistryLease registry; // first: Jolt is initialized before the members below and released after them
    CollisionMatrix layers;
    BroadPhaseLayers broad_phase_layers;
    ObjectVsBroadPhaseFilter object_vs_broad_phase;
    ObjectPairFilter object_pairs;
    JPH::TempAllocatorImpl temp_allocator;
    std::unique_ptr<JPH::JobSystem> job_system;
    JPH::PhysicsSystem system;

    explicit WorldImpl(const WorldDesc& desc);
};

} // namespace bytee::physics::detail
