// The Jolt engine: the world itself — creation, stepping, gravity, contact events.

#include "engine.hpp"
#include "world_impl.hpp"

#include <bytee/physics/config.hpp>

#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <algorithm>
#include <cmath>
#include <utility>

namespace bytee::physics::detail {

namespace {

// Scratch memory for one step: Jolt's needs grow with the bodies and touching pairs a step handles.
std::size_t temp_memory_bytes(const WorldCapacity& capacity) noexcept {
    constexpr std::size_t k_minimum = 16u * 1024u * 1024u;
    constexpr std::size_t k_per_item = 1024u;
    return std::max(k_minimum, (std::size_t{capacity.bodies} + capacity.contact_constraints) * k_per_item);
}

std::unique_ptr<JPH::JobSystem> make_job_system(std::uint32_t threads) {
    if (threads == 0) {
        return std::make_unique<JPH::JobSystemSingleThreaded>(JPH::cMaxPhysicsJobs);
    }
    return std::make_unique<JPH::JobSystemThreadPool>(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers,
                                                      static_cast<int>(threads));
}

// Jolt's collision detection is tuned for steps up to 1/60 s; longer steps are split into collision sub-steps.
int collision_steps(float seconds) noexcept {
    constexpr float k_max_collision_step = 1.0f / 60.0f;
    return std::max(1, static_cast<int>(std::ceil(seconds / k_max_collision_step - 1e-3f)));
}

} // namespace

WorldImpl::WorldImpl(const WorldDesc& desc)
    : object_pairs(desc.layers)
    , temp_allocator(temp_memory_bytes(desc.capacity))
    , job_system(make_job_system(desc.threads))
    , body_index(desc.capacity.bodies)
    , contacts(core.bodies, body_index, desc.capacity.contact_events) // binds to core.bodies (constructed below)
    , core(desc) {
    const WorldCapacity& capacity = desc.capacity;
    system.Init(capacity.bodies, 0, capacity.body_pairs, capacity.contact_constraints, broad_phase_layers,
                object_vs_broad_phase, object_pairs);
    system.SetGravity(to_jolt(desc.gravity));
    system.SetContactListener(&contacts);
    character_collision.mCharacters.reserve(capacity.characters);
}

WorldImpl::~WorldImpl() {
    core.articulations.for_each([this](JoltCore::Articulations::Value& articulation) {
        system.RemoveConstraint(articulation.engine.anchor);
        articulation.engine.ragdoll->RemoveFromPhysicsSystem();
    });
}

namespace engine {

std::unique_ptr<WorldImpl> create_world(const WorldDesc& desc) {
    return std::make_unique<WorldImpl>(desc);
}

void step(WorldImpl& impl, float seconds) {
    // Bodies added one at a time leave the broad phase unbalanced; rebuilding it is worth it after many additions,
    // not every step.
    constexpr std::uint32_t k_rebuild_after = 64;
    if (impl.bodies_added >= k_rebuild_after) {
        impl.system.OptimizeBroadPhase();
        impl.bodies_added = 0;
    }
    impl.contacts.begin_step();
    [[maybe_unused]] const JPH::EPhysicsUpdateError errors =
        impl.system.Update(seconds, collision_steps(seconds), &impl.temp_allocator, impl.job_system.get());
    BYTEE_PHYSICS_ASSERT(errors == JPH::EPhysicsUpdateError::None,
                         "the step ran out of capacity (Jolt error bits {:#x}): raise WorldDesc::capacity",
                         static_cast<unsigned>(errors));
}

math::Vec3 gravity(const WorldImpl& impl) noexcept {
    return to_math(impl.system.GetGravity());
}

void set_gravity(WorldImpl& impl, math::Vec3 gravity) noexcept {
    impl.system.SetGravity(to_jolt(gravity));
}

std::span<const ContactEvent> contacts(const WorldImpl& impl) noexcept {
    return impl.contacts.events();
}

std::span<const ContactEnd> contact_ends(const WorldImpl& impl) noexcept {
    return impl.contacts.ends();
}

std::uint32_t dropped_contacts(const WorldImpl& impl) noexcept {
    return impl.contacts.dropped();
}

} // namespace engine

} // namespace bytee::physics::detail
