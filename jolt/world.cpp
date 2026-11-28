// World's definitions on Jolt: creation, stepping, world-wide settings.

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <algorithm>
#include <cmath>
#include <utility>

namespace bytee::physics {

namespace detail {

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
    : layers(desc.layers)
    , object_pairs(desc.layers)
    , temp_allocator(temp_memory_bytes(desc.capacity))
    , job_system(make_job_system(desc.threads))
    , contacts(bodies, desc.capacity.contact_events) // binds to `bodies`, constructed below; read only in steps
    , bodies(desc.capacity.bodies)
    , constraints(desc.capacity.constraints)
    , articulations(desc.capacity.articulations)
    , characters(desc.capacity.characters) {
    const WorldCapacity& capacity = desc.capacity;
    system.Init(capacity.bodies, 0, capacity.body_pairs, capacity.contact_constraints, broad_phase_layers,
                object_vs_broad_phase, object_pairs);
    system.SetGravity(to_jolt(desc.gravity));
    system.SetContactListener(&contacts);
    character_collision.mCharacters.reserve(desc.capacity.characters);
}

WorldImpl::~WorldImpl() {
    articulations.for_each([this](JoltArticulation& articulation) {
        system.RemoveConstraint(articulation.anchor);
        articulation.ragdoll->RemoveFromPhysicsSystem();
    });
}

} // namespace detail

Result<World> World::create(const WorldDesc& desc) {
    if (Result<void> valid = detail::validate(desc); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    return World{std::make_unique<detail::WorldImpl>(desc)};
}

World::World(std::unique_ptr<detail::WorldImpl> impl) noexcept
    : impl_(std::move(impl)) {}
World::World(World&& other) noexcept = default;
World& World::operator=(World&& other) noexcept = default;
World::~World() = default;

void World::step(float seconds) {
    detail::assert_step(seconds);
    detail::WorldImpl& impl = *impl_;
    // Bodies added one at a time leave the broad phase unbalanced; rebuilding it is worth it after many additions,
    // not every step.
    constexpr std::uint32_t k_rebuild_after = 64;
    if (impl.bodies_added >= k_rebuild_after) {
        impl.system.OptimizeBroadPhase();
        impl.bodies_added = 0;
    }
    impl.contacts.begin_step();
    const JPH::EPhysicsUpdateError errors =
        impl.system.Update(seconds, detail::collision_steps(seconds), &impl.temp_allocator, impl.job_system.get());
    BYTEE_PHYSICS_ASSERT(errors == JPH::EPhysicsUpdateError::None,
                         "the step ran out of capacity (Jolt error bits {:#x}): raise WorldDesc::capacity",
                         static_cast<unsigned>(errors));
}

math::Vec3 World::gravity() const noexcept {
    return detail::to_math(impl_->system.GetGravity());
}

void World::set_gravity(math::Vec3 gravity) noexcept {
    detail::assert_gravity(gravity);
    impl_->system.SetGravity(detail::to_jolt(gravity));
}

const CollisionMatrix& World::layers() const noexcept {
    return impl_->layers;
}

std::span<const ContactEvent> World::contacts() const noexcept {
    return impl_->contacts.events();
}

std::uint32_t World::dropped_contacts() const noexcept {
    return impl_->contacts.dropped();
}

} // namespace bytee::physics
