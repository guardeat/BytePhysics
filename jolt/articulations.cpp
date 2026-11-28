// World's articulation functions on Jolt: Jolt ragdolls with an anchored root, driven and read part by part in one
// call each.

#include "articulation_build.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <algorithm>
#include <utility>

namespace bytee::physics {

namespace {

// Registers every part of a new ragdoll as a body of the world: ids, part refs, Jolt user data.
std::vector<BodyId> register_parts(detail::WorldImpl& impl, ArticulationId articulation, const JPH::Ragdoll& ragdoll) {
    std::vector<BodyId> parts;
    parts.reserve(ragdoll.GetBodyCount());
    for (int i = 0; i < static_cast<int>(ragdoll.GetBodyCount()); ++i) {
        const JPH::BodyID jolt_id = ragdoll.GetBodyID(i);
        const BodyId body = *impl.bodies.insert(
            {.id = jolt_id, .part = PartRef{.articulation = articulation, .part = static_cast<std::uint32_t>(i)}});
        impl.body_interface().SetUserData(jolt_id, detail::pack(body));
        parts.push_back(body);
    }
    return parts;
}

std::vector<JPH::TwoBodyConstraint*> part_joints(JPH::Ragdoll& ragdoll, const JPH::RagdollSettings& settings) {
    std::vector<JPH::TwoBodyConstraint*> joints;
    joints.reserve(ragdoll.GetBodyCount() - 1);
    for (int part = 1; part < static_cast<int>(ragdoll.GetBodyCount()); ++part) {
        joints.push_back(ragdoll.GetConstraint(settings.GetConstraintIndexForBodyIndex(part)));
    }
    return joints;
}

} // namespace

Result<ArticulationId> World::create_articulation(const ArticulationDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    if (Result<void> valid = detail::validate(desc, impl.layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::size_t parts = desc.parts.size();
    if (impl.bodies.capacity() - impl.bodies.size() < parts) {
        return make_error(ErrorCode::CapacityExceeded, "the world has no room for {} more bodies", parts);
    }
    const std::optional<ArticulationId> id = impl.articulations.insert({});
    if (!id) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} articulations already",
                          impl.articulations.capacity());
    }
    JPH::Ref<JPH::RagdollSettings> settings = detail::make_ragdoll_settings(desc);
    JPH::Ref<JPH::Ragdoll> ragdoll = settings->CreateRagdoll(0, 0, &impl.system);
    if (ragdoll == nullptr) { // Jolt's own body count includes bodies other parts of the API create
        impl.articulations.erase(*id);
        return make_error(ErrorCode::CapacityExceeded, "the world has no room for {} more bodies", parts);
    }
    ragdoll->SetGroupID(detail::collision_group(ragdoll->GetBodyID(0)));
    ragdoll->AddToPhysicsSystem(JPH::EActivation::Activate);
    detail::JoltArticulation& articulation = impl.articulations[*id];
    articulation.parts = register_parts(impl, *id, *ragdoll);
    articulation.joints = part_joints(*ragdoll, *settings);
    articulation.anchor_frame = desc.parts.front().transform;
    articulation.anchor = detail::anchor_root(impl.system, ragdoll->GetBodyID(0), articulation.anchor_frame);
    articulation.springs = desc.springs;
    articulation.settings = std::move(settings);
    articulation.ragdoll = std::move(ragdoll);
    return *id;
}

void World::destroy_articulation(ArticulationId articulation) noexcept {
    detail::WorldImpl& impl = *impl_;
    detail::JoltArticulation& record = impl.articulations[articulation];
    for (const BodyId part : record.parts) {
        BYTEE_PHYSICS_ASSERT(impl.bodies[part].constraints == 0, "destroy_articulation: constraints still hold part {}",
                             impl.bodies[part].part->part);
        impl.bodies.erase(part);
    }
    impl.system.RemoveConstraint(record.anchor);
    record.ragdoll->RemoveFromPhysicsSystem();
    impl.articulations.erase(articulation); // the ragdoll destroys its bodies
}

bool World::contains(ArticulationId articulation) const noexcept {
    return impl_->articulations.contains(articulation);
}

std::uint32_t World::articulation_count() const noexcept {
    return impl_->articulations.size();
}

std::uint32_t World::part_count(ArticulationId articulation) const noexcept {
    return static_cast<std::uint32_t>(impl_->articulations[articulation].parts.size());
}

BodyId World::part_body(ArticulationId articulation, std::uint32_t part) const noexcept {
    const std::vector<BodyId>& parts = impl_->articulations[articulation].parts;
    BYTEE_PHYSICS_ASSERT(part < parts.size(), "part {} out of range [0, {})", part, parts.size());
    return parts[part];
}

void World::drive(ArticulationId articulation, std::span<const PartDrive> parts) noexcept {
    detail::JoltArticulation& record = impl_->articulations[articulation];
    detail::assert_part_span(parts.size(), record.parts.size(), "drive");
    BYTEE_PHYSICS_ASSERT(detail::is_valid_drive(parts),
                         "drive: strengths must be in [0, 1], rotations unit length, the root's target finite");
    detail::drive_root(record, parts.front());
    for (std::size_t i = 1; i < parts.size(); ++i) {
        detail::drive_joint(*record.joints[i - 1], parts[i], record.springs);
    }
    if (std::ranges::any_of(parts, [](const PartDrive& part) { return part.strength > 0.0f; })) {
        record.ragdoll->Activate(); // a sleeping ragdoll would ignore its motors
    }
}

void World::read(ArticulationId articulation, std::span<math::Transform> parts) const noexcept {
    const detail::JoltArticulation& record = impl_->articulations[articulation];
    detail::assert_part_span(parts.size(), record.parts.size(), "read");
    for (std::size_t i = 0; i < parts.size(); ++i) {
        parts[i] = transform(record.parts[i]);
    }
}

void World::teleport(ArticulationId articulation, std::span<const math::Transform> parts) noexcept {
    detail::WorldImpl& impl = *impl_;
    const detail::JoltArticulation& record = impl.articulations[articulation];
    detail::assert_part_span(parts.size(), record.parts.size(), "teleport");
    JPH::BodyInterface& bodies = impl.body_interface();
    for (std::size_t i = 0; i < parts.size(); ++i) {
        detail::assert_transform(parts[i]);
        const JPH::BodyID id = impl.jolt_id(record.parts[i]);
        bodies.SetPositionAndRotation(id, detail::to_jolt(parts[i].translation), detail::to_jolt(parts[i].rotation),
                                      JPH::EActivation::Activate);
        bodies.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
    }
}

float World::max_speed(ArticulationId articulation) const noexcept {
    float fastest = 0.0f;
    for (const BodyId part : impl_->articulations[articulation].parts) {
        fastest = std::max(fastest, math::length(linear_velocity(part)));
    }
    return fastest;
}

bool World::is_asleep(ArticulationId articulation) const noexcept {
    return !impl_->articulations[articulation].ragdoll->IsActive();
}

} // namespace bytee::physics
