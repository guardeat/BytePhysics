// The Jolt engine: articulations — Jolt ragdolls with an anchored root.

#include "articulation_build.hpp"
#include "engine.hpp"
#include "world_impl.hpp"

#include <algorithm>
#include <utility>

namespace bytee::physics::detail::engine {

namespace {

std::vector<JPH::TwoBodyConstraint*> part_joints(JPH::Ragdoll& ragdoll, const JPH::RagdollSettings& settings) {
    std::vector<JPH::TwoBodyConstraint*> joints;
    joints.reserve(ragdoll.GetBodyCount() - 1);
    for (int part = 1; part < static_cast<int>(ragdoll.GetBodyCount()); ++part) {
        joints.push_back(ragdoll.GetConstraint(settings.GetConstraintIndexForBodyIndex(part)));
    }
    return joints;
}

} // namespace

bool create_articulation(WorldImpl& impl, ArticulationId articulation, const ArticulationDesc& desc) {
    JPH::Ref<JPH::RagdollSettings> settings = make_ragdoll_settings(impl.core, desc);
    JPH::Ref<JPH::Ragdoll> ragdoll = settings->CreateRagdoll(0, 0, &impl.system);
    if (ragdoll == nullptr) { // Jolt's own body count includes bodies created elsewhere
        return false;
    }
    auto& record = impl.core.articulations[articulation];
    // The parts' body records exist: give each its Jolt body, and each Jolt body its id.
    for (std::size_t i = 0; i < record.parts.size(); ++i) {
        const JPH::BodyID jolt_id = ragdoll->GetBodyID(static_cast<int>(i));
        impl.core.bodies[record.parts[i]].engine.id = jolt_id;
        impl.body_index.add(jolt_id, record.parts[i]);
        impl.body_interface().SetUserData(jolt_id, pack(record.parts[i]));
    }
    ragdoll->SetGroupID(collision_group(ragdoll->GetBodyID(0)));
    ragdoll->AddToPhysicsSystem(JPH::EActivation::Activate);
    JoltArticulation& jolt = record.engine;
    jolt.joints = part_joints(*ragdoll, *settings);
    jolt.anchor_frame = desc.parts.front().transform;
    jolt.anchor = anchor_root(impl.system, ragdoll->GetBodyID(0), jolt.anchor_frame);
    jolt.springs = desc.springs;
    jolt.settings = std::move(settings);
    jolt.ragdoll = std::move(ragdoll);
    return true;
}

void destroy_articulation(WorldImpl& impl, ArticulationId articulation) noexcept {
    const auto& record = impl.core.articulations[articulation];
    for (const BodyId part : record.parts) {
        impl.body_index.remove(impl.jolt_id(part));
    }
    const JoltArticulation& jolt = record.engine;
    impl.system.RemoveConstraint(jolt.anchor);
    jolt.ragdoll->RemoveFromPhysicsSystem(); // the ragdoll destroys its bodies when the record goes
}

void drive(WorldImpl& impl, ArticulationId articulation, std::span<const PartDrive> parts) noexcept {
    JoltArticulation& jolt = impl.core.articulations[articulation].engine;
    drive_root(jolt, parts.front());
    for (std::size_t i = 1; i < parts.size(); ++i) {
        drive_joint(*jolt.joints[i - 1], parts[i], jolt.springs);
    }
    if (std::ranges::any_of(parts, [](const PartDrive& part) { return part.strength > 0.0f; })) {
        jolt.ragdoll->Activate(); // a sleeping ragdoll would ignore its motors
    }
}

void teleport(WorldImpl& impl, ArticulationId articulation, std::span<const math::Transform> parts) noexcept {
    const auto& record = impl.core.articulations[articulation];
    JPH::BodyInterface& bodies = impl.body_interface();
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const JPH::BodyID id = impl.jolt_id(record.parts[i]);
        bodies.SetPositionAndRotation(id, to_jolt(parts[i].translation), to_jolt(parts[i].rotation),
                                      JPH::EActivation::Activate);
        bodies.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
    }
}

} // namespace bytee::physics::detail::engine
