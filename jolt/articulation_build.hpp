#pragma once

// Private to bytee::physics_jolt: building an articulation's Jolt objects (ported from ByteAnimation's Jolt ragdoll
// store).

#include "jolt.hpp"
#include "records.hpp"

#include <bytee/physics/articulation.hpp>

#include <Jolt/Physics/PhysicsSystem.h>

namespace bytee::physics::detail {

// Jolt's ragdoll settings for a valid description: one part per part, joints from the limits, parent / child pairs
// never colliding.
[[nodiscard]] JPH::Ref<JPH::RagdollSettings> make_ragdoll_settings(const JoltCore& core, const ArticulationDesc& desc);

// The root's anchor: a six-DOF constraint between the fixed world and the root body, every axis free and its motors
// off, framed at the root's world transform. Added to the system.
[[nodiscard]] JPH::Ref<JPH::SixDOFConstraint> anchor_root(JPH::PhysicsSystem& system, JPH::BodyID root,
                                                          const math::Transform& frame);

// Drives one part toward `drive` with the articulation's springs (the root through its anchor).
void drive_root(const JoltArticulation& articulation, const PartDrive& drive) noexcept;
void drive_joint(JPH::TwoBodyConstraint& joint, const PartDrive& drive, const PartSprings& springs) noexcept;

} // namespace bytee::physics::detail
