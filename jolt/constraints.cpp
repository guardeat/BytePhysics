// World's constraint functions on Jolt: creation, destruction, motors and their targets.

#include "joints.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <utility>

namespace bytee::physics {

namespace {

using SixDofAxis = JPH::SixDOFConstraintSettings::EAxis;

// The constraint's Jolt object as the joint type it was made for (asserted by the caller through assert_joint).
template <std::derived_from<JPH::TwoBodyConstraint> Jolt_>
Jolt_& jolt_joint(detail::WorldImpl& impl, ConstraintId constraint) noexcept {
    return static_cast<Jolt_&>(*impl.constraints[constraint].constraint);
}

} // namespace

Result<ConstraintId> World::create_constraint(const ConstraintDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    const std::optional<MotionType> b_motion = desc.b ? std::optional{motion_type(*desc.b)} : std::nullopt;
    if (Result<void> valid = detail::validate(desc, motion_type(desc.a), b_motion); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::optional<ConstraintId> id =
        impl.constraints.insert({.constraint = nullptr, .kind = desc.joint.index(), .a = desc.a, .b = desc.b});
    if (!id) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} constraints already",
                          impl.constraints.capacity());
    }
    // Jolt's constraint space is body 2 relative to body 1: body 1 is what the joint hangs from (b, or the world).
    const JPH::BodyLockWrite a_lock{impl.body_locks(), impl.jolt_id(desc.a)};
    std::optional<JPH::BodyLockWrite> b_lock;
    if (desc.b) {
        b_lock.emplace(impl.body_locks(), impl.jolt_id(*desc.b));
    }
    JPH::Body& parent = b_lock ? b_lock->GetBody() : JPH::Body::sFixedToWorld;
    JPH::Ref<JPH::TwoBodyConstraint> constraint =
        detail::make_joint_settings(desc.joint)->Create(parent, a_lock.GetBody());
    detail::apply_motors(*constraint, desc.joint);
    impl.system.AddConstraint(constraint);
    impl.body_interface().ActivateConstraint(constraint);
    ++impl.bodies[desc.a].constraints;
    if (desc.b) {
        ++impl.bodies[*desc.b].constraints;
    }
    impl.constraints[*id].constraint = std::move(constraint);
    return *id;
}

void World::destroy_constraint(ConstraintId constraint) noexcept {
    detail::WorldImpl& impl = *impl_;
    detail::JoltConstraint& record = impl.constraints[constraint];
    impl.body_interface().ActivateConstraint(record.constraint); // what it held may now fall
    impl.system.RemoveConstraint(record.constraint);
    --impl.bodies[record.a].constraints;
    if (record.b) {
        --impl.bodies[*record.b].constraints;
    }
    impl.constraints.erase(constraint);
}

bool World::contains(ConstraintId constraint) const noexcept {
    return impl_->constraints.contains(constraint);
}

std::uint32_t World::constraint_count() const noexcept {
    return impl_->constraints.size();
}

void World::set_motor(ConstraintId constraint, const Motor& motor) noexcept {
    detail::JoltConstraint& record = impl_->constraints[constraint];
    detail::assert_joint<HingeJoint, SwingTwistJoint, SixDofJoint>(record.kind, "set_motor");
    detail::assert_motor(motor);
    detail::set_angular_motor(*record.constraint, motor);
    impl_->body_interface().ActivateConstraint(record.constraint);
}

void World::set_translation_motor(ConstraintId constraint, const Motor& motor) noexcept {
    detail::JoltConstraint& record = impl_->constraints[constraint];
    detail::assert_joint<SixDofJoint>(record.kind, "set_translation_motor");
    detail::assert_motor(motor);
    detail::set_linear_motor(*record.constraint, motor);
    impl_->body_interface().ActivateConstraint(record.constraint);
}

void World::set_motor_target(ConstraintId constraint, float target) noexcept {
    detail::WorldImpl& impl = *impl_;
    detail::assert_joint<HingeJoint>(impl.constraints[constraint].kind, "set_motor_target(float)");
    BYTEE_PHYSICS_ASSERT(std::isfinite(target), "set_motor_target: the target is not finite");
    auto& hinge = jolt_joint<JPH::HingeConstraint>(impl, constraint);
    if (hinge.GetMotorState() == JPH::EMotorState::Velocity) {
        hinge.SetTargetAngularVelocity(target);
    } else {
        hinge.SetTargetAngle(target);
    }
    impl.body_interface().ActivateConstraint(&hinge);
}

void World::set_motor_target(ConstraintId constraint, math::Quat rotation) noexcept {
    detail::WorldImpl& impl = *impl_;
    const std::size_t kind = impl.constraints[constraint].kind;
    detail::assert_joint<SwingTwistJoint, SixDofJoint>(kind, "set_motor_target(Quat)");
    BYTEE_PHYSICS_ASSERT(detail::is_unit(rotation), "set_motor_target: the rotation is not unit length");
    if (kind == detail::joint_index<SwingTwistJoint>) {
        jolt_joint<JPH::SwingTwistConstraint>(impl, constraint).SetTargetOrientationCS(detail::to_jolt(rotation));
    } else {
        jolt_joint<JPH::SixDOFConstraint>(impl, constraint).SetTargetOrientationCS(detail::to_jolt(rotation));
    }
    impl.body_interface().ActivateConstraint(impl.constraints[constraint].constraint);
}

void World::set_motor_velocity(ConstraintId constraint, math::Vec3 angular_velocity) noexcept {
    detail::WorldImpl& impl = *impl_;
    const std::size_t kind = impl.constraints[constraint].kind;
    detail::assert_joint<SwingTwistJoint, SixDofJoint>(kind, "set_motor_velocity");
    BYTEE_PHYSICS_ASSERT(detail::is_finite(angular_velocity), "set_motor_velocity: the velocity is not finite");
    if (kind == detail::joint_index<SwingTwistJoint>) {
        jolt_joint<JPH::SwingTwistConstraint>(impl, constraint)
            .SetTargetAngularVelocityCS(detail::to_jolt(angular_velocity));
    } else {
        jolt_joint<JPH::SixDOFConstraint>(impl, constraint)
            .SetTargetAngularVelocityCS(detail::to_jolt(angular_velocity));
    }
    impl.body_interface().ActivateConstraint(impl.constraints[constraint].constraint);
}

void World::set_translation_target(ConstraintId constraint, math::Vec3 target) noexcept {
    detail::WorldImpl& impl = *impl_;
    detail::assert_joint<SixDofJoint>(impl.constraints[constraint].kind, "set_translation_target");
    BYTEE_PHYSICS_ASSERT(detail::is_finite(target), "set_translation_target: the target is not finite");
    auto& joint = jolt_joint<JPH::SixDOFConstraint>(impl, constraint);
    if (joint.GetMotorState(SixDofAxis::TranslationX) == JPH::EMotorState::Velocity) {
        joint.SetTargetVelocityCS(detail::to_jolt(target));
    } else {
        joint.SetTargetPositionCS(detail::to_jolt(target));
    }
    impl.body_interface().ActivateConstraint(&joint);
}

float World::hinge_angle(ConstraintId constraint) const noexcept {
    const detail::JoltConstraint& record = impl_->constraints[constraint];
    detail::assert_joint<HingeJoint>(record.kind, "hinge_angle");
    return static_cast<const JPH::HingeConstraint&>(*record.constraint).GetCurrentAngle();
}

} // namespace bytee::physics
