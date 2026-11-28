// The Jolt engine: constraints — creation, destruction, motors and their targets.

#include "engine.hpp"
#include "joints.hpp"
#include "world_impl.hpp"

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <optional>

namespace bytee::physics::detail::engine {

namespace {

using SixDofAxis = JPH::SixDOFConstraintSettings::EAxis;

JPH::TwoBodyConstraint& jolt_constraint(WorldImpl& impl, ConstraintId constraint) noexcept {
    return *impl.core.constraints[constraint].engine.constraint;
}

// Sets a target and wakes what the joint holds, so a sleeping body follows its motor.
template <std::invocable<JPH::TwoBodyConstraint&> Set_>
void set_target(WorldImpl& impl, ConstraintId constraint, Set_&& set) noexcept {
    JPH::TwoBodyConstraint& joint = jolt_constraint(impl, constraint);
    set(joint);
    impl.body_interface().ActivateConstraint(&joint);
}

} // namespace

void create_constraint(WorldImpl& impl, ConstraintId constraint, const ConstraintDesc& desc) {
    // Jolt's constraint space is body 2 relative to body 1: body 1 is what the joint hangs from (b, or the world).
    const JPH::BodyLockWrite a_lock{impl.body_locks(), impl.jolt_id(desc.a)};
    std::optional<JPH::BodyLockWrite> b_lock;
    if (desc.b) {
        b_lock.emplace(impl.body_locks(), impl.jolt_id(*desc.b));
    }
    JPH::Body& parent = b_lock ? b_lock->GetBody() : JPH::Body::sFixedToWorld;
    JPH::Ref<JPH::TwoBodyConstraint> joint = make_joint_settings(desc.joint)->Create(parent, a_lock.GetBody());
    apply_motors(*joint, desc.joint);
    impl.system.AddConstraint(joint);
    impl.body_interface().ActivateConstraint(joint);
    impl.core.constraints[constraint].engine.constraint = std::move(joint);
}

void destroy_constraint(WorldImpl& impl, ConstraintId constraint) noexcept {
    JPH::TwoBodyConstraint& joint = jolt_constraint(impl, constraint);
    impl.body_interface().ActivateConstraint(&joint); // what it held may now fall
    impl.system.RemoveConstraint(&joint);
}

void set_angular_motor(WorldImpl& impl, ConstraintId constraint, const Motor& motor) noexcept {
    set_target(impl, constraint, [&motor](JPH::TwoBodyConstraint& joint) { detail::set_angular_motor(joint, motor); });
}

void set_linear_motor(WorldImpl& impl, ConstraintId constraint, const Motor& motor) noexcept {
    set_target(impl, constraint, [&motor](JPH::TwoBodyConstraint& joint) { detail::set_linear_motor(joint, motor); });
}

void set_hinge_target(WorldImpl& impl, ConstraintId constraint, float target) noexcept {
    set_target(impl, constraint, [target](JPH::TwoBodyConstraint& joint) {
        auto& hinge = static_cast<JPH::HingeConstraint&>(joint);
        if (hinge.GetMotorState() == JPH::EMotorState::Velocity) {
            hinge.SetTargetAngularVelocity(target);
        } else {
            hinge.SetTargetAngle(target);
        }
    });
}

void set_rotation_target(WorldImpl& impl, ConstraintId constraint, math::Quat rotation) noexcept {
    set_target(impl, constraint, [rotation](JPH::TwoBodyConstraint& joint) {
        if (joint.GetSubType() == JPH::EConstraintSubType::SwingTwist) {
            static_cast<JPH::SwingTwistConstraint&>(joint).SetTargetOrientationCS(to_jolt(rotation));
        } else {
            static_cast<JPH::SixDOFConstraint&>(joint).SetTargetOrientationCS(to_jolt(rotation));
        }
    });
}

void set_angular_velocity_target(WorldImpl& impl, ConstraintId constraint, math::Vec3 velocity) noexcept {
    set_target(impl, constraint, [velocity](JPH::TwoBodyConstraint& joint) {
        if (joint.GetSubType() == JPH::EConstraintSubType::SwingTwist) {
            static_cast<JPH::SwingTwistConstraint&>(joint).SetTargetAngularVelocityCS(to_jolt(velocity));
        } else {
            static_cast<JPH::SixDOFConstraint&>(joint).SetTargetAngularVelocityCS(to_jolt(velocity));
        }
    });
}

void set_translation_target(WorldImpl& impl, ConstraintId constraint, math::Vec3 target) noexcept {
    set_target(impl, constraint, [target](JPH::TwoBodyConstraint& joint) {
        auto& six_dof = static_cast<JPH::SixDOFConstraint&>(joint);
        if (six_dof.GetMotorState(SixDofAxis::TranslationX) == JPH::EMotorState::Velocity) {
            six_dof.SetTargetVelocityCS(to_jolt(target));
        } else {
            six_dof.SetTargetPositionCS(to_jolt(target));
        }
    });
}

float hinge_angle(const WorldImpl& impl, ConstraintId constraint) noexcept {
    return static_cast<const JPH::HingeConstraint&>(*impl.core.constraints[constraint].engine.constraint)
        .GetCurrentAngle();
}

} // namespace bytee::physics::detail::engine
