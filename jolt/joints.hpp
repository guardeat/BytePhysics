#pragma once

// Private to bytee::physics_jolt: API joints as Jolt constraint settings, and API motors as Jolt motor settings.

#include "jolt.hpp"

#include <bytee/physics/constraint.hpp>

#include <Jolt/Physics/Constraints/MotorSettings.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>

namespace bytee::physics::detail {

// A valid joint's settings, in world space (validate(Joint)). Motors are applied after creation (apply_motors).
[[nodiscard]] JPH::Ref<JPH::TwoBodyConstraintSettings> make_joint_settings(const Joint& joint);

// Sets the joint's motors as its description says (a constraint made from make_joint_settings(joint)).
void apply_motors(JPH::TwoBodyConstraint& constraint, const Joint& joint) noexcept;

// The rotation motor of a hinge, swing-twist or six-DOF constraint.
void set_angular_motor(JPH::TwoBodyConstraint& constraint, const Motor& motor) noexcept;
// The translation motor of a six-DOF constraint.
void set_linear_motor(JPH::TwoBodyConstraint& constraint, const Motor& motor) noexcept;

} // namespace bytee::physics::detail
