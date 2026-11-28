// World's constraint functions shared by every implementation: validation, ids, the bodies' constraint counts and the
// joint-kind checks; the engine makes and drives the joints.

#include "engine.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <cmath>
#include <utility>

namespace bytee::physics {

Result<ConstraintId> World::create_constraint(const ConstraintDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    const std::optional<MotionType> b_motion = desc.b ? std::optional{impl.core.bodies[*desc.b].motion} : std::nullopt;
    if (Result<void> valid = detail::validate(desc, impl.core.bodies[desc.a].motion, b_motion); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::optional<ConstraintId> constraint =
        impl.core.constraints.insert({.kind = desc.joint.index(), .a = desc.a, .b = desc.b});
    if (!constraint) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} constraints already",
                          impl.core.constraints.capacity());
    }
    detail::engine::create_constraint(impl, *constraint, desc);
    ++impl.core.bodies[desc.a].constraints;
    if (desc.b) {
        ++impl.core.bodies[*desc.b].constraints;
    }
    return *constraint;
}

void World::destroy_constraint(ConstraintId constraint) noexcept {
    detail::WorldImpl& impl = *impl_;
    const auto& record = impl.core.constraints[constraint];
    --impl.core.bodies[record.a].constraints;
    if (record.b) {
        --impl.core.bodies[*record.b].constraints;
    }
    detail::engine::destroy_constraint(impl, constraint);
    impl.core.constraints.erase(constraint);
}

bool World::contains(ConstraintId constraint) const noexcept {
    return impl_->core.constraints.contains(constraint);
}

std::uint32_t World::constraint_count() const noexcept {
    return impl_->core.constraints.size();
}

void World::set_motor(ConstraintId constraint, const Motor& motor) noexcept {
    detail::assert_joint<HingeJoint, SwingTwistJoint, SixDofJoint>(impl_->core.constraints[constraint].kind,
                                                                   "set_motor");
    detail::assert_motor(motor);
    detail::engine::set_angular_motor(*impl_, constraint, motor);
}

void World::set_translation_motor(ConstraintId constraint, const Motor& motor) noexcept {
    detail::assert_joint<SixDofJoint>(impl_->core.constraints[constraint].kind, "set_translation_motor");
    detail::assert_motor(motor);
    detail::engine::set_linear_motor(*impl_, constraint, motor);
}

void World::set_motor_target(ConstraintId constraint, float target) noexcept {
    detail::assert_joint<HingeJoint>(impl_->core.constraints[constraint].kind, "set_motor_target(float)");
    BYTEE_PHYSICS_ASSERT(std::isfinite(target), "set_motor_target: the target is not finite");
    detail::engine::set_hinge_target(*impl_, constraint, target);
}

void World::set_motor_target(ConstraintId constraint, math::Quat rotation) noexcept {
    detail::assert_joint<SwingTwistJoint, SixDofJoint>(impl_->core.constraints[constraint].kind,
                                                       "set_motor_target(Quat)");
    BYTEE_PHYSICS_ASSERT(detail::is_unit(rotation), "set_motor_target: the rotation is not unit length");
    detail::engine::set_rotation_target(*impl_, constraint, rotation);
}

void World::set_motor_velocity(ConstraintId constraint, math::Vec3 angular_velocity) noexcept {
    detail::assert_joint<SwingTwistJoint, SixDofJoint>(impl_->core.constraints[constraint].kind, "set_motor_velocity");
    BYTEE_PHYSICS_ASSERT(detail::is_finite(angular_velocity), "set_motor_velocity: the velocity is not finite");
    detail::engine::set_angular_velocity_target(*impl_, constraint, angular_velocity);
}

void World::set_translation_target(ConstraintId constraint, math::Vec3 target) noexcept {
    detail::assert_joint<SixDofJoint>(impl_->core.constraints[constraint].kind, "set_translation_target");
    BYTEE_PHYSICS_ASSERT(detail::is_finite(target), "set_translation_target: the target is not finite");
    detail::engine::set_translation_target(*impl_, constraint, target);
}

float World::hinge_angle(ConstraintId constraint) const noexcept {
    detail::assert_joint<HingeJoint>(impl_->core.constraints[constraint].kind, "hinge_angle");
    return detail::engine::hinge_angle(*impl_, constraint);
}

} // namespace bytee::physics
