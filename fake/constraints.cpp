// World's constraint functions in the fake implementation: descriptions are kept and motors changed as told; nothing
// is simulated.

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <utility>

namespace bytee::physics {

namespace {

struct SetAngularMotor {
    const Motor& motor;

    void operator()(FixedJoint&) const noexcept {}
    void operator()(HingeJoint& hinge) const noexcept { hinge.motor = motor; }
    void operator()(SwingTwistJoint& joint) const noexcept { joint.motor = motor; }
    void operator()(SixDofJoint& joint) const noexcept { joint.rotation_motor = motor; }
};

} // namespace

Result<ConstraintId> World::create_constraint(const ConstraintDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    const std::optional<MotionType> b_motion = desc.b ? std::optional{motion_type(*desc.b)} : std::nullopt;
    if (Result<void> valid = detail::validate(desc, motion_type(desc.a), b_motion); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::optional<ConstraintId> id = impl.constraints.insert({.desc = desc});
    if (!id) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} constraints already",
                          impl.constraints.capacity());
    }
    ++impl.bodies[desc.a].constraints;
    if (desc.b) {
        ++impl.bodies[*desc.b].constraints;
    }
    return *id;
}

void World::destroy_constraint(ConstraintId constraint) noexcept {
    detail::WorldImpl& impl = *impl_;
    const ConstraintDesc& desc = impl.constraints[constraint].desc;
    --impl.bodies[desc.a].constraints;
    if (desc.b) {
        --impl.bodies[*desc.b].constraints;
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
    Joint& joint = impl_->constraints[constraint].desc.joint;
    detail::assert_joint<HingeJoint, SwingTwistJoint, SixDofJoint>(joint.index(), "set_motor");
    detail::assert_motor(motor);
    std::visit(SetAngularMotor{motor}, joint);
}

void World::set_translation_motor(ConstraintId constraint, const Motor& motor) noexcept {
    Joint& joint = impl_->constraints[constraint].desc.joint;
    detail::assert_joint<SixDofJoint>(joint.index(), "set_translation_motor");
    detail::assert_motor(motor);
    std::get<SixDofJoint>(joint).translation_motor = motor;
}

void World::set_motor_target(ConstraintId constraint, [[maybe_unused]] float target) noexcept {
    detail::assert_joint<HingeJoint>(impl_->constraints[constraint].desc.joint.index(), "set_motor_target(float)");
    BYTEE_PHYSICS_ASSERT(std::isfinite(target), "set_motor_target: the target is not finite");
}

void World::set_motor_target(ConstraintId constraint, [[maybe_unused]] math::Quat rotation) noexcept {
    detail::assert_joint<SwingTwistJoint, SixDofJoint>(impl_->constraints[constraint].desc.joint.index(),
                                                       "set_motor_target(Quat)");
    BYTEE_PHYSICS_ASSERT(detail::is_unit(rotation), "set_motor_target: the rotation is not unit length");
}

void World::set_motor_velocity(ConstraintId constraint, [[maybe_unused]] math::Vec3 angular_velocity) noexcept {
    detail::assert_joint<SwingTwistJoint, SixDofJoint>(impl_->constraints[constraint].desc.joint.index(),
                                                       "set_motor_velocity");
    BYTEE_PHYSICS_ASSERT(detail::is_finite(angular_velocity), "set_motor_velocity: the velocity is not finite");
}

void World::set_translation_target(ConstraintId constraint, [[maybe_unused]] math::Vec3 target) noexcept {
    detail::assert_joint<SixDofJoint>(impl_->constraints[constraint].desc.joint.index(), "set_translation_target");
    BYTEE_PHYSICS_ASSERT(detail::is_finite(target), "set_translation_target: the target is not finite");
}

float World::hinge_angle(ConstraintId constraint) const noexcept {
    detail::assert_joint<HingeJoint>(impl_->constraints[constraint].desc.joint.index(), "hinge_angle");
    return 0.0f; // nothing moves in the fake
}

} // namespace bytee::physics
