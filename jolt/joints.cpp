#include "joints.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/math/vec.hpp>

#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <variant>

namespace bytee::physics::detail {

namespace {

using SixDofAxis = JPH::SixDOFConstraintSettings::EAxis;

void set_axis(JPH::SixDOFConstraintSettings& settings, SixDofAxis axis, const AxisLimit& limit) {
    if (std::holds_alternative<LockedAxis>(limit)) {
        settings.MakeFixedAxis(axis);
    } else if (std::holds_alternative<FreeAxis>(limit)) {
        settings.MakeFreeAxis(axis);
    } else {
        const Limits& limits = std::get<Limits>(limit);
        settings.SetLimitedAxis(axis, limits.min, limits.max);
    }
}

struct MakeSettings {
    JPH::Ref<JPH::TwoBodyConstraintSettings> operator()(const FixedJoint&) const {
        auto settings = new JPH::FixedConstraintSettings();
        settings->mAutoDetectPoint = true; // keep the bodies as they are
        return settings;
    }
    JPH::Ref<JPH::TwoBodyConstraintSettings> operator()(const HingeJoint& hinge) const {
        auto settings = new JPH::HingeConstraintSettings();
        settings->mSpace = JPH::EConstraintSpace::WorldSpace;
        settings->mPoint1 = settings->mPoint2 = to_jolt(hinge.anchor);
        settings->mHingeAxis1 = settings->mHingeAxis2 = to_jolt(hinge.axis);
        settings->mNormalAxis1 = settings->mNormalAxis2 = to_jolt(math::perpendicular(hinge.axis));
        const Limits limits = hinge.limits.value_or(Limits{-math::k_pi, math::k_pi});
        settings->mLimitsMin = limits.min;
        settings->mLimitsMax = limits.max;
        return settings;
    }
    JPH::Ref<JPH::TwoBodyConstraintSettings> operator()(const SwingTwistJoint& joint) const {
        auto settings = new JPH::SwingTwistConstraintSettings();
        settings->mSpace = JPH::EConstraintSpace::WorldSpace;
        settings->mPosition1 = settings->mPosition2 = to_jolt(joint.anchor);
        settings->mTwistAxis1 = settings->mTwistAxis2 = to_jolt(joint.twist_axis);
        settings->mPlaneAxis1 = settings->mPlaneAxis2 = to_jolt(math::perpendicular(joint.twist_axis));
        settings->mNormalHalfConeAngle = joint.swing;
        settings->mPlaneHalfConeAngle = joint.swing;
        settings->mTwistMinAngle = joint.twist.min;
        settings->mTwistMaxAngle = joint.twist.max;
        return settings;
    }
    JPH::Ref<JPH::TwoBodyConstraintSettings> operator()(const SixDofJoint& joint) const {
        auto settings = new JPH::SixDOFConstraintSettings();
        settings->mSpace = JPH::EConstraintSpace::WorldSpace;
        settings->mPosition1 = settings->mPosition2 = to_jolt(joint.anchor);
        settings->mAxisX1 = settings->mAxisX2 = to_jolt(joint.frame * math::axis::x);
        settings->mAxisY1 = settings->mAxisY2 = to_jolt(joint.frame * math::axis::y);
        for (int i = 0; i < 3; ++i) {
            const auto index = static_cast<std::size_t>(i);
            set_axis(*settings, static_cast<SixDofAxis>(SixDofAxis::TranslationX + i), joint.translation[index]);
            set_axis(*settings, static_cast<SixDofAxis>(SixDofAxis::RotationX + i), joint.rotation[index]);
        }
        return settings;
    }
};

enum class MotorKind { Linear, Angular };

// `settings` configured from `motor`; returns the state the motor must be put in.
JPH::EMotorState configure(JPH::MotorSettings& settings, const Motor& motor, MotorKind kind) noexcept {
    settings.mSpringSettings =
        JPH::SpringSettings{JPH::ESpringMode::FrequencyAndDamping, motor.frequency, motor.damping};
    if (kind == MotorKind::Linear) {
        settings.SetForceLimit(motor.max_force);
    } else {
        settings.SetTorqueLimit(motor.max_force);
    }
    switch (motor.mode) {
    case MotorMode::Off: return JPH::EMotorState::Off;
    case MotorMode::Position: return JPH::EMotorState::Position;
    case MotorMode::Velocity: return JPH::EMotorState::Velocity;
    }
    return JPH::EMotorState::Off;
}

void set_six_dof_motors(JPH::SixDOFConstraint& joint, int first_axis, const Motor& motor, MotorKind kind) noexcept {
    for (int i = first_axis; i < first_axis + 3; ++i) {
        const auto axis = static_cast<SixDofAxis>(i);
        joint.SetMotorState(axis, configure(joint.GetMotorSettings(axis), motor, kind));
    }
}

struct ApplyMotors {
    JPH::TwoBodyConstraint& constraint;

    void operator()(const FixedJoint&) const noexcept {}
    void operator()(const HingeJoint& hinge) const noexcept { set_angular_motor(constraint, hinge.motor); }
    void operator()(const SwingTwistJoint& joint) const noexcept { set_angular_motor(constraint, joint.motor); }
    void operator()(const SixDofJoint& joint) const noexcept {
        set_angular_motor(constraint, joint.rotation_motor);
        set_linear_motor(constraint, joint.translation_motor);
    }
};

} // namespace

JPH::Ref<JPH::TwoBodyConstraintSettings> make_joint_settings(const Joint& joint) {
    return std::visit(MakeSettings{}, joint);
}

void apply_motors(JPH::TwoBodyConstraint& constraint, const Joint& joint) noexcept {
    std::visit(ApplyMotors{constraint}, joint);
}

void set_angular_motor(JPH::TwoBodyConstraint& constraint, const Motor& motor) noexcept {
    switch (constraint.GetSubType()) {
    case JPH::EConstraintSubType::Hinge: {
        auto& hinge = static_cast<JPH::HingeConstraint&>(constraint);
        hinge.SetMotorState(configure(hinge.GetMotorSettings(), motor, MotorKind::Angular));
        break;
    }
    case JPH::EConstraintSubType::SwingTwist: {
        auto& joint = static_cast<JPH::SwingTwistConstraint&>(constraint);
        const JPH::EMotorState state = configure(joint.GetSwingMotorSettings(), motor, MotorKind::Angular);
        configure(joint.GetTwistMotorSettings(), motor, MotorKind::Angular);
        joint.SetSwingMotorState(state);
        joint.SetTwistMotorState(state);
        break;
    }
    case JPH::EConstraintSubType::SixDOF:
        set_six_dof_motors(static_cast<JPH::SixDOFConstraint&>(constraint), SixDofAxis::RotationX, motor,
                           MotorKind::Angular);
        break;
    default: break; // fixed joints have no motor
    }
}

void set_linear_motor(JPH::TwoBodyConstraint& constraint, const Motor& motor) noexcept {
    set_six_dof_motors(static_cast<JPH::SixDOFConstraint&>(constraint), SixDofAxis::TranslationX, motor,
                       MotorKind::Linear);
}

} // namespace bytee::physics::detail
