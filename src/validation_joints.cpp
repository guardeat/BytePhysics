// Validation of motors, joints and constraints.

#include "validation_rules.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/physics/detail/validation.hpp>

#include <optional>
#include <variant>

namespace bytee::physics::detail {

namespace {

Result<void> validate_axis(const AxisLimit& limit, bool angular) {
    const Limits* limits = std::get_if<Limits>(&limit);
    if (limits == nullptr) {
        return {};
    }
    if (angular) {
        return validate_angles(*limits, math::k_pi, "six-DOF rotation");
    }
    if (!(limits->min <= limits->max) || !std::isfinite(limits->min) || !std::isfinite(limits->max)) {
        return make_error(ErrorCode::InvalidArgument, "six-DOF translation limits [{}, {}] must be ordered and finite",
                          limits->min, limits->max);
    }
    return {};
}

struct JointRules {
    Result<void> operator()(const FixedJoint&) const { return {}; }
    Result<void> operator()(const HingeJoint& hinge) const {
        if (!is_finite(hinge.anchor) || !is_unit_vector(hinge.axis)) {
            return make_error(ErrorCode::InvalidArgument, "hinge: the anchor must be finite and the axis unit length");
        }
        if (hinge.limits) {
            if (Result<void> limits = validate_angles(*hinge.limits, math::k_pi, "hinge"); !limits) {
                return limits;
            }
        }
        return validate(hinge.motor);
    }
    Result<void> operator()(const SwingTwistJoint& joint) const {
        if (!is_finite(joint.anchor) || !is_unit_vector(joint.twist_axis)) {
            return make_error(ErrorCode::InvalidArgument,
                              "swing-twist: the anchor must be finite and the twist axis unit length");
        }
        if (!(joint.swing >= 0.0f) || !(joint.swing <= math::k_pi)) {
            return make_error(ErrorCode::InvalidArgument, "swing-twist: swing {} must be in [0, π]", joint.swing);
        }
        if (Result<void> twist = validate_angles(joint.twist, math::k_pi, "twist"); !twist) {
            return twist;
        }
        return validate(joint.motor);
    }
    Result<void> operator()(const SixDofJoint& joint) const {
        if (!is_finite(joint.anchor) || !is_unit(joint.frame)) {
            return make_error(ErrorCode::InvalidArgument,
                              "six-DOF: the anchor must be finite and the frame a unit rotation");
        }
        for (std::size_t i = 0; i < 3; ++i) {
            if (Result<void> axis = validate_axis(joint.translation[i], false); !axis) {
                return axis;
            }
            if (Result<void> axis = validate_axis(joint.rotation[i], true); !axis) {
                return axis;
            }
        }
        if (Result<void> motor = validate(joint.translation_motor); !motor) {
            return motor;
        }
        return validate(joint.rotation_motor);
    }
};

} // namespace

Result<void> validate(const Motor& motor) {
    if (!is_positive(motor.frequency) || !(motor.damping >= 0.0f) || !std::isfinite(motor.damping) ||
        !(motor.max_force > 0.0f)) {
        return make_error(ErrorCode::InvalidArgument,
                          "motor: frequency {} and force limit {} must be positive, damping {} ≥ 0", motor.frequency,
                          motor.max_force, motor.damping);
    }
    return {};
}

Result<void> validate(const Joint& joint) {
    return std::visit(JointRules{}, joint);
}

Result<void> validate(const ConstraintDesc& desc, MotionType a, std::optional<MotionType> b) {
    if (desc.b == desc.a) {
        return make_error(ErrorCode::InvalidArgument, "a body cannot be joined to itself");
    }
    if (a != MotionType::Dynamic && b != MotionType::Dynamic) {
        return make_error(ErrorCode::InvalidArgument, "a constraint needs at least one dynamic body");
    }
    return validate(desc.joint);
}

} // namespace bytee::physics::detail
