// Validation of joints, constraints, articulations and characters (validation.cpp: worlds, shapes, bodies).

#include "validation_rules.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/physics/detail/validation.hpp>

#include <string_view>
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

namespace {

struct PartJointRules {
    Result<void> operator()(const SwingTwistLimits& limits) const {
        if (!is_unit_vector(limits.twist_axis) || !(limits.swing >= 0.0f) || !(limits.swing <= math::k_pi)) {
            return make_error(ErrorCode::InvalidArgument, "the twist axis must be unit length and swing {} in [0, π]",
                              limits.swing);
        }
        return validate_angles(limits.twist, math::k_pi, "twist");
    }
    Result<void> operator()(const HingeLimits& limits) const {
        if (!is_unit_vector(limits.axis)) {
            return make_error(ErrorCode::InvalidArgument, "the hinge axis must be unit length");
        }
        return validate_angles(limits.limits, math::k_pi, "hinge");
    }
};

Result<void> validate_part(const PartDesc& part, std::size_t index) {
    const auto failed = [index](const Error& error) {
        return make_error(error.code, "part {}: {}", index, error.message);
    };
    if (Result<void> shape = validate(part.shape); !shape) {
        return failed(shape.error());
    }
    if (!is_valid_transform(part.transform) || !is_valid_transform(part.shape_offset)) {
        return make_error(ErrorCode::InvalidArgument,
                          "part {}: transforms must be finite with unit rotations and unit scale", index);
    }
    if (!is_positive(part.mass)) {
        return make_error(ErrorCode::InvalidArgument, "part {}: mass {} is not positive", index, part.mass);
    }
    if (index == 0) {
        if (part.parent) {
            return make_error(ErrorCode::InvalidArgument, "part 0 is the root: it has no parent");
        }
        return {};
    }
    if (!part.parent || *part.parent >= index) {
        return make_error(ErrorCode::InvalidArgument, "part {} needs an earlier part as its parent", index);
    }
    if (Result<void> joint = std::visit(PartJointRules{}, part.joint); !joint) {
        return failed(joint.error());
    }
    return {};
}

} // namespace

Result<void> validate(const ArticulationDesc& desc, const CollisionMatrix& layers) {
    if (desc.parts.empty()) {
        return make_error(ErrorCode::InvalidArgument, "an articulation needs at least one part");
    }
    if (!layers.contains(desc.layer)) {
        return make_error(ErrorCode::InvalidArgument, "layer {}: the world has {} layers", desc.layer.index(),
                          layers.size());
    }
    if (!is_positive(desc.springs.frequency) || !(desc.springs.damping >= 0.0f) ||
        !std::isfinite(desc.springs.damping)) {
        return make_error(ErrorCode::InvalidArgument, "springs: frequency {} must be positive and damping {} ≥ 0",
                          desc.springs.frequency, desc.springs.damping);
    }
    if (Result<void> material = validate(desc.material); !material) {
        return material;
    }
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        if (Result<void> part = validate_part(desc.parts[i], i); !part) {
            return part;
        }
    }
    return {};
}

bool is_valid_drive(std::span<const PartDrive> parts) noexcept {
    for (std::size_t i = 0; i < parts.size(); ++i) {
        const PartDrive& drive = parts[i];
        if (!(drive.strength >= 0.0f) || !(drive.strength <= 1.0f) || !is_unit(drive.target.rotation)) {
            return false;
        }
        if (i == 0 && !is_finite(drive.target.translation)) {
            return false;
        }
    }
    return true;
}

Result<void> validate(const CharacterDesc& desc, const CollisionMatrix& layers) {
    if (Result<void> capsule = validate(Shape{desc.capsule}); !capsule) {
        return capsule;
    }
    if (!is_finite(desc.position) || !is_unit(desc.rotation)) {
        return make_error(ErrorCode::InvalidArgument,
                          "character: the position must be finite and the rotation unit length");
    }
    if (!layers.contains(desc.layer)) {
        return make_error(ErrorCode::InvalidArgument, "layer {}: the world has {} layers", desc.layer.index(),
                          layers.size());
    }
    if (!(desc.max_slope > 0.0f) || !(desc.max_slope < math::k_half_pi) || !(desc.step_height >= 0.0f) ||
        !std::isfinite(desc.step_height) || !is_positive(desc.mass) || !is_positive(desc.max_push_force)) {
        return make_error(ErrorCode::InvalidArgument,
                          "character: max slope {} must be in (0, π/2), step height {} ≥ 0, mass {} and push force {} "
                          "positive",
                          desc.max_slope, desc.step_height, desc.mass, desc.max_push_force);
    }
    return {};
}

} // namespace bytee::physics::detail
