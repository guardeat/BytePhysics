#include <bytee/math/scalar.hpp>
#include <bytee/physics/detail/validation.hpp>

#include <string_view>
#include <variant>

namespace bytee::physics::detail {

Result<void> validate(const WorldDesc& desc) {
    if (!is_finite(desc.gravity)) {
        return make_error(ErrorCode::InvalidArgument, "gravity ({}, {}, {}) is not finite", desc.gravity.x,
                          desc.gravity.y, desc.gravity.z);
    }
    const WorldCapacity& capacity = desc.capacity;
    if (capacity.bodies == 0 || capacity.body_pairs == 0 || capacity.contact_constraints == 0 ||
        capacity.contact_events == 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "every capacity must be positive (bodies {}, body pairs {}, contact constraints {}, contact "
                          "events {})",
                          capacity.bodies, capacity.body_pairs, capacity.contact_constraints, capacity.contact_events);
    }
    if (desc.threads > World::k_max_threads) {
        return make_error(ErrorCode::InvalidArgument, "{} threads: a world uses at most {}", desc.threads,
                          World::k_max_threads);
    }
    return {};
}

namespace {

bool is_positive(float value) noexcept {
    return value > 0.0f && std::isfinite(value);
}

struct ShapeRules {
    Result<void> operator()(const Sphere& sphere) const {
        if (!is_positive(sphere.radius)) {
            return make_error(ErrorCode::InvalidArgument, "sphere radius {} is not positive", sphere.radius);
        }
        return {};
    }
    Result<void> operator()(const Box& box) const {
        const math::Vec3 h = box.half_extents;
        if (!is_positive(h.x) || !is_positive(h.y) || !is_positive(h.z)) {
            return make_error(ErrorCode::InvalidArgument, "box half extents ({}, {}, {}) are not positive", h.x, h.y,
                              h.z);
        }
        return {};
    }
    Result<void> operator()(const Capsule& capsule) const {
        if (!is_positive(capsule.radius) || !is_positive(capsule.half_height)) {
            return make_error(ErrorCode::InvalidArgument, "capsule radius {} and half height {} are not positive",
                              capsule.radius, capsule.half_height);
        }
        return {};
    }
};

Result<void> validate_motion(const BodyDesc& desc) {
    if (desc.motion == MotionType::Static &&
        (desc.linear_velocity != math::Vec3{} || desc.angular_velocity != math::Vec3{})) {
        return make_error(ErrorCode::InvalidArgument, "a static body cannot have a velocity");
    }
    if (!is_finite(desc.linear_velocity) || !is_finite(desc.angular_velocity)) {
        return make_error(ErrorCode::InvalidArgument, "velocities are not finite");
    }
    if (desc.mass && !is_positive(*desc.mass)) {
        return make_error(ErrorCode::InvalidArgument, "mass {} is not positive", *desc.mass);
    }
    if (!is_positive(desc.density)) {
        return make_error(ErrorCode::InvalidArgument, "density {} is not positive", desc.density);
    }
    if (!(desc.linear_damping >= 0.0f) || !(desc.angular_damping >= 0.0f) || !std::isfinite(desc.gravity_scale)) {
        return make_error(ErrorCode::InvalidArgument,
                          "damping (linear {}, angular {}) must be ≥ 0 and the gravity scale {} finite",
                          desc.linear_damping, desc.angular_damping, desc.gravity_scale);
    }
    return {};
}

} // namespace

Result<void> validate(const Shape& shape) {
    return std::visit(ShapeRules{}, shape);
}

Result<void> validate(const BodyDesc& desc, const CollisionMatrix& layers) {
    if (Result<void> shape = validate(desc.shape); !shape) {
        return shape;
    }
    if (!is_valid_transform(desc.transform)) {
        return make_error(ErrorCode::InvalidArgument,
                          "transform ({}, {}, {}) is not finite with a unit rotation and unit scale",
                          desc.transform.translation.x, desc.transform.translation.y, desc.transform.translation.z);
    }
    if (!layers.contains(desc.layer)) {
        return make_error(ErrorCode::InvalidArgument, "layer {}: the world has {} layers", desc.layer.index(),
                          layers.size());
    }
    if (Result<void> motion = validate_motion(desc); !motion) {
        return motion;
    }
    const Material& material = desc.material;
    if (!(material.friction >= 0.0f) || !std::isfinite(material.friction) || !(material.restitution >= 0.0f) ||
        !(material.restitution <= 1.0f)) {
        return make_error(ErrorCode::InvalidArgument, "friction {} must be ≥ 0 and restitution {} in [0, 1]",
                          material.friction, material.restitution);
    }
    return {};
}

float body_mass(const BodyDesc& desc) noexcept {
    return desc.mass.value_or(desc.density * volume(desc.shape));
}

namespace {

bool is_unit_vector(math::Vec3 v) noexcept {
    return is_finite(v) && std::abs(math::length_squared(v) - 1.0f) < 1e-3f;
}

Result<void> validate_angles(const Limits& limits, float bound, std::string_view what) {
    if (!(limits.min <= limits.max) || !(limits.min >= -bound) || !(limits.max <= bound)) {
        return make_error(ErrorCode::InvalidArgument, "{} limits [{}, {}] must be ordered and within [-{}, {}]", what,
                          limits.min, limits.max, bound, bound);
    }
    return {};
}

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
