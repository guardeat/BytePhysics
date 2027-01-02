// Validation of worlds, shapes, materials and bodies (the other areas: validation_*.cpp).

#include "validation_rules.hpp"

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
    if (desc.threads == 0 || desc.threads > World::k_max_threads) {
        return make_error(ErrorCode::InvalidArgument, "{} threads: a step uses 1 to {}", desc.threads,
                          World::k_max_threads);
    }
    return {};
}

namespace {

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
    Result<void> operator()(const ConvexHull& hull) const {
        if (!hull.hull.is_valid()) {
            return make_error(ErrorCode::InvalidArgument, "the convex hull id is invalid");
        }
        return {};
    }
    Result<void> operator()(const Mesh& mesh) const {
        if (!mesh.mesh.is_valid()) {
            return make_error(ErrorCode::InvalidArgument, "the mesh id is invalid");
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
    if (std::holds_alternative<Mesh>(desc.shape) && desc.motion != MotionType::Static) {
        return make_error(ErrorCode::InvalidArgument, "a mesh body must be static (use a convex hull to move)");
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
    return validate(desc.material);
}

Result<void> validate(const Material& material) {
    if (!(material.friction >= 0.0f) || !std::isfinite(material.friction) || !(material.restitution >= 0.0f) ||
        !(material.restitution <= 1.0f)) {
        return make_error(ErrorCode::InvalidArgument, "friction {} must be ≥ 0 and restitution {} in [0, 1]",
                          material.friction, material.restitution);
    }
    return {};
}

} // namespace bytee::physics::detail
