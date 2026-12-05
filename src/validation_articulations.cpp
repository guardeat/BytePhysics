// Validation of articulations and their drives.

#include "validation_rules.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/physics/detail/validation.hpp>

#include <span>
#include <variant>

namespace bytee::physics::detail {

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
    if (std::holds_alternative<Mesh>(part.shape)) {
        return make_error(ErrorCode::InvalidArgument, "part {}: a mesh cannot move (use a convex hull)", index);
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

} // namespace bytee::physics::detail
