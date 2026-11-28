// Validation of characters.

#include "validation_rules.hpp"

#include <bytee/math/scalar.hpp>
#include <bytee/physics/detail/validation.hpp>

namespace bytee::physics::detail {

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
