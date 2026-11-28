#pragma once

// Private to BytePhysics: small rules shared by the validation sources.

#include <bytee/physics/detail/validation.hpp>

#include <cmath>
#include <string_view>

namespace bytee::physics::detail {

[[nodiscard]] inline bool is_positive(float value) noexcept {
    return value > 0.0f && std::isfinite(value);
}

[[nodiscard]] inline bool is_unit_vector(math::Vec3 v) noexcept {
    return is_finite(v) && std::abs(math::length_squared(v) - 1.0f) < 1e-3f;
}

[[nodiscard]] inline Result<void> validate_angles(const Limits& limits, float bound, std::string_view what) {
    if (!(limits.min <= limits.max) || !(limits.min >= -bound) || !(limits.max <= bound)) {
        return make_error(ErrorCode::InvalidArgument, "{} limits [{}, {}] must be ordered and within [-{}, {}]", what,
                          limits.min, limits.max, bound, bound);
    }
    return {};
}

} // namespace bytee::physics::detail
