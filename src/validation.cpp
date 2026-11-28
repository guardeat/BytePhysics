#include <bytee/physics/detail/validation.hpp>

namespace bytee::physics::detail {

Result<void> validate(const WorldDesc& desc) {
    if (!is_finite(desc.gravity)) {
        return make_error(ErrorCode::InvalidArgument, "gravity ({}, {}, {}) is not finite", desc.gravity.x,
                          desc.gravity.y, desc.gravity.z);
    }
    const WorldCapacity& capacity = desc.capacity;
    if (capacity.bodies == 0 || capacity.body_pairs == 0 || capacity.contact_constraints == 0) {
        return make_error(ErrorCode::InvalidArgument,
                          "every capacity must be positive (bodies {}, body pairs {}, contact constraints {})",
                          capacity.bodies, capacity.body_pairs, capacity.contact_constraints);
    }
    if (desc.threads > World::k_max_threads) {
        return make_error(ErrorCode::InvalidArgument, "{} threads: a world uses at most {}", desc.threads,
                          World::k_max_threads);
    }
    return {};
}

} // namespace bytee::physics::detail
