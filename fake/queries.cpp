// World's queries in the fake implementation: nothing is simulated, so nothing is hit.

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

namespace bytee::physics {

std::optional<Hit> World::raycast(math::Vec3 origin, math::Vec3 direction, float max_distance,
                                  [[maybe_unused]] const QueryFilter& filter) const noexcept {
    detail::assert_query(origin, direction, max_distance);
    return std::nullopt;
}

std::size_t World::raycast_all(math::Vec3 origin, math::Vec3 direction, float max_distance,
                               [[maybe_unused]] std::span<Hit> hits,
                               [[maybe_unused]] const QueryFilter& filter) const noexcept {
    detail::assert_query(origin, direction, max_distance);
    return 0;
}

std::optional<Hit> World::shape_cast(const Shape& shape, const math::Transform& start, math::Vec3 direction,
                                     float max_distance, [[maybe_unused]] const QueryFilter& filter) const noexcept {
    detail::assert_query_shape(shape);
    detail::assert_transform(start);
    detail::assert_query(start.translation, direction, max_distance);
    return std::nullopt;
}

std::size_t World::overlap(const Shape& shape, const math::Transform& where, [[maybe_unused]] std::span<BodyId> bodies,
                           [[maybe_unused]] const QueryFilter& filter) const noexcept {
    detail::assert_query_shape(shape);
    detail::assert_transform(where);
    return 0;
}

} // namespace bytee::physics
