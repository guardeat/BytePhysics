// World's queries shared by every implementation: argument checks; the engine answers.

#include "engine.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

namespace bytee::physics {

namespace {

void assert_filter([[maybe_unused]] const detail::WorldImpl& impl, const QueryFilter& filter) noexcept {
    if (filter.ignore_articulation) {
        impl.core.articulations.assert_contains(*filter.ignore_articulation);
    }
}

} // namespace

std::optional<Hit> World::raycast(math::Vec3 origin, math::Vec3 direction, float max_distance,
                                  const QueryFilter& filter) const noexcept {
    detail::assert_query(origin, direction, max_distance);
    assert_filter(*impl_, filter);
    return detail::engine::raycast(*impl_, origin, direction, max_distance, filter);
}

std::size_t World::raycast_all(math::Vec3 origin, math::Vec3 direction, float max_distance, std::span<Hit> hits,
                               const QueryFilter& filter) const noexcept {
    detail::assert_query(origin, direction, max_distance);
    assert_filter(*impl_, filter);
    return hits.empty() ? 0 : detail::engine::raycast_all(*impl_, origin, direction, max_distance, hits, filter);
}

std::optional<Hit> World::shape_cast(const Shape& shape, const math::Transform& start, math::Vec3 direction,
                                     float max_distance, const QueryFilter& filter) const noexcept {
    detail::assert_query_shape(shape);
    detail::assert_transform(start);
    detail::assert_query(start.translation, direction, max_distance);
    assert_filter(*impl_, filter);
    return detail::engine::shape_cast(*impl_, shape, start, direction, max_distance, filter);
}

std::size_t World::overlap(const Shape& shape, const math::Transform& where, std::span<BodyId> bodies,
                           const QueryFilter& filter) const noexcept {
    detail::assert_query_shape(shape);
    detail::assert_transform(where);
    assert_filter(*impl_, filter);
    return bodies.empty() ? 0 : detail::engine::overlap(*impl_, shape, where, bodies, filter);
}

} // namespace bytee::physics
