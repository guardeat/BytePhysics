// World's queries in the fake implementation: they answer from the scripted hits and overlaps (fake.hpp), filtered
// like real answers.

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <algorithm>

namespace bytee::physics {

namespace {

// The first scripted hit (nearest first) within `max_distance` that passes `filter`.
std::optional<Hit> nearest(const detail::WorldImpl& impl, std::span<const Hit> hits, float max_distance,
                           const QueryFilter& filter) noexcept {
    for (const Hit& hit : hits) {
        if (hit.distance <= max_distance && detail::passes(impl, hit.body, filter)) {
            return hit;
        }
    }
    return std::nullopt;
}

} // namespace

std::optional<Hit> World::raycast(math::Vec3 origin, math::Vec3 direction, float max_distance,
                                  const QueryFilter& filter) const noexcept {
    detail::assert_query(origin, direction, max_distance);
    return nearest(*impl_, impl_->ray_hits, max_distance, filter);
}

std::size_t World::raycast_all(math::Vec3 origin, math::Vec3 direction, float max_distance, std::span<Hit> hits,
                               const QueryFilter& filter) const noexcept {
    detail::assert_query(origin, direction, max_distance);
    std::size_t count = 0;
    for (const Hit& hit : impl_->ray_hits) {
        if (count == hits.size()) {
            break;
        }
        if (hit.distance <= max_distance && detail::passes(*impl_, hit.body, filter)) {
            hits[count++] = hit;
        }
    }
    return count;
}

std::optional<Hit> World::shape_cast(const Shape& shape, const math::Transform& start, math::Vec3 direction,
                                     float max_distance, const QueryFilter& filter) const noexcept {
    detail::assert_query_shape(shape);
    detail::assert_transform(start);
    detail::assert_query(start.translation, direction, max_distance);
    return nearest(*impl_, impl_->shape_cast_hits, max_distance, filter);
}

std::size_t World::overlap(const Shape& shape, const math::Transform& where, std::span<BodyId> bodies,
                           const QueryFilter& filter) const noexcept {
    detail::assert_query_shape(shape);
    detail::assert_transform(where);
    std::size_t count = 0;
    for (const BodyId body : impl_->overlaps) {
        if (count == bodies.size()) {
            break;
        }
        if (detail::passes(*impl_, body, filter)) {
            bodies[count++] = body;
        }
    }
    return count;
}

} // namespace bytee::physics
