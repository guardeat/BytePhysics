// The Jolt engine: queries — raycasts, shape casts, overlaps. Nothing allocates: query shapes live on the stack and
// collectors write straight into the caller's spans.

#include "engine.hpp"
#include "query_filters.hpp"
#include "shapes.hpp"
#include "world_impl.hpp"

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <algorithm>

namespace bytee::physics::detail {

namespace {

// A ray hit as the API reports it: the body's id and its surface normal at the hit point.
Hit ray_hit(const WorldImpl& impl, const JPH::RRayCast& ray, const JPH::RayCastResult& result, float max_distance) {
    const JPH::BodyLockRead lock{impl.body_locks(), result.mBodyID};
    const JPH::Body& body = lock.GetBody();
    const JPH::RVec3 point = ray.GetPointOnRay(result.mFraction);
    return {.body = unpack_body(body.GetUserData()),
            .point = to_math(point),
            .normal = to_math(body.GetWorldSpaceSurfaceNormal(result.mSubShapeID2, point)),
            .distance = result.mFraction * max_distance};
}

// Keeps the nearest hits.size() hits, sorted nearest first; once full, farther hits are not even looked for.
class NearestRayHits final : public JPH::CastRayCollector {
private:
    const WorldImpl& impl_;
    const JPH::RRayCast& ray_;
    float max_distance_;
    std::span<Hit> hits_;
    std::size_t count_ = 0;

public:
    NearestRayHits(const WorldImpl& impl, const JPH::RRayCast& ray, float max_distance, std::span<Hit> hits)
        : impl_(impl)
        , ray_(ray)
        , max_distance_(max_distance)
        , hits_(hits) {}

    [[nodiscard]] std::size_t count() const noexcept { return count_; }

    void AddHit(const JPH::RayCastResult& result) override {
        const Hit hit = ray_hit(impl_, ray_, result, max_distance_);
        const auto kept_end = hits_.begin() + static_cast<std::ptrdiff_t>(count_);
        const auto position = std::ranges::upper_bound(hits_.begin(), kept_end, hit.distance, {}, &Hit::distance);
        if (count_ < hits_.size()) {
            ++count_;
        } else if (position == kept_end) {
            return;
        }
        std::shift_right(position, hits_.begin() + static_cast<std::ptrdiff_t>(count_), 1);
        *position = hit;
        if (count_ == hits_.size()) {
            UpdateEarlyOutFraction(hits_.back().distance / max_distance_);
        }
    }
};

// Writes each touched body once, until the span is full.
class OverlappingBodies final : public JPH::CollideShapeCollector {
private:
    const WorldImpl& impl_;
    std::span<BodyId> bodies_;
    std::size_t count_ = 0;

public:
    OverlappingBodies(const WorldImpl& impl, std::span<BodyId> bodies)
        : impl_(impl)
        , bodies_(bodies) {}

    [[nodiscard]] std::size_t count() const noexcept { return count_; }

    void AddHit(const JPH::CollideShapeResult& result) override {
        const BodyId body = unpack_body(impl_.body_interface().GetUserData(result.mBodyID2));
        const auto found = bodies_.first(count_);
        if (std::ranges::find(found, body) != found.end()) {
            return;
        }
        bodies_[count_++] = body;
        if (count_ == bodies_.size()) {
            ForceEarlyOut();
        }
    }
};

JPH::RRayCast make_ray(math::Vec3 origin, math::Vec3 direction, float max_distance) noexcept {
    return {to_jolt(origin), to_jolt(direction * max_distance)};
}

JPH::RMat44 to_jolt_matrix(const math::Transform& transform) noexcept {
    return JPH::RMat44::sRotationTranslation(to_jolt(transform.rotation), to_jolt(transform.translation));
}

} // namespace

namespace engine {

std::optional<Hit> raycast(const WorldImpl& impl, math::Vec3 origin, math::Vec3 direction, float max_distance,
                           const QueryFilter& filter) noexcept {
    const JPH::RRayCast ray = make_ray(origin, direction, max_distance);
    const JoltQueryFilter jolt_filter{impl, filter};
    JPH::RayCastResult result;
    if (!impl.system.GetNarrowPhaseQueryNoLock().CastRay(ray, result, jolt_filter.broad_phase, jolt_filter.layers,
                                                         jolt_filter.bodies)) {
        return std::nullopt;
    }
    return ray_hit(impl, ray, result, max_distance);
}

std::size_t raycast_all(const WorldImpl& impl, math::Vec3 origin, math::Vec3 direction, float max_distance,
                        std::span<Hit> hits, const QueryFilter& filter) noexcept {
    const JPH::RRayCast ray = make_ray(origin, direction, max_distance);
    const JoltQueryFilter jolt_filter{impl, filter};
    NearestRayHits collector{impl, ray, max_distance, hits};
    impl.system.GetNarrowPhaseQueryNoLock().CastRay(ray, JPH::RayCastSettings{}, collector, jolt_filter.broad_phase,
                                                    jolt_filter.layers, jolt_filter.bodies);
    return collector.count();
}

std::optional<Hit> shape_cast(const WorldImpl& impl, const Shape& shape, const math::Transform& start,
                              math::Vec3 direction, float max_distance, const QueryFilter& filter) noexcept {
    const StackShape cast_shape{impl.core, shape};
    const JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform(
        &cast_shape.get(), JPH::Vec3::sOne(), to_jolt_matrix(start), to_jolt(direction * max_distance));
    JPH::ShapeCastSettings settings;
    settings.mReturnDeepestPoint = true; // a cast that starts touching reports where it touches most
    const JoltQueryFilter jolt_filter{impl, filter};
    JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
    impl.system.GetNarrowPhaseQueryNoLock().CastShape(cast, settings, JPH::RVec3::sZero(), collector,
                                                      jolt_filter.broad_phase, jolt_filter.layers, jolt_filter.bodies);
    if (!collector.HadHit()) {
        return std::nullopt;
    }
    const JPH::ShapeCastResult& result = collector.mHit;
    return Hit{.body = unpack_body(impl.body_interface().GetUserData(result.mBodyID2)),
               .point = to_math(result.mContactPointOn2),
               .normal = to_math(-result.mPenetrationAxis.NormalizedOr(JPH::Vec3::sAxisY())),
               .distance = result.mFraction * max_distance};
}

std::size_t overlap(const WorldImpl& impl, const Shape& shape, const math::Transform& where, std::span<BodyId> bodies,
                    const QueryFilter& filter) noexcept {
    const StackShape query_shape{impl.core, shape};
    const JPH::Shape& jolt_shape = query_shape.get();
    const JPH::RMat44 center_of_mass = to_jolt_matrix(where).PreTranslated(jolt_shape.GetCenterOfMass());
    const JoltQueryFilter jolt_filter{impl, filter};
    OverlappingBodies collector{impl, bodies};
    impl.system.GetNarrowPhaseQueryNoLock().CollideShape(
        &jolt_shape, JPH::Vec3::sOne(), center_of_mass, JPH::CollideShapeSettings{}, JPH::RVec3::sZero(), collector,
        jolt_filter.broad_phase, jolt_filter.layers, jolt_filter.bodies);
    return collector.count();
}

} // namespace engine

} // namespace bytee::physics::detail
