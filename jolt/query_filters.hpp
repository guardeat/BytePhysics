#pragma once

// Private to bytee::physics_jolt: a QueryFilter as Jolt's query filters.

#include "layer_filters.hpp"
#include "world_impl.hpp"

#include <bytee/physics/query.hpp>

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <algorithm>
#include <optional>

namespace bytee::physics::detail {

class LayerMaskFilter final : public JPH::ObjectLayerFilter {
private:
    LayerMask layers_;

public:
    explicit LayerMaskFilter(LayerMask layers) noexcept
        : layers_(layers) {}
    bool ShouldCollide(JPH::ObjectLayer layer) const override { return layers_.contains(api_layer(layer)); }
};

// Ignores the listed bodies and, by its Jolt collision group, an articulation's parts.
class IgnoredBodiesFilter final : public JPH::BodyFilter {
private:
    std::span<const BodyId> ignore_;
    std::optional<JPH::CollisionGroup::GroupID> ignore_group_;
    bool sensors_;

public:
    IgnoredBodiesFilter(std::span<const BodyId> ignore, std::optional<JPH::CollisionGroup::GroupID> group,
                        bool sensors) noexcept
        : ignore_(ignore)
        , ignore_group_(group)
        , sensors_(sensors) {}
    bool ShouldCollideLocked(const JPH::Body& body) const override {
        if (body.IsSensor() && !sensors_) {
            return false;
        }
        if (ignore_group_ && body.GetCollisionGroup().GetGroupID() == *ignore_group_) {
            return false;
        }
        return std::ranges::find(ignore_, unpack_body(body.GetUserData())) == ignore_.end();
    }
};

// Both filters of one query.
struct JoltQueryFilter {
    JPH::BroadPhaseLayerFilter broad_phase; // every broad-phase layer
    LayerMaskFilter layers;
    IgnoredBodiesFilter bodies;

    JoltQueryFilter(const WorldImpl& impl, const QueryFilter& filter) noexcept
        : layers(filter.layers)
        , bodies(filter.ignore, ignored_group(impl, filter), filter.sensors) {}

private:
    static std::optional<JPH::CollisionGroup::GroupID> ignored_group(const WorldImpl& impl,
                                                                     const QueryFilter& filter) noexcept {
        if (!filter.ignore_articulation) {
            return std::nullopt;
        }
        return collision_group(impl.jolt_id(impl.core.articulations[*filter.ignore_articulation].parts.front()));
    }
};

} // namespace bytee::physics::detail
