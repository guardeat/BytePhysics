#pragma once

// Private to bytee::physics_jolt: a QueryFilter as Jolt's query filters.

#include "layer_filters.hpp"
#include "world_impl.hpp"

#include <bytee/physics/query.hpp>

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <algorithm>

namespace bytee::physics::detail {

class LayerMaskFilter final : public JPH::ObjectLayerFilter {
private:
    LayerMask layers_;

public:
    explicit LayerMaskFilter(LayerMask layers) noexcept
        : layers_(layers) {}
    bool ShouldCollide(JPH::ObjectLayer layer) const override { return layers_.contains(api_layer(layer)); }
};

class IgnoredBodiesFilter final : public JPH::BodyFilter {
private:
    std::span<const BodyId> ignore_;

public:
    explicit IgnoredBodiesFilter(std::span<const BodyId> ignore) noexcept
        : ignore_(ignore) {}
    bool ShouldCollideLocked(const JPH::Body& body) const override {
        return std::ranges::find(ignore_, unpack_body(body.GetUserData())) == ignore_.end();
    }
};

// Both filters of one query.
struct JoltQueryFilter {
    JPH::BroadPhaseLayerFilter broad_phase; // every broad-phase layer
    LayerMaskFilter layers;
    IgnoredBodiesFilter bodies;

    explicit JoltQueryFilter(const QueryFilter& filter) noexcept
        : layers(filter.layers)
        , bodies(filter.ignore) {}
};

} // namespace bytee::physics::detail
