// World's shape resource functions shared by every implementation: validation, ids and users; the engine cooks the
// shapes.

#include "engine.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <utility>

namespace bytee::physics {

namespace {

struct Volume {
    const detail::WorldImpl& impl;

    float operator()(const Sphere& sphere) const noexcept { return physics::volume(sphere); }
    float operator()(const Box& box) const noexcept { return physics::volume(box); }
    float operator()(const Capsule& capsule) const noexcept { return physics::volume(capsule); }
    float operator()(const ConvexHull& hull) const noexcept { return impl.core.convex_hulls[hull.hull].volume; }
    float operator()(const Mesh&) const noexcept { return 0.0f; }
};

} // namespace

Result<MeshId> World::create_mesh(const MeshDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    if (Result<void> valid = detail::validate(desc); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::optional<MeshId> mesh = impl.core.meshes.insert({});
    if (!mesh) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} meshes already",
                          impl.core.meshes.capacity());
    }
    if (Result<void> cooked = detail::engine::create_mesh(impl, *mesh, desc); !cooked) {
        impl.core.meshes.erase(*mesh);
        return std::unexpected{std::move(cooked.error())};
    }
    return *mesh;
}

void World::destroy_mesh(MeshId mesh) noexcept {
    BYTEE_PHYSICS_ASSERT(impl_->core.meshes[mesh].users == 0, "destroy_mesh: {} bodies still use the mesh",
                         impl_->core.meshes[mesh].users);
    detail::engine::destroy_mesh(*impl_, mesh);
    impl_->core.meshes.erase(mesh);
}

bool World::contains(MeshId mesh) const noexcept {
    return impl_->core.meshes.contains(mesh);
}

Result<ConvexHullId> World::create_convex_hull(const ConvexHullDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    if (Result<void> valid = detail::validate(desc); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::optional<ConvexHullId> hull = impl.core.convex_hulls.insert({});
    if (!hull) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} convex hulls already",
                          impl.core.convex_hulls.capacity());
    }
    Result<float> cooked = detail::engine::create_convex_hull(impl, *hull, desc);
    // A flat hull (points in one plane) has no volume: no mass from a density, nothing to stand on edge-on.
    constexpr float k_min_volume = 1e-9f; // m³: a millimeter cube
    if (cooked && !(*cooked > k_min_volume)) {
        detail::engine::destroy_convex_hull(impl, *hull);
        cooked =
            make_error(ErrorCode::InvalidArgument, "convex hull: the {} points lie in one plane", desc.points.size());
    }
    if (!cooked) {
        impl.core.convex_hulls.erase(*hull);
        return std::unexpected{std::move(cooked.error())};
    }
    impl.core.convex_hulls[*hull].volume = *cooked;
    return *hull;
}

void World::destroy_convex_hull(ConvexHullId hull) noexcept {
    BYTEE_PHYSICS_ASSERT(impl_->core.convex_hulls[hull].users == 0,
                         "destroy_convex_hull: {} bodies still use the convex hull",
                         impl_->core.convex_hulls[hull].users);
    detail::engine::destroy_convex_hull(*impl_, hull);
    impl_->core.convex_hulls.erase(hull);
}

bool World::contains(ConvexHullId hull) const noexcept {
    return impl_->core.convex_hulls.contains(hull);
}

float World::volume(const Shape& shape) const noexcept {
    return std::visit(Volume{*impl_}, shape);
}

} // namespace bytee::physics
