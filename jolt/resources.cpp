// The Jolt engine: shape resources — triangle meshes and convex hulls, cooked once.

#include "engine.hpp"
#include "world_impl.hpp"

#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>

namespace bytee::physics::detail::engine {

Result<void> create_mesh(WorldImpl& impl, MeshId mesh, const MeshDesc& desc) {
    JPH::VertexList vertices;
    vertices.reserve(desc.vertices.size());
    for (const math::Vec3 v : desc.vertices) {
        vertices.push_back(JPH::Float3{v.x, v.y, v.z});
    }
    JPH::IndexedTriangleList triangles;
    triangles.reserve(desc.triangles.size());
    for (const Triangle& t : desc.triangles) {
        triangles.push_back(JPH::IndexedTriangle{t.a, t.b, t.c});
    }
    const JPH::MeshShapeSettings settings{std::move(vertices), std::move(triangles)};
    const JPH::ShapeSettings::ShapeResult cooked = settings.Create();
    if (cooked.HasError()) {
        return make_error(ErrorCode::InvalidArgument, "mesh: {}", cooked.GetError().c_str());
    }
    impl.core.meshes[mesh].engine.shape = cooked.Get();
    return {};
}

void destroy_mesh(WorldImpl&, MeshId) noexcept {}

Result<float> create_convex_hull(WorldImpl& impl, ConvexHullId hull, const ConvexHullDesc& desc) {
    JPH::Array<JPH::Vec3> points;
    points.reserve(desc.points.size());
    for (const math::Vec3 p : desc.points) {
        points.push_back(to_jolt(p));
    }
    const JPH::ConvexHullShapeSettings settings{points};
    const JPH::ShapeSettings::ShapeResult cooked = settings.Create();
    if (cooked.HasError()) {
        return make_error(ErrorCode::InvalidArgument, "convex hull: {}", cooked.GetError().c_str());
    }
    impl.core.convex_hulls[hull].engine.shape = cooked.Get();
    return cooked.Get()->GetVolume();
}

void destroy_convex_hull(WorldImpl&, ConvexHullId) noexcept {}

} // namespace bytee::physics::detail::engine
