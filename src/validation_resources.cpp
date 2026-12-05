// Validation of shape resources: triangle meshes and convex hulls.

#include "validation_rules.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <algorithm>

namespace bytee::physics::detail {

Result<void> validate(const MeshDesc& desc) {
    if (desc.vertices.size() < 3 || desc.triangles.empty()) {
        return make_error(ErrorCode::InvalidArgument, "a mesh needs at least 3 vertices and 1 triangle ({} and {})",
                          desc.vertices.size(), desc.triangles.size());
    }
    if (!std::ranges::all_of(desc.vertices, [](math::Vec3 v) { return is_finite(v); })) {
        return make_error(ErrorCode::InvalidArgument, "mesh vertices must be finite");
    }
    const std::size_t count = desc.vertices.size();
    for (std::size_t i = 0; i < desc.triangles.size(); ++i) {
        const Triangle& t = desc.triangles[i];
        if (t.a >= count || t.b >= count || t.c >= count) {
            return make_error(ErrorCode::InvalidArgument, "mesh triangle {} indexes past the {} vertices", i, count);
        }
        if (t.a == t.b || t.b == t.c || t.a == t.c) {
            return make_error(ErrorCode::InvalidArgument, "mesh triangle {} repeats a vertex", i);
        }
    }
    return {};
}

Result<void> validate(const ConvexHullDesc& desc) {
    if (desc.points.size() < 4) {
        return make_error(ErrorCode::InvalidArgument, "a convex hull needs at least 4 points ({})", desc.points.size());
    }
    if (!std::ranges::all_of(desc.points, [](math::Vec3 v) { return is_finite(v); })) {
        return make_error(ErrorCode::InvalidArgument, "convex hull points must be finite");
    }
    return {};
}

} // namespace bytee::physics::detail
