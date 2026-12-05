#include "shapes.hpp"

#include <algorithm>
#include <type_traits>

namespace bytee::physics::detail {

namespace {

struct MakeShape {
    const JoltCore& core;

    JPH::Ref<JPH::Shape> operator()(const Sphere& sphere) const { return new JPH::SphereShape(sphere.radius); }
    JPH::Ref<JPH::Shape> operator()(const Box& box) const {
        return new JPH::BoxShape(to_jolt(box.half_extents), box_convex_radius(box));
    }
    JPH::Ref<JPH::Shape> operator()(const Capsule& capsule) const {
        return new JPH::CapsuleShape(capsule.half_height, capsule.radius);
    }
    JPH::Ref<JPH::Shape> operator()(const ConvexHull& hull) const { return core.convex_hulls[hull.hull].engine.shape; }
    JPH::Ref<JPH::Shape> operator()(const Mesh& mesh) const { return core.meshes[mesh.mesh].engine.shape; }
};

} // namespace

JPH::Ref<JPH::Shape> make_shape(const JoltCore& core, const Shape& shape) {
    return std::visit(MakeShape{core}, shape);
}

float box_convex_radius(const Box& box) noexcept {
    const math::Vec3 h = box.half_extents;
    return std::min({JPH::cDefaultConvexRadius, h.x, h.y, h.z});
}

StackShape::StackShape(const JoltCore& core, const Shape& shape) noexcept {
    std::visit(
        [this, &core](const auto& api_shape) {
            using ApiShape = std::decay_t<decltype(api_shape)>;
            JPH::Shape* made = nullptr;
            if constexpr (std::is_same_v<ApiShape, Sphere>) {
                made = &storage_.emplace<JPH::SphereShape>(api_shape.radius);
            } else if constexpr (std::is_same_v<ApiShape, Box>) {
                made = &storage_.emplace<JPH::BoxShape>(to_jolt(api_shape.half_extents), box_convex_radius(api_shape));
            } else if constexpr (std::is_same_v<ApiShape, Capsule>) {
                made = &storage_.emplace<JPH::CapsuleShape>(api_shape.half_height, api_shape.radius);
            } else if constexpr (std::is_same_v<ApiShape, ConvexHull>) {
                shape_ = core.convex_hulls[api_shape.hull].engine.shape.GetPtr();
                return;
            } else {
                static_assert(std::is_same_v<ApiShape, Mesh>);
                shape_ = core.meshes[api_shape.mesh].engine.shape.GetPtr(); // never a query shape (asserted)
                return;
            }
            made->SetEmbedded();
            shape_ = made;
        },
        shape);
}

} // namespace bytee::physics::detail
