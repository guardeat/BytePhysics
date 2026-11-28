#include "shapes.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <algorithm>
#include <type_traits>

namespace bytee::physics::detail {

namespace {

struct MakeShape {
    JPH::Ref<JPH::Shape> operator()(const Sphere& sphere) const { return new JPH::SphereShape(sphere.radius); }
    JPH::Ref<JPH::Shape> operator()(const Box& box) const {
        return new JPH::BoxShape(to_jolt(box.half_extents), box_convex_radius(box));
    }
    JPH::Ref<JPH::Shape> operator()(const Capsule& capsule) const {
        return new JPH::CapsuleShape(capsule.half_height, capsule.radius);
    }
};

} // namespace

JPH::Ref<JPH::Shape> make_shape(const Shape& shape) {
    return std::visit(MakeShape{}, shape);
}

float box_convex_radius(const Box& box) noexcept {
    const math::Vec3 h = box.half_extents;
    return std::min({JPH::cDefaultConvexRadius, h.x, h.y, h.z});
}

StackShape::StackShape(const Shape& shape) noexcept {
    assert_query_shape(shape);
    JPH::Shape& jolt_shape = std::visit(
        [this](const auto& api_shape) -> JPH::Shape& {
            using ApiShape = std::decay_t<decltype(api_shape)>;
            if constexpr (std::is_same_v<ApiShape, Sphere>) {
                return storage_.emplace<JPH::SphereShape>(api_shape.radius);
            } else if constexpr (std::is_same_v<ApiShape, Box>) {
                return storage_.emplace<JPH::BoxShape>(to_jolt(api_shape.half_extents), box_convex_radius(api_shape));
            } else {
                return storage_.emplace<JPH::CapsuleShape>(api_shape.half_height, api_shape.radius);
            }
        },
        shape);
    jolt_shape.SetEmbedded();
    shape_ = &jolt_shape;
}

} // namespace bytee::physics::detail
