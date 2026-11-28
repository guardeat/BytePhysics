#include "shapes.hpp"

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <algorithm>
#include <variant>

namespace bytee::physics::detail {

namespace {

struct MakeShape {
    JPH::Ref<JPH::Shape> operator()(const Sphere& sphere) const { return new JPH::SphereShape(sphere.radius); }
    JPH::Ref<JPH::Shape> operator()(const Box& box) const {
        // Jolt rounds a box's edges by its convex radius, which must not exceed the smallest half extent.
        const math::Vec3 h = box.half_extents;
        const float convex_radius = std::min({JPH::cDefaultConvexRadius, h.x, h.y, h.z});
        return new JPH::BoxShape(to_jolt(h), convex_radius);
    }
    JPH::Ref<JPH::Shape> operator()(const Capsule& capsule) const {
        return new JPH::CapsuleShape(capsule.half_height, capsule.radius);
    }
};

} // namespace

JPH::Ref<JPH::Shape> make_shape(const Shape& shape) {
    return std::visit(MakeShape{}, shape);
}

} // namespace bytee::physics::detail
