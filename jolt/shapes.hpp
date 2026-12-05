#pragma once

// Private to bytee::physics_jolt: API shapes as Jolt shapes. Primitives are made on demand; meshes and convex hulls
// are the world's cooked resources (records.hpp).

#include "jolt.hpp"
#include "records.hpp"

#include <bytee/physics/shapes.hpp>

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <variant>

namespace bytee::physics::detail {

// A valid shape (validate(Shape), its resources alive) as a Jolt shape, for a body.
[[nodiscard]] JPH::Ref<JPH::Shape> make_shape(const JoltCore& core, const Shape& shape);

// A valid query shape as a Jolt shape without allocating, for one query: primitives on the stack (Jolt's "embedded"
// shapes are never reference-counted away), convex hulls the world's own. Neither copied nor moved: Jolt refers to it
// by address.
class StackShape {
private:
    std::variant<std::monostate, JPH::SphereShape, JPH::BoxShape, JPH::CapsuleShape> storage_;
    const JPH::Shape* shape_ = nullptr; // the alternative in storage_, or a convex hull resource

public:
    StackShape(const JoltCore& core, const Shape& shape) noexcept;
    StackShape(const StackShape&) = delete;
    StackShape& operator=(const StackShape&) = delete;

    [[nodiscard]] const JPH::Shape& get() const noexcept { return *shape_; }
};

// Jolt rounds a box's edges by its convex radius, which must not exceed the smallest half extent.
[[nodiscard]] float box_convex_radius(const Box& box) noexcept;

} // namespace bytee::physics::detail
