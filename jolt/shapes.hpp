#pragma once

// Private to bytee::physics_jolt: API shapes as Jolt shapes.

#include "jolt.hpp"

#include <bytee/physics/shapes.hpp>

#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <variant>

namespace bytee::physics::detail {

// A valid shape (validate(Shape)) as a Jolt shape, for a body.
[[nodiscard]] JPH::Ref<JPH::Shape> make_shape(const Shape& shape);

// A valid shape as a Jolt shape on the stack, for one query: no allocation (Jolt's "embedded" shapes are never
// reference-counted away). Neither copied nor moved: Jolt refers to it by address.
class StackShape {
private:
    std::variant<std::monostate, JPH::SphereShape, JPH::BoxShape, JPH::CapsuleShape> storage_;
    const JPH::Shape* shape_ = nullptr; // the alternative in storage_

public:
    explicit StackShape(const Shape& shape) noexcept;
    StackShape(const StackShape&) = delete;
    StackShape& operator=(const StackShape&) = delete;

    [[nodiscard]] const JPH::Shape& get() const noexcept { return *shape_; }
};

// Jolt rounds a box's edges by its convex radius, which must not exceed the smallest half extent.
[[nodiscard]] float box_convex_radius(const Box& box) noexcept;

} // namespace bytee::physics::detail
