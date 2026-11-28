#pragma once

// Private to bytee::physics_jolt: API shapes as Jolt shapes.

#include "jolt.hpp"

#include <bytee/physics/shapes.hpp>

#include <Jolt/Physics/Collision/Shape/Shape.h>

namespace bytee::physics::detail {

// A valid shape (validate(Shape)) as a Jolt shape.
[[nodiscard]] JPH::Ref<JPH::Shape> make_shape(const Shape& shape);

} // namespace bytee::physics::detail
