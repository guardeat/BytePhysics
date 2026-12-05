// shapes.hpp: primitive volumes.

#include <bytee/math/scalar.hpp>
#include <bytee/physics/shapes.hpp>

#include <doctest/doctest.h>

namespace physics = bytee::physics;
namespace math = bytee::math;

TEST_CASE("Shape volumes") {
    CHECK(physics::volume(physics::Sphere{.radius = 2.0f}) == doctest::Approx(32.0f / 3.0f * math::k_pi));
    CHECK(physics::volume(physics::Box{.half_extents = {1.0f, 2.0f, 3.0f}}) == doctest::Approx(48.0f));
    // A cylinder of height 2 and two hemispheres (one sphere) of radius 1.
    CHECK(physics::volume(physics::Capsule{.radius = 1.0f, .half_height = 1.0f}) ==
          doctest::Approx(2.0f * math::k_pi + 4.0f / 3.0f * math::k_pi));
}
