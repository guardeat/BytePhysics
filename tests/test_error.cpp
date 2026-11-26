// error.hpp: Result<T> and make_error.

#include <bytee/physics/error.hpp>

#include <doctest/doctest.h>

namespace physics = bytee::physics;

namespace {

physics::Result<float> positive_radius(float radius) {
    if (radius <= 0.0f) {
        return physics::make_error(physics::ErrorCode::InvalidArgument, "radius {} is not positive", radius);
    }
    return radius;
}

} // namespace

TEST_CASE("Result carries either a value or a formatted error") {
    const physics::Result<float> good = positive_radius(0.5f);
    REQUIRE(good.has_value());
    CHECK(*good == 0.5f);

    const physics::Result<float> bad = positive_radius(-2.0f);
    REQUIRE_FALSE(bad.has_value());
    CHECK(bad.error().code == physics::ErrorCode::InvalidArgument);
    CHECK(bad.error().message == "radius -2 is not positive");
}

TEST_CASE("Error codes have readable names") {
    CHECK(physics::to_string(physics::ErrorCode::InvalidArgument) == "invalid argument");
    CHECK(physics::to_string(physics::ErrorCode::CapacityExceeded) == "capacity exceeded");
}
