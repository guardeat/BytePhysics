// layers.hpp: CollisionMatrix.

#include <bytee/physics/layers.hpp>

#include <doctest/doctest.h>

#include <format>

namespace physics = bytee::physics;

TEST_CASE("A new matrix has the default layer, colliding with itself") {
    const physics::CollisionMatrix layers;
    REQUIRE(layers.size() == 1);
    CHECK(layers.name(physics::Layer{}) == "default");
    CHECK(layers.collides(physics::Layer{}, physics::Layer{}));
    CHECK(layers.find("default") == physics::Layer{});
}

TEST_CASE("Added layers collide with every layer until told otherwise; the matrix is symmetric") {
    physics::CollisionMatrix layers;
    const physics::Layer scenery = *layers.add("scenery");
    const physics::Layer props = *layers.add("props");
    CHECK(layers.collides(scenery, props));
    CHECK(layers.collides(props, physics::Layer{}));
    CHECK(layers.collides(props, props));

    layers.set(props, scenery, false);
    CHECK_FALSE(layers.collides(scenery, props));
    CHECK_FALSE(layers.collides(props, scenery));
    CHECK(layers.collides(scenery, scenery));

    layers.set(scenery, props, true);
    CHECK(layers.collides(props, scenery));
    CHECK(layers.find("props") == props);
    CHECK_FALSE(layers.find("missing").has_value());
}

TEST_CASE("Layer names must be new and not empty") {
    physics::CollisionMatrix layers;
    REQUIRE(layers.add("props").has_value());
    const physics::Result<physics::Layer> duplicate = layers.add("props");
    REQUIRE_FALSE(duplicate.has_value());
    CHECK(duplicate.error().code == physics::ErrorCode::InvalidArgument);
    CHECK(duplicate.error().message == "layer 'props' exists already");
    CHECK(layers.add("").error().code == physics::ErrorCode::InvalidArgument);
}

TEST_CASE("A matrix holds at most k_max_layers layers") {
    physics::CollisionMatrix layers;
    for (std::size_t i = 1; i < physics::CollisionMatrix::k_max_layers; ++i) {
        REQUIRE(layers.add(std::format("layer {}", i)).has_value());
    }
    const physics::Layer last{static_cast<std::uint8_t>(physics::CollisionMatrix::k_max_layers - 1)};
    CHECK(layers.collides(last, physics::Layer{}));
    const physics::Result<physics::Layer> full = layers.add("one too many");
    REQUIRE_FALSE(full.has_value());
    CHECK(full.error().code == physics::ErrorCode::CapacityExceeded);
}
