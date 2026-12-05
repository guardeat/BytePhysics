// Jolt: meshes and convex hulls in the simulation and in queries.

#include "support/resources.hpp"
#include "support/scene.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

namespace physics = bytee::physics;
namespace math = bytee::math;
using bytee::tests::add_floor;
using bytee::tests::cube_points;
using bytee::tests::FlatSquare;
using bytee::tests::run;

TEST_CASE("A ball rests on a mesh floor; a ray hits the mesh with its face's normal") {
    physics::World world = *physics::World::create();
    const FlatSquare square{10.0f};
    const physics::MeshId ground = *world.create_mesh(square.desc());
    const physics::BodyId floor =
        *world.create_body({.shape = physics::Mesh{ground}, .motion = physics::MotionType::Static});
    const physics::BodyId ball = *world.create_body(
        {.shape = physics::Sphere{.radius = 0.2f}, .transform = {.translation = {1.0f, 2.0f, 1.0f}}});
    run(world, 2.0f);
    CHECK(world.transform(ball).translation.y == doctest::Approx(0.2f).epsilon(0.05));

    const std::optional<physics::Hit> hit = world.raycast({-3.0f, 5.0f, 2.0f}, -math::axis::y, 10.0f);
    REQUIRE(hit.has_value());
    CHECK(hit->body == floor);
    CHECK(hit->point.y == doctest::Approx(0.0f).epsilon(1e-3));
    CHECK(math::approx_equal(hit->normal, math::axis::y, 1e-3f));
}

TEST_CASE("A convex hull falls, lands flat and is found by queries") {
    physics::World world = *physics::World::create();
    add_floor(world);
    const auto points = cube_points(0.5f);
    const physics::ConvexHullId cube = *world.create_convex_hull({.points = points});
    const physics::BodyId crate =
        *world.create_body({.shape = physics::ConvexHull{cube}, .transform = {.translation = {0.0f, 2.0f, 0.0f}}});
    run(world, 2.0f);
    CHECK(world.transform(crate).translation.y == doctest::Approx(0.5f).epsilon(0.03));

    // A convex hull as a query shape: sweeping the same cube down onto the crate.
    const std::optional<physics::Hit> hit =
        world.shape_cast(physics::ConvexHull{cube}, {.translation = {0.0f, 5.0f, 0.0f}}, -math::axis::y, 10.0f);
    REQUIRE(hit.has_value());
    CHECK(hit->body == crate);
    CHECK(hit->distance == doctest::Approx(3.5f).epsilon(0.03));
}
