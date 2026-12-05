// Contract: meshes and convex hulls — creation, ids, validation, capacity, users and volumes.

#include "support/ragdoll.hpp"
#include "support/resources.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <array>
#include <limits>

namespace physics = bytee::physics;
namespace math = bytee::math;
using bytee::tests::cube_points;
using bytee::tests::FlatSquare;

TEST_CASE("Meshes and convex hulls are created, used by bodies and destroyed") {
    physics::World world = *physics::World::create();
    const FlatSquare square{10.0f};
    const physics::MeshId ground = *world.create_mesh(square.desc());
    const auto points = cube_points();
    const physics::ConvexHullId rock = *world.create_convex_hull({.points = points});
    CHECK(world.contains(ground));
    CHECK(world.contains(rock));

    const physics::BodyId floor =
        *world.create_body({.shape = physics::Mesh{ground}, .motion = physics::MotionType::Static});
    const physics::BodyId stone = *world.create_body({.shape = physics::ConvexHull{rock}});
    REQUIRE(std::holds_alternative<physics::ConvexHull>(world.shape(stone)));
    CHECK(std::get<physics::ConvexHull>(world.shape(stone)).hull == rock);

    world.destroy_body(floor);
    world.destroy_mesh(ground); // no body uses it now
    CHECK_FALSE(world.contains(ground));
    world.destroy_body(stone);
    world.destroy_convex_hull(rock);
    CHECK_FALSE(world.contains(rock));
}

TEST_CASE("Volumes: primitives from their size, convex hulls from their points") {
    physics::World world = *physics::World::create();
    CHECK(world.volume(physics::Box{.half_extents = {1.0f, 2.0f, 3.0f}}) == doctest::Approx(48.0f));
    const auto points = cube_points(0.5f);
    const physics::ConvexHullId cube = *world.create_convex_hull({.points = points});
    CHECK(world.volume(physics::ConvexHull{cube}) == doctest::Approx(1.0f).epsilon(0.05));
    const physics::BodyId block = *world.create_body({.shape = physics::ConvexHull{cube}, .density = 500.0f});
    CHECK(world.mass(block) == doctest::Approx(500.0f * world.volume(physics::ConvexHull{cube})));
}

TEST_CASE("Data that makes no shape is refused") {
    physics::World world = *physics::World::create();
    const auto mesh_refused = [&world](const physics::MeshDesc& desc) {
        const physics::Result<physics::MeshId> mesh = world.create_mesh(desc);
        return !mesh.has_value() && mesh.error().code == physics::ErrorCode::InvalidArgument;
    };
    const std::array vertices{math::Vec3{0.0f, 0.0f, 0.0f}, math::Vec3{1.0f, 0.0f, 0.0f}, math::Vec3{0.0f, 0.0f, 1.0f}};
    const std::array good{physics::Triangle{0, 2, 1}};
    const std::array past_end{physics::Triangle{0, 1, 3}};
    const std::array repeated{physics::Triangle{0, 1, 1}};
    CHECK(mesh_refused({.vertices = vertices}));
    CHECK(mesh_refused({.vertices = std::span{vertices}.first(2), .triangles = good}));
    CHECK(mesh_refused({.vertices = vertices, .triangles = past_end}));
    CHECK(mesh_refused({.vertices = vertices, .triangles = repeated}));
    const std::array bad_vertices{math::Vec3{std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}, vertices[1],
                                  vertices[2]};
    CHECK(mesh_refused({.vertices = bad_vertices, .triangles = good}));

    const auto three = std::span{vertices};
    CHECK(world.create_convex_hull({.points = three}).error().code == physics::ErrorCode::InvalidArgument);
    // Points in one plane: an engine may cook a flat hull, but it has no volume (no mass from a density).
    const std::array flat{math::Vec3{0.0f, 0.0f, 0.0f}, math::Vec3{1.0f, 0.0f, 0.0f}, math::Vec3{0.0f, 0.0f, 1.0f},
                          math::Vec3{1.0f, 0.0f, 1.0f}};
    CHECK(world.create_convex_hull({.points = flat}).error().code == physics::ErrorCode::InvalidArgument);
}

TEST_CASE("A mesh moves nothing: dynamic bodies and articulation parts cannot use one") {
    physics::World world = *physics::World::create();
    const FlatSquare square{1.0f};
    const physics::MeshId ground = *world.create_mesh(square.desc());
    CHECK(world.create_body({.shape = physics::Mesh{ground}}).error().code == physics::ErrorCode::InvalidArgument);
    auto parts = bytee::tests::humanoid_parts();
    parts[bytee::tests::ragdoll::k_head].shape = physics::Mesh{ground};
    CHECK(world.create_articulation({.parts = parts}).error().code == physics::ErrorCode::InvalidArgument);
}

TEST_CASE("Convex hulls can be articulation parts") {
    physics::World world = *physics::World::create();
    const auto points = cube_points(0.08f);
    const physics::ConvexHullId knuckle = *world.create_convex_hull({.points = points});
    auto parts = bytee::tests::humanoid_parts();
    parts[bytee::tests::ragdoll::k_head].shape = physics::ConvexHull{knuckle};
    const physics::ArticulationId body = *world.create_articulation({.parts = parts});
    world.destroy_articulation(body);
    world.destroy_convex_hull(knuckle);
}

TEST_CASE("Resources are refused when the world is full") {
    physics::World world = *physics::World::create({.capacity = {.meshes = 1, .convex_hulls = 1}});
    const FlatSquare square{1.0f};
    REQUIRE(world.create_mesh(square.desc()).has_value());
    CHECK(world.create_mesh(square.desc()).error().code == physics::ErrorCode::CapacityExceeded);
    const auto points = cube_points();
    REQUIRE(world.create_convex_hull({.points = points}).has_value());
    CHECK(world.create_convex_hull({.points = points}).error().code == physics::ErrorCode::CapacityExceeded);
}
