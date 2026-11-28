// Jolt: raycasts, shape casts and overlaps against real bodies, with filters.

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <array>

namespace physics = bytee::physics;
namespace math = bytee::math;

namespace {

struct Scene {
    physics::CollisionMatrix layers;
    physics::Layer scenery = *layers.add("scenery");
    physics::Layer props = *layers.add("props");
    physics::World world = *physics::World::create({.layers = layers});
    // A floor with its top at y = 0, and three 1 m crates along +X at x = 2, 4, 6 standing on it.
    physics::BodyId floor = *world.create_body({.shape = physics::Box{.half_extents = {20.0f, 0.5f, 20.0f}},
                                                .transform = {.translation = {0.0f, -0.5f, 0.0f}},
                                                .motion = physics::MotionType::Static,
                                                .layer = scenery});
    std::array<physics::BodyId, 3> crates{crate(2.0f), crate(4.0f), crate(6.0f)};

    physics::BodyId crate(float x) {
        return *world.create_body({.shape = physics::Box{.half_extents = {0.5f, 0.5f, 0.5f}},
                                   .transform = {.translation = {x, 0.5f, 0.0f}},
                                   .layer = props});
    }
};

} // namespace

TEST_CASE("A raycast finds the nearest body, its surface point and normal") {
    const Scene scene;
    const std::optional<physics::Hit> ground = scene.world.raycast({-5.0f, 3.0f, 0.0f}, -math::axis::y, 10.0f);
    REQUIRE(ground.has_value());
    CHECK(ground->body == scene.floor);
    CHECK(ground->point.y == doctest::Approx(0.0f).epsilon(1e-4));
    CHECK(ground->distance == doctest::Approx(3.0f).epsilon(1e-4));
    CHECK(math::approx_equal(ground->normal, math::axis::y, 1e-3f));

    const std::optional<physics::Hit> crate = scene.world.raycast({0.0f, 0.5f, 0.0f}, math::axis::x, 10.0f);
    REQUIRE(crate.has_value());
    CHECK(crate->body == scene.crates[0]);
    CHECK(crate->distance == doctest::Approx(1.5f).epsilon(1e-3));
    CHECK(math::approx_equal(crate->normal, -math::axis::x, 1e-3f));

    CHECK_FALSE(scene.world.raycast({0.0f, 0.5f, 0.0f}, math::axis::x, 1.0f).has_value());  // too short
    CHECK_FALSE(scene.world.raycast({0.0f, 3.0f, 0.0f}, math::axis::y, 10.0f).has_value()); // nothing above
}

TEST_CASE("Filters select layers and ignore bodies") {
    const Scene scene;
    const std::optional<physics::Hit> past_crates =
        scene.world.raycast({0.0f, 0.5f, 0.0f}, math::axis::x, 10.0f, {.layers = {scene.scenery}});
    CHECK_FALSE(past_crates.has_value());
    const std::array ignored{scene.crates[0]};
    const std::optional<physics::Hit> second =
        scene.world.raycast({0.0f, 0.5f, 0.0f}, math::axis::x, 10.0f, {.ignore = ignored});
    REQUIRE(second.has_value());
    CHECK(second->body == scene.crates[1]);
}

TEST_CASE("raycast_all keeps the nearest hits, nearest first") {
    const Scene scene;
    std::array<physics::Hit, 8> hits{};
    const std::size_t all = scene.world.raycast_all({0.0f, 0.5f, 0.0f}, math::axis::x, 10.0f, hits);
    REQUIRE(all == 3);
    CHECK(hits[0].body == scene.crates[0]);
    CHECK(hits[1].body == scene.crates[1]);
    CHECK(hits[2].body == scene.crates[2]);

    std::array<physics::Hit, 2> two{};
    REQUIRE(scene.world.raycast_all({0.0f, 0.5f, 0.0f}, math::axis::x, 10.0f, two) == 2);
    CHECK(two[0].body == scene.crates[0]);
    CHECK(two[1].body == scene.crates[1]);
    // From the far side the order reverses.
    REQUIRE(scene.world.raycast_all({10.0f, 0.5f, 0.0f}, -math::axis::x, 20.0f, two) == 2);
    CHECK(two[0].body == scene.crates[2]);
    CHECK(two[1].body == scene.crates[1]);
}

TEST_CASE("A shape cast finds where a swept shape first touches") {
    const Scene scene;
    const std::optional<physics::Hit> hit = scene.world.shape_cast(
        physics::Sphere{.radius = 0.25f}, {.translation = {0.0f, 0.5f, 0.0f}}, math::axis::x, 10.0f);
    REQUIRE(hit.has_value());
    CHECK(hit->body == scene.crates[0]);
    CHECK(hit->distance == doctest::Approx(1.25f).epsilon(1e-2)); // the sphere's surface meets the crate at x = 1.5
    CHECK(hit->point.x == doctest::Approx(1.5f).epsilon(1e-2));
    CHECK(math::approx_equal(hit->normal, -math::axis::x, 1e-2f));

    // Sweeping a capsule down onto the floor.
    const std::optional<physics::Hit> down =
        scene.world.shape_cast(physics::Capsule{.radius = 0.3f, .half_height = 0.6f},
                               {.translation = {-5.0f, 5.0f, 0.0f}}, -math::axis::y, 10.0f);
    REQUIRE(down.has_value());
    CHECK(down->body == scene.floor);
    CHECK(down->distance == doctest::Approx(5.0f - 0.9f).epsilon(1e-2));
}

TEST_CASE("Overlap lists the bodies touching a shape") {
    const Scene scene;
    std::array<physics::BodyId, 8> bodies{};
    const std::size_t count =
        scene.world.overlap(physics::Box{.half_extents = {1.6f, 0.25f, 0.25f}}, {.translation = {3.0f, 0.5f, 0.0f}},
                            bodies, {.layers = {scene.props}});
    REQUIRE(count == 2);
    CHECK(((bodies[0] == scene.crates[0] && bodies[1] == scene.crates[1]) ||
           (bodies[0] == scene.crates[1] && bodies[1] == scene.crates[0])));

    std::array<physics::BodyId, 1> one{};
    CHECK(scene.world.overlap(physics::Sphere{.radius = 10.0f}, {}, one) == 1);
}
