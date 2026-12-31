// Contract: bodies — creation, ids, capacity, validation and stored state, the same from every implementation.

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <limits>

namespace physics = bytee::physics;
namespace math = bytee::math;

TEST_CASE("Bodies are created, found by id and destroyed") {
    physics::World world = *physics::World::create({.capacity = {.bodies = 2}});
    const physics::BodyId a = *world.create_body({.shape = physics::Sphere{.radius = 0.5f}});
    const physics::BodyId b = *world.create_body({.shape = physics::Box{}, .motion = physics::MotionType::Static});
    CHECK(a != b);
    CHECK(world.contains(a));
    CHECK(world.body_count() == 2);

    const physics::Result<physics::BodyId> full = world.create_body({});
    REQUIRE_FALSE(full.has_value());
    CHECK(full.error().code == physics::ErrorCode::CapacityExceeded);

    world.destroy_body(a);
    CHECK_FALSE(world.contains(a));
    CHECK(world.body_count() == 1);
    const physics::BodyId c = *world.create_body({});
    CHECK_FALSE(world.contains(a)); // c may reuse a's slot; a stays stale
    CHECK(world.contains(c));
    CHECK_FALSE(world.contains(physics::BodyId{}));
}

TEST_CASE("A body keeps what its description says") {
    physics::CollisionMatrix layers;
    const physics::Layer props = *layers.add("props");
    physics::World world = *physics::World::create({.layers = layers});
    const math::Transform where{.translation = {1.0f, 2.0f, 3.0f},
                                .rotation = math::from_axis_angle(math::axis::y, 0.5f)};
    const physics::BodyId body = *world.create_body({
        .shape = physics::Box{.half_extents = {0.5f, 0.5f, 0.5f}},
        .transform = where,
        .layer = props,
        .linear_velocity = {0.0f, 1.0f, 0.0f},
        .angular_velocity = {0.0f, 0.0f, 2.0f},
        .user_data = 42,
    });
    CHECK(math::approx_equal(world.transform(body), where, 1e-5f));
    CHECK(math::approx_equal(world.linear_velocity(body), math::Vec3{0.0f, 1.0f, 0.0f}));
    CHECK(math::approx_equal(world.angular_velocity(body), math::Vec3{0.0f, 0.0f, 2.0f}));
    CHECK(world.motion_type(body) == physics::MotionType::Dynamic);
    CHECK(world.layer(body) == props);
    CHECK(world.mass(body) == doctest::Approx(1000.0f)); // 1 m³ of the default density
    CHECK(world.user_data(body) == 42);
    world.set_user_data(body, 7);
    CHECK(world.user_data(body) == 7);
}

TEST_CASE("A given mass wins over the density") {
    physics::World world = *physics::World::create();
    const physics::BodyId ball = *world.create_body({.shape = physics::Sphere{.radius = 0.11f}, .mass = 0.45f});
    CHECK(world.mass(ball) == doctest::Approx(0.45f));
}

TEST_CASE("Transforms and velocities are set") {
    physics::World world = *physics::World::create();
    const physics::BodyId body = *world.create_body({.gravity_scale = 0.0f});
    const math::Transform there{.translation = {5.0f, 0.0f, -1.0f},
                                .rotation = math::from_axis_angle(math::axis::x, 1.0f)};
    world.set_transform(body, there);
    CHECK(math::approx_equal(world.transform(body), there, 1e-5f));
    world.set_linear_velocity(body, {1.0f, 2.0f, 3.0f});
    world.set_angular_velocity(body, {0.0f, 1.0f, 0.0f});
    CHECK(math::approx_equal(world.linear_velocity(body), math::Vec3{1.0f, 2.0f, 3.0f}));
    CHECK(math::approx_equal(world.angular_velocity(body), math::Vec3{0.0f, 1.0f, 0.0f}));
}

TEST_CASE("An impulse changes a dynamic body's velocity by impulse / mass at once") {
    physics::World world = *physics::World::create();
    const physics::BodyId body = *world.create_body({.mass = 2.0f});
    world.add_impulse(body, {4.0f, 0.0f, 0.0f});
    CHECK(world.linear_velocity(body).x == doctest::Approx(2.0f));
}

TEST_CASE("A kinematic body moved by move_kinematic is at its target after the step") {
    physics::World world = *physics::World::create();
    const physics::BodyId platform =
        *world.create_body({.shape = physics::Box{}, .motion = physics::MotionType::Kinematic});
    const math::Transform target{.translation = {0.0f, 0.5f, 1.0f}};
    world.move_kinematic(platform, target, 1.0f / 60.0f);
    world.step(1.0f / 60.0f);
    CHECK(math::approx_equal(world.transform(platform).translation, target.translation, 1e-4f));
}

TEST_CASE("A turned kinematic body turns on to its target, and stays when it is there") {
    physics::World world = *physics::World::create();
    const auto turned = [](float angle) { return math::from_axis_angle({0.0f, 1.0f, 0.0f}, angle); };
    const physics::BodyId platform = *world.create_body(
        {.shape = physics::Box{}, .transform = {.rotation = turned(1.0f)}, .motion = physics::MotionType::Kinematic});
    const auto angle_to = [&](math::Quat rotation) {
        return math::length((world.transform(platform).rotation * math::conjugate(rotation)).xyz());
    };
    for (const float angle : {1.0f, 1.1f, 1.2f, 1.2f, 0.7f}) {
        world.move_kinematic(platform, {.rotation = turned(angle)}, 1.0f / 60.0f);
        world.step(1.0f / 60.0f);
        CHECK(angle_to(turned(angle)) < 1e-3f);
    }
}

TEST_CASE("Static bodies are never asleep") {
    physics::World world = *physics::World::create();
    const physics::BodyId wall = *world.create_body({.motion = physics::MotionType::Static});
    CHECK_FALSE(world.is_asleep(wall));
    world.wake(wall);
}

TEST_CASE("Impossible body descriptions are refused") {
    physics::World world = *physics::World::create();
    const auto refused = [&world](const physics::BodyDesc& desc) {
        const physics::Result<physics::BodyId> body = world.create_body(desc);
        return !body.has_value() && body.error().code == physics::ErrorCode::InvalidArgument;
    };
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK(refused({.shape = physics::Sphere{.radius = 0.0f}}));
    CHECK(refused({.shape = physics::Sphere{.radius = nan}}));
    CHECK(refused({.shape = physics::Box{.half_extents = {1.0f, -1.0f, 1.0f}}}));
    CHECK(refused({.shape = physics::Capsule{.radius = 0.3f, .half_height = 0.0f}}));
    CHECK(refused({.transform = {.rotation = {0.0f, 0.0f, 0.0f, 2.0f}}}));
    CHECK(refused({.transform = {.translation = {nan, 0.0f, 0.0f}}}));
    CHECK(refused({.transform = {.scale = {2.0f, 2.0f, 2.0f}}}));
    CHECK(refused({.layer = physics::Layer{3}}));
    CHECK(refused({.mass = 0.0f}));
    CHECK(refused({.density = -1.0f}));
    CHECK(refused({.material = {.friction = -0.1f}}));
    CHECK(refused({.material = {.restitution = 1.5f}}));
    CHECK(refused({.linear_damping = -1.0f}));
    CHECK(refused({.motion = physics::MotionType::Static, .linear_velocity = {1.0f, 0.0f, 0.0f}}));
    CHECK(world.body_count() == 0);
}
