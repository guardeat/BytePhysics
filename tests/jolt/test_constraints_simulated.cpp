// Jolt: constraints simulated — joints hold bodies, limits stop them, motors drive them.

#include <bytee/math/scalar.hpp>
#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <cmath>

namespace physics = bytee::physics;
namespace math = bytee::math;

namespace {

constexpr float k_step = 1.0f / 60.0f;

void run(physics::World& world, float seconds) {
    for (float t = 0.0f; t < seconds - 1e-4f; t += k_step) {
        world.step(k_step);
    }
}

// A 1 m × 2 m door, its hinge along its left edge at x = 0 (the door spans x in [0, 1]).
physics::BodyId add_door(physics::World& world) {
    return *world.create_body({.shape = physics::Box{.half_extents = {0.5f, 1.0f, 0.05f}},
                               .transform = {.translation = {0.5f, 1.0f, 0.0f}},
                               .mass = 20.0f,
                               .allow_sleeping = false});
}

} // namespace

TEST_CASE("A fixed joint to the world holds a body against gravity") {
    physics::World world = *physics::World::create();
    const physics::BodyId lamp = *world.create_body({.transform = {.translation = {0.0f, 3.0f, 0.0f}}});
    static_cast<void>(*world.create_constraint({.a = lamp}));
    run(world, 1.0f);
    CHECK(world.transform(lamp).translation.y == doctest::Approx(3.0f).epsilon(1e-2));
}

TEST_CASE("A fixed joint keeps two bodies together; destroying it lets them part") {
    physics::World world = *physics::World::create();
    const physics::BodyId top = *world.create_body({.transform = {.translation = {0.0f, 3.0f, 0.0f}}});
    const physics::BodyId bottom = *world.create_body({.transform = {.translation = {0.0f, 2.0f, 0.0f}}});
    const physics::ConstraintId hold = *world.create_constraint({.a = top});
    const physics::ConstraintId glue = *world.create_constraint({.a = bottom, .b = top});
    run(world, 1.0f);
    CHECK(world.transform(bottom).translation.y == doctest::Approx(2.0f).epsilon(2e-2));
    world.destroy_constraint(glue);
    run(world, 0.5f);
    CHECK(world.transform(bottom).translation.y < 1.0f);
    world.destroy_constraint(hold);
}

TEST_CASE("A hinge motor swings a door to its target angle; limits stop it") {
    physics::World world = *physics::World::create();
    const physics::BodyId door = add_door(world);
    const physics::ConstraintId hinge = *world.create_constraint(
        {.a = door,
         .joint = physics::HingeJoint{.anchor = {0.0f, 1.0f, 0.0f},
                                      .axis = math::axis::y,
                                      .limits = physics::Limits{.min = -1.0f, .max = 1.0f},
                                      .motor = {.mode = physics::MotorMode::Position, .frequency = 2.0f}}});
    world.set_motor_target(hinge, 0.6f);
    run(world, 3.0f);
    CHECK(world.hinge_angle(hinge) == doctest::Approx(0.6f).epsilon(0.02));
    // Positive angles turn counterclockwise about +Y: the door's free edge moves toward -Z.
    CHECK(world.transform(door).translation.z < -0.2f);

    world.set_motor_target(hinge, 2.5f); // beyond the limit
    run(world, 3.0f);
    CHECK(world.hinge_angle(hinge) == doctest::Approx(1.0f).epsilon(0.03));
}

TEST_CASE("A hinge velocity motor spins at its target speed") {
    physics::World world = *physics::World::create({.gravity = {}});
    const physics::BodyId wheel = *world.create_body(
        {.shape = physics::Sphere{.radius = 0.3f}, .angular_damping = 0.0f, .allow_sleeping = false});
    const physics::ConstraintId axle = *world.create_constraint(
        {.a = wheel,
         .joint = physics::HingeJoint{.axis = math::axis::x, .motor = {.mode = physics::MotorMode::Velocity}}});
    world.set_motor_target(axle, 3.0f);
    run(world, 1.0f);
    CHECK(world.angular_velocity(wheel).x == doctest::Approx(3.0f).epsilon(0.02));
}

TEST_CASE("A swing-twist joint keeps a hanging limb within its cone") {
    physics::World world = *physics::World::create();
    const physics::BodyId limb = *world.create_body({.shape = physics::Capsule{.radius = 0.05f, .half_height = 0.4f},
                                                     .transform = {.translation = {0.0f, 1.5f, 0.0f}}});
    static_cast<void>(*world.create_constraint(
        {.a = limb,
         .joint =
             physics::SwingTwistJoint{.anchor = {0.0f, 2.0f, 0.0f}, .twist_axis = -math::axis::y, .swing = 0.3f}}));
    world.add_impulse(limb, {20.0f, 0.0f, 0.0f}); // a hard kick sideways
    float widest = 0.0f;
    for (int i = 0; i < 120; ++i) {
        world.step(k_step);
        const math::Vec3 down = math::normalize(world.transform(limb).translation - math::Vec3{0.0f, 2.0f, 0.0f});
        widest = std::max(widest, math::angle_between(down, -math::axis::y));
    }
    CHECK(widest > 0.2f);
    CHECK(widest < 0.3f + 0.05f);
}

TEST_CASE("A six-DOF joint with motors pulls a body to a target pose") {
    physics::World world = *physics::World::create({.gravity = {}});
    const physics::BodyId root =
        *world.create_body({.transform = {.translation = {0.0f, 1.0f, 0.0f}}, .allow_sleeping = false});
    const physics::Motor spring{.mode = physics::MotorMode::Position, .frequency = 4.0f};
    const physics::ConstraintId anchor = *world.create_constraint(
        {.a = root,
         .joint = physics::SixDofJoint{.anchor = {0.0f, 1.0f, 0.0f},
                                       .translation = {physics::FreeAxis{}, physics::FreeAxis{}, physics::FreeAxis{}},
                                       .rotation = {physics::FreeAxis{}, physics::FreeAxis{}, physics::FreeAxis{}},
                                       .translation_motor = spring,
                                       .rotation_motor = spring}});
    const math::Quat turned = math::from_axis_angle(math::axis::y, 0.7f);
    world.set_translation_target(anchor, {0.5f, 0.2f, -0.3f});
    world.set_motor_target(anchor, turned);
    run(world, 3.0f);
    CHECK(math::approx_equal(world.transform(root).translation, math::Vec3{0.5f, 1.2f, -0.3f}, 2e-2f));
    CHECK(math::approx_same_rotation(world.transform(root).rotation, turned, 2e-2f));
}

TEST_CASE("A six-DOF slider moves only along its free axis, within its limits") {
    physics::World world = *physics::World::create({.gravity = {0.0f, -9.81f, -5.0f}});
    const physics::BodyId carriage = *world.create_body({.transform = {.translation = {0.0f, 1.0f, 0.0f}}});
    static_cast<void>(*world.create_constraint(
        {.a = carriage,
         .joint = physics::SixDofJoint{.anchor = {0.0f, 1.0f, 0.0f},
                                       .translation = {physics::LockedAxis{}, physics::LockedAxis{},
                                                       physics::Limits{.min = -0.5f, .max = 0.5f}}}}));
    run(world, 2.0f);
    const math::Vec3 at = world.transform(carriage).translation;
    CHECK(at.x == doctest::Approx(0.0f).epsilon(1e-2));
    CHECK(at.y == doctest::Approx(1.0f).epsilon(1e-2));
    CHECK(at.z == doctest::Approx(-0.5f).epsilon(2e-2));
}
