// Contract: constraints — creation, ids, capacity, validation and motor calls, the same from every implementation.

#include <bytee/math/scalar.hpp>
#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

namespace physics = bytee::physics;
namespace math = bytee::math;

namespace {

struct Pair {
    physics::World world = *physics::World::create({.capacity = {.constraints = 2}});
    physics::BodyId a = *world.create_body({.transform = {.translation = {0.0f, 1.0f, 0.0f}}});
    physics::BodyId b = *world.create_body({.transform = {.translation = {0.0f, 2.0f, 0.0f}}});
    physics::BodyId wall = *world.create_body({.motion = physics::MotionType::Static});
};

} // namespace

TEST_CASE("Constraints are created, counted and destroyed") {
    Pair pair;
    const physics::ConstraintId fixed = *pair.world.create_constraint({.a = pair.a, .b = pair.b});
    const physics::ConstraintId hinge = *pair.world.create_constraint(
        {.a = pair.a, .joint = physics::HingeJoint{.anchor = {0.0f, 1.5f, 0.0f}, .axis = math::axis::z}});
    CHECK(pair.world.contains(fixed));
    CHECK(pair.world.constraint_count() == 2);

    const physics::Result<physics::ConstraintId> full = pair.world.create_constraint({.a = pair.b});
    REQUIRE_FALSE(full.has_value());
    CHECK(full.error().code == physics::ErrorCode::CapacityExceeded);

    pair.world.destroy_constraint(fixed);
    CHECK_FALSE(pair.world.contains(fixed));
    pair.world.destroy_constraint(hinge);
    CHECK(pair.world.constraint_count() == 0);
    pair.world.destroy_body(pair.a); // nothing holds it any more
}

TEST_CASE("Motors and targets are set on every joint kind") {
    Pair pair;
    const physics::Motor position{.mode = physics::MotorMode::Position, .frequency = 5.0f};
    const physics::ConstraintId hinge = *pair.world.create_constraint(
        {.a = pair.a, .joint = physics::HingeJoint{.anchor = {0.0f, 1.5f, 0.0f}, .motor = position}});
    pair.world.set_motor_target(hinge, 0.5f);
    pair.world.set_motor(hinge, {.mode = physics::MotorMode::Velocity});
    pair.world.set_motor_target(hinge, 2.0f);
    CHECK(pair.world.hinge_angle(hinge) == doctest::Approx(0.0f).epsilon(1e-3)); // nothing stepped yet

    const physics::ConstraintId six = *pair.world.create_constraint(
        {.a = pair.b, .joint = physics::SixDofJoint{.anchor = {0.0f, 2.0f, 0.0f}, .rotation_motor = position}});
    pair.world.set_motor_target(six, math::from_axis_angle(math::axis::y, 0.3f));
    pair.world.set_translation_motor(six, position);
    pair.world.set_translation_target(six, {0.0f, 0.1f, 0.0f});
    pair.world.set_motor(six, {.mode = physics::MotorMode::Velocity});
    pair.world.set_motor_velocity(six, {0.0f, 1.0f, 0.0f});
    pair.world.step(1.0f / 60.0f);
}

TEST_CASE("Impossible constraint descriptions are refused") {
    Pair pair;
    const auto refused = [&pair](const physics::ConstraintDesc& desc) {
        const physics::Result<physics::ConstraintId> constraint = pair.world.create_constraint(desc);
        return !constraint.has_value() && constraint.error().code == physics::ErrorCode::InvalidArgument;
    };
    CHECK(refused({.a = pair.a, .b = pair.a}));
    CHECK(refused({.a = pair.wall})); // nothing dynamic
    CHECK(refused({.a = pair.a, .joint = physics::HingeJoint{.axis = {0.0f, 2.0f, 0.0f}}}));
    CHECK(refused({.a = pair.a, .joint = physics::HingeJoint{.limits = physics::Limits{.min = 1.0f, .max = -1.0f}}}));
    CHECK(refused({.a = pair.a, .joint = physics::HingeJoint{.limits = physics::Limits{.min = -4.0f, .max = 0.0f}}}));
    CHECK(refused({.a = pair.a, .joint = physics::HingeJoint{.motor = {.frequency = 0.0f}}}));
    CHECK(refused({.a = pair.a, .joint = physics::SwingTwistJoint{.swing = -0.1f}}));
    CHECK(refused({.a = pair.a, .joint = physics::SwingTwistJoint{.twist = {.min = 0.5f, .max = 0.1f}}}));
    CHECK(refused({.a = pair.a, .joint = physics::SixDofJoint{.frame = {0.0f, 0.0f, 0.0f, 0.5f}}}));
    CHECK(refused({.a = pair.a,
                   .joint = physics::SixDofJoint{.translation = {physics::Limits{.min = 1.0f, .max = 0.0f},
                                                                 physics::LockedAxis{}, physics::LockedAxis{}}}}));
    CHECK(refused({.a = pair.a, .joint = physics::SixDofJoint{.translation_motor = {.max_force = 0.0f}}}));
    CHECK(pair.world.constraint_count() == 0);
}
