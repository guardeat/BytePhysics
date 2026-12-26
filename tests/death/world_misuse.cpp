// Programmer errors on a world and its layers: each case must abort with an assert report (tests/CMakeLists.txt).
// Runs on the scripted implementation: the checks live in the API, the same for every implementation.

#include "cases.hpp"

#include <bytee/physics/world.hpp>

#include <array>
#include <limits>

namespace physics = bytee::physics;

void bytee::tests::death::step_not_positive() {
    physics::World world = *physics::World::create();
    world.step(0.0f);
}

void bytee::tests::death::gravity_not_finite() {
    physics::World world = *physics::World::create();
    world.set_gravity({0.0f, std::numeric_limits<float>::infinity(), 0.0f});
}

void bytee::tests::death::layer_not_in_matrix() {
    const physics::CollisionMatrix layers;
    static_cast<void>(layers.collides(physics::Layer{}, physics::Layer{5}));
}

void bytee::tests::death::stale_body_id() {
    physics::World world = *physics::World::create();
    const physics::BodyId body = *world.create_body({});
    world.destroy_body(body);
    static_cast<void>(world.transform(body));
}

void bytee::tests::death::impulse_on_static_body() {
    physics::World world = *physics::World::create();
    const physics::BodyId wall = *world.create_body({.motion = physics::MotionType::Static});
    world.add_impulse(wall, {1.0f, 0.0f, 0.0f});
}

void bytee::tests::death::destroy_held_body() {
    physics::World world = *physics::World::create();
    const physics::BodyId body = *world.create_body({});
    static_cast<void>(*world.create_constraint({.a = body}));
    world.destroy_body(body);
}

void bytee::tests::death::wrong_joint_kind() {
    physics::World world = *physics::World::create();
    const physics::BodyId body = *world.create_body({});
    const physics::ConstraintId fixed = *world.create_constraint({.a = body});
    world.set_motor_target(fixed, 1.0f);
}

namespace {

const physics::PartDesc k_single_part{};

} // namespace

void bytee::tests::death::drive_span_size() {
    physics::World world = *physics::World::create();
    const physics::ArticulationId body = *world.create_articulation({.parts = {&k_single_part, 1}});
    const std::array<physics::PartDrive, 2> drives{};
    world.drive(body, drives);
}

void bytee::tests::death::destroy_part_body() {
    physics::World world = *physics::World::create();
    const physics::ArticulationId body = *world.create_articulation({.parts = {&k_single_part, 1}});
    world.destroy_body(world.part_body(body, 0));
}

void bytee::tests::death::stale_character_id() {
    physics::World world = *physics::World::create();
    const physics::CharacterId player = *world.create_character({});
    world.destroy_character(player);
    world.move_character(player, {}, 0.1f);
}

void bytee::tests::death::static_to_dynamic() {
    physics::World world = *physics::World::create();
    const physics::BodyId wall = *world.create_body({.motion = physics::MotionType::Static});
    world.set_motion_type(wall, physics::MotionType::Dynamic);
}

void bytee::tests::death::destroy_character_body() {
    physics::World world = *physics::World::create();
    const physics::CharacterId player = *world.create_character({});
    world.destroy_body(world.character_body(player));
}

void bytee::tests::death::destroy_used_hull() {
    physics::World world = *physics::World::create();
    const std::array points{bytee::math::Vec3{0.0f, 0.0f, 0.0f}, bytee::math::Vec3{1.0f, 0.0f, 0.0f},
                            bytee::math::Vec3{0.0f, 1.0f, 0.0f}, bytee::math::Vec3{0.0f, 0.0f, 1.0f}};
    const physics::ConvexHullId hull = *world.create_convex_hull({.points = points});
    static_cast<void>(*world.create_body({.shape = physics::ConvexHull{hull}}));
    world.destroy_convex_hull(hull);
}
