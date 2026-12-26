// Scripting a world (scripted.hpp): scripted answers, filtered like real ones; what it was asked.

#include "support/ragdoll.hpp"

#include <bytee/physics/scripted.hpp>
#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <array>

namespace physics = bytee::physics;
namespace math = bytee::math;
namespace scripted = bytee::physics::scripted;

namespace {

struct Scene {
    physics::CollisionMatrix layers;
    physics::Layer scenery = *layers.add("scenery");
    physics::Layer props = *layers.add("props");
    physics::World world = *physics::World::create({.layers = layers, .capacity = {.contact_events = 2}});
    physics::BodyId ground = *world.create_body({.motion = physics::MotionType::Static, .layer = scenery});
    physics::BodyId crate = *world.create_body({.layer = props});
};

} // namespace

TEST_CASE("Raycasts answer from the scripted hits: nearest first, within reach, filtered") {
    Scene scene;
    const std::array hits{physics::Hit{.body = scene.ground, .normal = math::axis::y, .distance = 2.0f},
                          physics::Hit{.body = scene.crate, .normal = math::axis::y, .distance = 1.0f}};
    scripted::set_ray_hits(scene.world, hits);
    CHECK(scene.world.raycast({}, -math::axis::y, 5.0f)->body == scene.crate);
    CHECK_FALSE(scene.world.raycast({}, -math::axis::y, 0.5f).has_value());
    CHECK(scene.world.raycast({}, -math::axis::y, 5.0f, {.layers = {scene.scenery}})->body == scene.ground);
    const std::array ignored{scene.crate};
    CHECK(scene.world.raycast({}, -math::axis::y, 5.0f, {.ignore = ignored})->body == scene.ground);

    std::array<physics::Hit, 4> all{};
    REQUIRE(scene.world.raycast_all({}, -math::axis::y, 5.0f, all) == 2);
    CHECK(all[0].body == scene.crate);
    CHECK(all[1].body == scene.ground);

    scene.world.destroy_body(scene.crate);
    CHECK(scene.world.raycast({}, -math::axis::y, 5.0f)->body == scene.ground); // destroyed bodies are not hit
}

TEST_CASE("Shape casts and overlaps answer from the script") {
    Scene scene;
    const std::array casts{physics::Hit{.body = scene.crate, .distance = 0.3f}};
    scripted::set_shape_cast_hits(scene.world, casts);
    CHECK(scene.world.shape_cast(physics::Sphere{}, {}, math::axis::x, 1.0f)->body == scene.crate);
    const std::array touching{scene.ground, scene.crate};
    scripted::set_overlaps(scene.world, touching);
    std::array<physics::BodyId, 4> bodies{};
    CHECK(scene.world.overlap(physics::Box{}, {}, bodies, {.layers = {scene.props}}) == 1);
    CHECK(bodies[0] == scene.crate);
}

TEST_CASE("Scripted contacts are reported by the next step only, up to the capacity") {
    Scene scene;
    const std::array events{physics::ContactEvent{.a = scene.crate, .b = scene.ground, .closing_speed = 3.0f},
                            physics::ContactEvent{.a = scene.crate, .b = scene.ground},
                            physics::ContactEvent{.a = scene.ground, .b = scene.crate}};
    scripted::set_contacts(scene.world, events);
    CHECK(scene.world.contacts().empty());
    scene.world.step(0.1f);
    REQUIRE(scene.world.contacts().size() == 2);
    CHECK(scene.world.contacts()[0].closing_speed == 3.0f);
    CHECK(scene.world.dropped_contacts() == 1);
    scene.world.step(0.1f);
    CHECK(scene.world.contacts().empty());
    CHECK(scripted::step_count(scene.world) == 2);
    CHECK(scripted::simulated_seconds(scene.world) == doctest::Approx(0.2));
}

TEST_CASE("Scripted contact ends are reported by the next step only") {
    Scene scene;
    const std::array ends{physics::ContactEnd{.a = scene.crate, .b = scene.ground}};
    scripted::set_contact_ends(scene.world, ends);
    scene.world.step(0.1f);
    REQUIRE(scene.world.contact_ends().size() == 1);
    CHECK(scene.world.contact_ends()[0].a == scene.crate);
    scene.world.step(0.1f);
    CHECK(scene.world.contact_ends().empty());
}

TEST_CASE("Scripted answers skip sensors unless asked") {
    Scene scene;
    const physics::BodyId trigger = *scene.world.create_body({.motion = physics::MotionType::Static, .sensor = true});
    const std::array hits{physics::Hit{.body = trigger, .distance = 1.0f},
                          physics::Hit{.body = scene.ground, .distance = 2.0f}};
    scripted::set_ray_hits(scene.world, hits);
    CHECK(scene.world.raycast({}, -math::axis::y, 5.0f)->body == scene.ground);
    CHECK(scene.world.raycast({}, -math::axis::y, 5.0f, {.sensors = true})->body == trigger);
}

TEST_CASE("Sleep, ground and drives are scripted or recorded") {
    Scene scene;
    scripted::set_asleep(scene.world, scene.crate, true);
    CHECK(scene.world.is_asleep(scene.crate));
    scene.world.wake(scene.crate);
    CHECK_FALSE(scene.world.is_asleep(scene.crate));

    const physics::CharacterId player = *scene.world.create_character({});
    scripted::set_ground(scene.world, player,
                         physics::Ground{.normal = math::axis::y, .velocity = {}, .body = scene.ground});
    REQUIRE(scene.world.character(player).ground.has_value());
    CHECK(scene.world.character(player).ground->body == scene.ground);
    scene.world.move_character(player, {1.0f, 0.0f, 0.0f}, 0.5f);
    CHECK(scene.world.character(player).position.x == doctest::Approx(0.5f));

    const auto parts = bytee::tests::humanoid_parts();
    const physics::ArticulationId body = *scene.world.create_articulation({.parts = parts});
    CHECK(scripted::last_drive(scene.world, body)[0].strength == 0.0f);
    CHECK(scripted::drive_count(scene.world, body) == 0);
    scene.world.drive(body, bytee::tests::hold(parts[0].transform, 0.5f));
    CHECK(scripted::last_drive(scene.world, body)[3].strength == 0.5f);
    CHECK(scripted::drive_count(scene.world, body) == 1);
    std::array<math::Transform, bytee::tests::ragdoll::k_parts> placed{};
    scene.world.teleport(body, placed);
    CHECK(scripted::teleport_count(scene.world, body) == 1);
}
