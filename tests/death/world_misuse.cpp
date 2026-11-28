// Programmer errors on a world and its layers: each case must abort with an assert report (tests/CMakeLists.txt).
// Runs on the fake implementation: the checks live in the API, the same for every implementation.

#include "cases.hpp"

#include <bytee/physics/world.hpp>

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
