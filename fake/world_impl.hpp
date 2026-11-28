#pragma once

// Private to bytee::physics_fake: what a World is made of when nothing is simulated (docs/architecture.md §4). The
// fake records what it is asked to do and returns what a test scripts.

#include <bytee/physics/world.hpp>

namespace bytee::physics::detail {

struct WorldImpl {
    math::Vec3 gravity;
    CollisionMatrix layers;
    WorldCapacity capacity;
};

} // namespace bytee::physics::detail
