#pragma once

// Private to bytee::physics_fake: what a World is made of when nothing is simulated (docs/architecture.md §4). The
// fake records what it is asked to do and returns what a test scripts.

#include <bytee/physics/detail/slot_map.hpp>
#include <bytee/physics/world.hpp>

#include <cstdint>
#include <optional>

namespace bytee::physics::detail {

// A body as the fake keeps it: its state changes only when told (set_*, impulses, kinematic moves at the next step).
struct FakeBody {
    math::Transform transform;
    MotionType motion = MotionType::Dynamic;
    Layer layer;
    float mass = 0.0f; // kg, dynamic bodies
    math::Vec3 linear_velocity;
    math::Vec3 angular_velocity;
    std::optional<math::Transform> kinematic_target; // reached at the next step
    bool asleep = false;
    std::uint64_t user_data = 0;
    std::uint32_t constraints = 0; // constraints holding the body
};

// A constraint as the fake keeps it: its description, with motors changed as told.
struct FakeConstraint {
    ConstraintDesc desc;
};

struct WorldImpl {
    math::Vec3 gravity;
    CollisionMatrix layers;
    WorldCapacity capacity;
    SlotMap<BodyTag, FakeBody> bodies{capacity.bodies};
    SlotMap<ConstraintTag, FakeConstraint> constraints{capacity.constraints};
};

} // namespace bytee::physics::detail
