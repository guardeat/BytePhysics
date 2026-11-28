#pragma once

// Contact events: two bodies that started touching during the last step (docs/architecture.md §9) — what a game turns
// into hits, sounds or damage. Read after the step; no user code runs during one.
//
//   world.step(dt);
//   for (const physics::ContactEvent& contact : world.contacts()) {
//       if (contact.closing_speed > 2.0f) play_thud(contact.point);
//   }

#include <bytee/math/vec.hpp>
#include <bytee/physics/articulation.hpp>
#include <bytee/physics/ids.hpp>

#include <optional>

namespace bytee::physics {

struct ContactEvent {
    BodyId a;
    BodyId b;
    math::Vec3 point;              // world space, between the two surfaces
    math::Vec3 normal;             // unit, from a into b
    float closing_speed = 0.0f;    // m/s (≥ 0): how fast a and b approached along the normal when they first touched
    std::optional<PartRef> part_a; // the articulation part a is, if any (two parts of one articulation never report)
    std::optional<PartRef> part_b;
};

} // namespace bytee::physics
