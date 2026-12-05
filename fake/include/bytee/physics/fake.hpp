#pragma once

// Scripting the fake implementation (bytee::physics_fake only): what its world answers, and what it was asked to do.
// Downstream libraries test their logic against exact, engine-free answers (docs/architecture.md §4).
//
//   physics::World world = *physics::World::create();
//   const physics::BodyId ground = *world.create_body({.motion = physics::MotionType::Static});
//   const std::array hits{physics::Hit{.body = ground, .point = {0, 0, 0}, .normal = math::axis::y, .distance = 0.5f}};
//   physics::fake::set_ray_hits(world, hits);   // every raycast now answers from these hits
//   physics::fake::set_contacts(world, events); // reported by the next step
//
// Scripted answers are filtered like real ones: hits beyond a query's distance, of destroyed bodies, or of bodies the
// query's filter excludes are left out. Scripting allocates (it is for tests); queries and steps never do.

#include <bytee/physics/world.hpp>

#include <cstdint>
#include <optional>
#include <span>

namespace bytee::physics::fake {

// raycast / raycast_all answer with these hits (nearest first), whatever the ray.
void set_ray_hits(World& world, std::span<const Hit> hits);
// shape_cast answers with the nearest of these hits, whatever the shape.
void set_shape_cast_hits(World& world, std::span<const Hit> hits);
// overlap answers with these bodies, whatever the shape.
void set_overlaps(World& world, std::span<const BodyId> bodies);
// The next step reports these contact events (up to WorldCapacity::contact_events; the rest are dropped), then
// forgets them.
void set_contacts(World& world, std::span<const ContactEvent> events);
// The next step reports these contact ends (the same way), then forgets them.
void set_contact_ends(World& world, std::span<const ContactEnd> ends);

void set_asleep(World& world, BodyId body, bool asleep);
// What the character stands on (none: airborne) until set again.
void set_ground(World& world, CharacterId character, std::optional<Ground> ground);

// The last drive an articulation was given (zero-strength drives before the first).
[[nodiscard]] std::span<const PartDrive> last_drive(const World& world, ArticulationId articulation);
// How many drives and teleports an articulation has been given.
[[nodiscard]] std::uint32_t drive_count(const World& world, ArticulationId articulation);
[[nodiscard]] std::uint32_t teleport_count(const World& world, ArticulationId articulation);
[[nodiscard]] std::uint64_t step_count(const World& world);
[[nodiscard]] double simulated_seconds(const World& world);

} // namespace bytee::physics::fake
