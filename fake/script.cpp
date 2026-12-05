// Scripting the fake implementation (fake.hpp).

#include "world_impl.hpp"

#include <bytee/physics/detail/world_core.hpp>
#include <bytee/physics/fake.hpp>

#include <algorithm>

namespace bytee::physics {

namespace fake {

namespace {

std::vector<Hit> sorted(std::span<const Hit> hits) {
    std::vector<Hit> result{hits.begin(), hits.end()};
    std::ranges::stable_sort(result, {}, &Hit::distance);
    return result;
}

} // namespace

void set_ray_hits(World& world, std::span<const Hit> hits) {
    detail::WorldAccess::impl(world).ray_hits = sorted(hits);
}

void set_shape_cast_hits(World& world, std::span<const Hit> hits) {
    detail::WorldAccess::impl(world).shape_cast_hits = sorted(hits);
}

void set_overlaps(World& world, std::span<const BodyId> bodies) {
    detail::WorldAccess::impl(world).overlaps.assign(bodies.begin(), bodies.end());
}

void set_contacts(World& world, std::span<const ContactEvent> events) {
    detail::WorldAccess::impl(world).pending_contacts.assign(events.begin(), events.end());
}

void set_contact_ends(World& world, std::span<const ContactEnd> ends) {
    detail::WorldAccess::impl(world).pending_ends.assign(ends.begin(), ends.end());
}

void set_asleep(World& world, BodyId body, bool asleep) {
    detail::WorldAccess::impl(world).body(body).asleep = asleep;
}

void set_ground(World& world, CharacterId character, std::optional<Ground> ground) {
    detail::WorldAccess::impl(world).core.characters[character].engine.ground = ground;
}

std::span<const PartDrive> last_drive(const World& world, ArticulationId articulation) {
    return detail::WorldAccess::impl(world).core.articulations[articulation].engine.drives;
}

std::uint32_t drive_count(const World& world, ArticulationId articulation) {
    return detail::WorldAccess::impl(world).core.articulations[articulation].engine.drive_count;
}

std::uint32_t teleport_count(const World& world, ArticulationId articulation) {
    return detail::WorldAccess::impl(world).core.articulations[articulation].engine.teleport_count;
}

std::uint64_t step_count(const World& world) {
    return detail::WorldAccess::impl(world).steps;
}

double simulated_seconds(const World& world) {
    return detail::WorldAccess::impl(world).seconds;
}

} // namespace fake

} // namespace bytee::physics
