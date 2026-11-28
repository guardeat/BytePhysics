// Scripting the fake implementation (fake.hpp), and the filter scripted answers pass through.

#include "world_impl.hpp"

#include <bytee/physics/fake.hpp>

#include <algorithm>

namespace bytee::physics {

namespace detail {

bool passes(const WorldImpl& impl, BodyId body, const QueryFilter& filter) noexcept {
    if (!impl.bodies.contains(body)) {
        return false;
    }
    const FakeBody& fake = impl.bodies[body];
    if (!filter.layers.contains(fake.layer) || std::ranges::find(filter.ignore, body) != filter.ignore.end()) {
        return false;
    }
    return !(filter.ignore_articulation && fake.part && fake.part->articulation == *filter.ignore_articulation);
}

} // namespace detail

namespace fake {

namespace {

std::vector<Hit> sorted(std::span<const Hit> hits) {
    std::vector<Hit> result{hits.begin(), hits.end()};
    std::ranges::stable_sort(result, {}, &Hit::distance);
    return result;
}

} // namespace

void set_ray_hits(World& world, std::span<const Hit> hits) {
    world.impl().ray_hits = sorted(hits);
}

void set_shape_cast_hits(World& world, std::span<const Hit> hits) {
    world.impl().shape_cast_hits = sorted(hits);
}

void set_overlaps(World& world, std::span<const BodyId> bodies) {
    world.impl().overlaps.assign(bodies.begin(), bodies.end());
}

void set_contacts(World& world, std::span<const ContactEvent> events) {
    world.impl().pending_contacts.assign(events.begin(), events.end());
}

void set_asleep(World& world, BodyId body, bool asleep) {
    world.impl().bodies[body].asleep = asleep;
}

void set_ground(World& world, CharacterId character, std::optional<Ground> ground) {
    world.impl().characters[character].ground = ground;
}

std::span<const PartDrive> last_drive(const World& world, ArticulationId articulation) {
    return world.impl().articulations[articulation].drives;
}

std::uint64_t step_count(const World& world) {
    return world.impl().steps;
}

double simulated_seconds(const World& world) {
    return world.impl().seconds;
}

} // namespace fake

} // namespace bytee::physics
