// The scripted engine: articulations, characters and queries — drives kept, characters moved exactly, queries answered
// from the script (scripted.hpp).

#include "engine.hpp"
#include "world_impl.hpp"

#include <algorithm>

namespace bytee::physics::detail {

bool passes(const WorldImpl& impl, BodyId body, const QueryFilter& filter) noexcept {
    if (!impl.core.bodies.contains(body)) {
        return false;
    }
    const auto& record = impl.core.bodies[body];
    if ((record.sensor && !filter.sensors) || !filter.layers.contains(record.layer) ||
        std::ranges::find(filter.ignore, body) != filter.ignore.end()) {
        return false;
    }
    return !(filter.ignore_articulation && record.part && record.part->articulation == *filter.ignore_articulation);
}

namespace engine {

namespace {

// The first scripted hit (nearest first) within `max_distance` that passes `filter`.
std::optional<Hit> nearest(const WorldImpl& impl, std::span<const Hit> hits, float max_distance,
                           const QueryFilter& filter) noexcept {
    for (const Hit& hit : hits) {
        if (hit.distance <= max_distance && passes(impl, hit.body, filter)) {
            return hit;
        }
    }
    return std::nullopt;
}

} // namespace

bool create_articulation(WorldImpl& impl, ArticulationId articulation, const ArticulationDesc& desc) {
    auto& record = impl.core.articulations[articulation];
    record.engine.drives.assign(desc.parts.size(), PartDrive{});
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        impl.body(record.parts[i]) = {.transform = desc.parts[i].transform, .mass = desc.parts[i].mass};
    }
    return true;
}

void destroy_articulation(WorldImpl&, ArticulationId) noexcept {}

void drive(WorldImpl& impl, ArticulationId articulation, std::span<const PartDrive> parts) noexcept {
    ScriptedArticulation& scripted = impl.core.articulations[articulation].engine;
    std::ranges::copy(parts, scripted.drives.begin());
    ++scripted.drive_count;
}

void teleport(WorldImpl& impl, ArticulationId articulation, std::span<const math::Transform> parts) noexcept {
    auto& record = impl.core.articulations[articulation];
    for (std::size_t i = 0; i < parts.size(); ++i) {
        ScriptedBody& body = impl.body(record.parts[i]);
        body.transform = parts[i];
        body.linear_velocity = {};
        body.angular_velocity = {};
    }
    ++record.engine.teleport_count;
}

namespace {

// A character's body sits at its capsule's center.
void place_body(WorldImpl& impl, CharacterId character) noexcept {
    const auto& record = impl.core.characters[character];
    impl.body(record.body).transform = {.translation = record.engine.position + record.engine.center,
                                        .rotation = record.engine.rotation};
}

} // namespace

void create_character(WorldImpl& impl, CharacterId character, const CharacterDesc& desc) {
    impl.core.characters[character].engine = {
        .position = desc.position,
        .rotation = desc.rotation,
        .center = {0.0f, desc.capsule.half_height + desc.capsule.radius, 0.0f},
    };
    place_body(impl, character);
}

void destroy_character(WorldImpl&, CharacterId) noexcept {}

void move_character(WorldImpl& impl, CharacterId character, math::Vec3 desired_velocity, float seconds) noexcept {
    ScriptedCharacter& scripted = impl.core.characters[character].engine;
    scripted.velocity = desired_velocity;
    scripted.position += desired_velocity * seconds;
    place_body(impl, character);
}

CharacterState character(const WorldImpl& impl, CharacterId character) noexcept {
    const ScriptedCharacter& scripted = impl.core.characters[character].engine;
    return {.position = scripted.position,
            .rotation = scripted.rotation,
            .velocity = scripted.velocity,
            .ground = scripted.ground};
}

void set_character_transform(WorldImpl& impl, CharacterId character, math::Vec3 position,
                             math::Quat rotation) noexcept {
    ScriptedCharacter& scripted = impl.core.characters[character].engine;
    scripted.position = position;
    scripted.rotation = rotation;
    scripted.velocity = {};
    place_body(impl, character);
}

std::optional<Hit> raycast(const WorldImpl& impl, math::Vec3, math::Vec3, float max_distance,
                           const QueryFilter& filter) noexcept {
    return nearest(impl, impl.ray_hits, max_distance, filter);
}

std::size_t raycast_all(const WorldImpl& impl, math::Vec3, math::Vec3, float max_distance, std::span<Hit> hits,
                        const QueryFilter& filter) noexcept {
    std::size_t count = 0;
    for (const Hit& hit : impl.ray_hits) {
        if (count == hits.size()) {
            break;
        }
        if (hit.distance <= max_distance && passes(impl, hit.body, filter)) {
            hits[count++] = hit;
        }
    }
    return count;
}

std::optional<Hit> shape_cast(const WorldImpl& impl, const Shape&, const math::Transform&, math::Vec3,
                              float max_distance, const QueryFilter& filter) noexcept {
    return nearest(impl, impl.shape_cast_hits, max_distance, filter);
}

std::size_t overlap(const WorldImpl& impl, const Shape&, const math::Transform&, std::span<BodyId> bodies,
                    const QueryFilter& filter) noexcept {
    std::size_t count = 0;
    for (const BodyId body : impl.overlaps) {
        if (count == bodies.size()) {
            break;
        }
        if (passes(impl, body, filter)) {
            bodies[count++] = body;
        }
    }
    return count;
}

} // namespace engine

} // namespace bytee::physics::detail
