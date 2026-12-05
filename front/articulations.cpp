// World's articulation functions shared by every implementation: validation, ids, the parts' body records, span and
// drive checks, and what follows from the parts' bodies (read, teleport, speed, sleep); the engine builds and drives
// the articulations.

#include "engine.hpp"
#include "shape_users.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <algorithm>
#include <utility>

namespace bytee::physics {

Result<ArticulationId> World::create_articulation(const ArticulationDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    if (Result<void> valid = detail::validate(desc, impl.core.layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    for (const PartDesc& part : desc.parts) {
        detail::assert_resources_alive(impl.core, part.shape);
    }
    const std::size_t parts = desc.parts.size();
    if (impl.core.free_bodies() < parts) {
        return make_error(ErrorCode::CapacityExceeded, "the world has no room for {} more bodies", parts);
    }
    const std::optional<ArticulationId> articulation = impl.core.articulations.insert({});
    if (!articulation) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} articulations already",
                          impl.core.articulations.capacity());
    }
    std::vector<BodyId>& bodies = impl.core.articulations[*articulation].parts;
    bodies.reserve(parts);
    for (std::size_t i = 0; i < parts; ++i) {
        const PartDesc& part = desc.parts[i];
        bodies.push_back(*impl.core.bodies.insert(
            {.motion = MotionType::Dynamic,
             .layer = desc.layer,
             .shape = part.shape,
             .shape_offset = part.shape_offset,
             .material = desc.material,
             .part = PartRef{.articulation = *articulation, .part = static_cast<std::uint32_t>(i)}}));
    }
    if (!detail::engine::create_articulation(impl, *articulation, desc)) {
        for (const BodyId body : bodies) {
            impl.core.bodies.erase(body);
        }
        impl.core.articulations.erase(*articulation);
        return make_error(ErrorCode::CapacityExceeded, "the world has no room for {} more bodies", parts);
    }
    for (const PartDesc& part : desc.parts) {
        detail::count_user(impl.core, part.shape, +1);
    }
    return *articulation;
}

void World::destroy_articulation(ArticulationId articulation) noexcept {
    detail::WorldImpl& impl = *impl_;
    const std::vector<BodyId>& parts = impl.core.articulations[articulation].parts;
    for ([[maybe_unused]] const BodyId part : parts) {
        BYTEE_PHYSICS_ASSERT(impl.core.bodies[part].constraints == 0,
                             "destroy_articulation: constraints still hold part {}", impl.core.bodies[part].part->part);
    }
    detail::engine::destroy_articulation(impl, articulation);
    for (const BodyId part : parts) {
        detail::count_user(impl.core, impl.core.bodies[part].shape, -1);
        impl.core.bodies.erase(part);
    }
    impl.core.articulations.erase(articulation);
}

bool World::contains(ArticulationId articulation) const noexcept {
    return impl_->core.articulations.contains(articulation);
}

std::uint32_t World::articulation_count() const noexcept {
    return impl_->core.articulations.size();
}

std::uint32_t World::part_count(ArticulationId articulation) const noexcept {
    return static_cast<std::uint32_t>(impl_->core.articulations[articulation].parts.size());
}

BodyId World::part_body(ArticulationId articulation, std::uint32_t part) const noexcept {
    const std::vector<BodyId>& parts = impl_->core.articulations[articulation].parts;
    BYTEE_PHYSICS_ASSERT(part < parts.size(), "part {} out of range [0, {})", part, parts.size());
    return parts[part];
}

void World::drive(ArticulationId articulation, std::span<const PartDrive> parts) noexcept {
    detail::assert_part_span(parts.size(), part_count(articulation), "drive");
    BYTEE_PHYSICS_ASSERT(detail::is_valid_drive(parts),
                         "drive: strengths must be in [0, 1], rotations unit length, the root's target finite");
    detail::engine::drive(*impl_, articulation, parts);
}

void World::read(ArticulationId articulation, std::span<math::Transform> parts) const noexcept {
    const std::vector<BodyId>& bodies = impl_->core.articulations[articulation].parts;
    detail::assert_part_span(parts.size(), bodies.size(), "read");
    for (std::size_t i = 0; i < parts.size(); ++i) {
        parts[i] = detail::engine::transform(*impl_, bodies[i]);
    }
}

void World::teleport(ArticulationId articulation, std::span<const math::Transform> parts) noexcept {
    const std::vector<BodyId>& bodies = impl_->core.articulations[articulation].parts;
    detail::assert_part_span(parts.size(), bodies.size(), "teleport");
    for (std::size_t i = 0; i < parts.size(); ++i) {
        detail::assert_transform(parts[i]);
        detail::engine::set_transform(*impl_, bodies[i], parts[i]);
        detail::engine::set_linear_velocity(*impl_, bodies[i], {});
        detail::engine::set_angular_velocity(*impl_, bodies[i], {});
    }
}

float World::max_speed(ArticulationId articulation) const noexcept {
    float fastest = 0.0f;
    for (const BodyId part : impl_->core.articulations[articulation].parts) {
        fastest = std::max(fastest, math::length(detail::engine::linear_velocity(*impl_, part)));
    }
    return fastest;
}

bool World::is_asleep(ArticulationId articulation) const noexcept {
    return std::ranges::none_of(impl_->core.articulations[articulation].parts,
                                [this](BodyId part) { return detail::engine::is_active(*impl_, part); });
}

} // namespace bytee::physics
