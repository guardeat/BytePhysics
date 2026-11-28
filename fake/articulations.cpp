// World's articulation functions in the fake implementation: parts are bodies whose transforms are what they were
// told; drives are kept.

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <algorithm>
#include <utility>

namespace bytee::physics {

Result<ArticulationId> World::create_articulation(const ArticulationDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    if (Result<void> valid = detail::validate(desc, impl.layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    if (impl.bodies.capacity() - impl.bodies.size() < desc.parts.size()) {
        return make_error(ErrorCode::CapacityExceeded, "the world has no room for {} more bodies", desc.parts.size());
    }
    const std::optional<ArticulationId> id =
        impl.articulations.insert({.parts = {}, .drives = std::vector<PartDrive>(desc.parts.size())});
    if (!id) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} articulations already",
                          impl.articulations.capacity());
    }
    detail::FakeArticulation& articulation = impl.articulations[*id];
    articulation.parts.reserve(desc.parts.size());
    for (std::size_t i = 0; i < desc.parts.size(); ++i) {
        const PartDesc& part = desc.parts[i];
        articulation.parts.push_back(*impl.bodies.insert({
            .transform = part.transform,
            .layer = desc.layer,
            .mass = part.mass,
            .part = PartRef{.articulation = *id, .part = static_cast<std::uint32_t>(i)},
        }));
    }
    return *id;
}

void World::destroy_articulation(ArticulationId articulation) noexcept {
    detail::WorldImpl& impl = *impl_;
    for (const BodyId part : impl.articulations[articulation].parts) {
        BYTEE_PHYSICS_ASSERT(impl.bodies[part].constraints == 0, "destroy_articulation: constraints still hold part {}",
                             impl.bodies[part].part->part);
        impl.bodies.erase(part);
    }
    impl.articulations.erase(articulation);
}

bool World::contains(ArticulationId articulation) const noexcept {
    return impl_->articulations.contains(articulation);
}

std::uint32_t World::articulation_count() const noexcept {
    return impl_->articulations.size();
}

std::uint32_t World::part_count(ArticulationId articulation) const noexcept {
    return static_cast<std::uint32_t>(impl_->articulations[articulation].parts.size());
}

BodyId World::part_body(ArticulationId articulation, std::uint32_t part) const noexcept {
    const std::vector<BodyId>& parts = impl_->articulations[articulation].parts;
    BYTEE_PHYSICS_ASSERT(part < parts.size(), "part {} out of range [0, {})", part, parts.size());
    return parts[part];
}

void World::drive(ArticulationId articulation, std::span<const PartDrive> parts) noexcept {
    detail::FakeArticulation& record = impl_->articulations[articulation];
    detail::assert_part_span(parts.size(), record.parts.size(), "drive");
    BYTEE_PHYSICS_ASSERT(detail::is_valid_drive(parts),
                         "drive: strengths must be in [0, 1], rotations unit length, the root's target finite");
    std::ranges::copy(parts, record.drives.begin());
}

void World::read(ArticulationId articulation, std::span<math::Transform> parts) const noexcept {
    const detail::FakeArticulation& record = impl_->articulations[articulation];
    detail::assert_part_span(parts.size(), record.parts.size(), "read");
    for (std::size_t i = 0; i < parts.size(); ++i) {
        parts[i] = impl_->bodies[record.parts[i]].transform;
    }
}

void World::teleport(ArticulationId articulation, std::span<const math::Transform> parts) noexcept {
    detail::WorldImpl& impl = *impl_;
    const detail::FakeArticulation& record = impl.articulations[articulation];
    detail::assert_part_span(parts.size(), record.parts.size(), "teleport");
    for (std::size_t i = 0; i < parts.size(); ++i) {
        detail::assert_transform(parts[i]);
        detail::FakeBody& body = impl.bodies[record.parts[i]];
        body.transform = parts[i];
        body.linear_velocity = {};
        body.angular_velocity = {};
    }
}

float World::max_speed(ArticulationId articulation) const noexcept {
    float fastest = 0.0f;
    for (const BodyId part : impl_->articulations[articulation].parts) {
        fastest = std::max(fastest, math::length(impl_->bodies[part].linear_velocity));
    }
    return fastest;
}

bool World::is_asleep(ArticulationId articulation) const noexcept {
    return std::ranges::all_of(impl_->articulations[articulation].parts,
                               [this](BodyId part) { return impl_->bodies[part].asleep; });
}

} // namespace bytee::physics
