// World's definitions shared by every implementation: creation, stepping, world-wide settings, contact events.

#include "engine.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <utility>

namespace bytee::physics {

Result<World> World::create(const WorldDesc& desc) {
    if (Result<void> valid = detail::validate(desc); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    return World{detail::engine::create_world(desc)};
}

World::World(std::unique_ptr<detail::WorldImpl> impl) noexcept
    : impl_(std::move(impl)) {}
World::World(World&& other) noexcept = default;
World& World::operator=(World&& other) noexcept = default;
World::~World() = default;

void World::step(float seconds, const ParallelFor& parallel_for) {
    detail::assert_step(seconds);
    detail::engine::step(*impl_, seconds, parallel_for);
}

math::Vec3 World::gravity() const noexcept {
    return detail::engine::gravity(*impl_);
}

void World::set_gravity(math::Vec3 gravity) noexcept {
    detail::assert_gravity(gravity);
    detail::engine::set_gravity(*impl_, gravity);
}

const CollisionMatrix& World::layers() const noexcept {
    return impl_->core.layers;
}

std::span<const ContactEvent> World::contacts() const noexcept {
    return detail::engine::contacts(*impl_);
}

std::span<const ContactEnd> World::contact_ends() const noexcept {
    return detail::engine::contact_ends(*impl_);
}

std::uint32_t World::dropped_contacts() const noexcept {
    return detail::engine::dropped_contacts(*impl_);
}

} // namespace bytee::physics
