// World's definitions in the fake implementation: creation, stepping, world-wide settings.

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <cmath>
#include <utility>

namespace bytee::physics {

Result<World> World::create(const WorldDesc& desc) {
    if (Result<void> valid = detail::validate(desc); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    return World{std::make_unique<detail::WorldImpl>(
        detail::WorldImpl{.gravity = desc.gravity, .layers = desc.layers, .capacity = desc.capacity})};
}

World::World(std::unique_ptr<detail::WorldImpl> impl) noexcept
    : impl_(std::move(impl)) {}
World::World(World&& other) noexcept = default;
World& World::operator=(World&& other) noexcept = default;
World::~World() = default;

void World::step(float seconds) {
    detail::assert_step(seconds);
    // Nothing is simulated: kinematic bodies arrive where they were sent, everything else stays as it was told.
    impl_->bodies.for_each([](detail::FakeBody& body) {
        if (body.kinematic_target) {
            body.transform = *std::exchange(body.kinematic_target, std::nullopt);
        }
    });
}

math::Vec3 World::gravity() const noexcept {
    return impl_->gravity;
}

void World::set_gravity(math::Vec3 gravity) noexcept {
    detail::assert_gravity(gravity);
    impl_->gravity = gravity;
}

const CollisionMatrix& World::layers() const noexcept {
    return impl_->layers;
}

std::span<const ContactEvent> World::contacts() const noexcept {
    return {};
}

std::uint32_t World::dropped_contacts() const noexcept {
    return 0;
}

} // namespace bytee::physics
