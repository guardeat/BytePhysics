// World's definitions in the fake implementation: creation, stepping, world-wide settings.

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace bytee::physics {

Result<World> World::create(const WorldDesc& desc) {
    if (Result<void> valid = detail::validate(desc); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    auto impl = std::make_unique<detail::WorldImpl>(
        detail::WorldImpl{.gravity = desc.gravity, .layers = desc.layers, .capacity = desc.capacity});
    impl->contacts.reserve(desc.capacity.contact_events);
    return World{std::move(impl)};
}

World::World(std::unique_ptr<detail::WorldImpl> impl) noexcept
    : impl_(std::move(impl)) {}
World::World(World&& other) noexcept = default;
World& World::operator=(World&& other) noexcept = default;
World::~World() = default;

void World::step(float seconds) {
    detail::assert_step(seconds);
    detail::WorldImpl& impl = *impl_;
    // Nothing is simulated: kinematic bodies arrive where they were sent, everything else stays as it was told.
    impl.bodies.for_each([](detail::FakeBody& body) {
        if (body.kinematic_target) {
            body.transform = *std::exchange(body.kinematic_target, std::nullopt);
        }
    });
    // The scripted contacts are this step's (contacts is reserved to the capacity: no allocation).
    const std::size_t kept = std::min<std::size_t>(impl.pending_contacts.size(), impl.capacity.contact_events);
    impl.contacts.assign(impl.pending_contacts.begin(),
                         impl.pending_contacts.begin() + static_cast<std::ptrdiff_t>(kept));
    impl.dropped_contacts = static_cast<std::uint32_t>(impl.pending_contacts.size() - kept);
    impl.pending_contacts.clear();
    ++impl.steps;
    impl.seconds += static_cast<double>(seconds);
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
    return impl_->contacts;
}

std::uint32_t World::dropped_contacts() const noexcept {
    return impl_->dropped_contacts;
}

} // namespace bytee::physics
