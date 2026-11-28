// World's character functions in the fake implementation: characters move exactly at their desired velocity and
// stand on the ground scripted for them (fake::set_ground).

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <utility>

namespace bytee::physics {

Result<CharacterId> World::create_character(const CharacterDesc& desc) {
    if (Result<void> valid = detail::validate(desc, impl_->layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::optional<CharacterId> id =
        impl_->characters.insert({.position = desc.position, .rotation = desc.rotation, .velocity = {}});
    if (!id) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} characters already",
                          impl_->characters.capacity());
    }
    return *id;
}

void World::destroy_character(CharacterId character) noexcept {
    impl_->characters.erase(character);
}

bool World::contains(CharacterId character) const noexcept {
    return impl_->characters.contains(character);
}

std::uint32_t World::character_count() const noexcept {
    return impl_->characters.size();
}

void World::move_character(CharacterId character, math::Vec3 desired_velocity, float seconds) noexcept {
    detail::assert_step(seconds);
    BYTEE_PHYSICS_ASSERT(detail::is_finite(desired_velocity), "move_character: the velocity is not finite");
    detail::FakeCharacter& fake = impl_->characters[character];
    fake.velocity = desired_velocity;
    fake.position += desired_velocity * seconds;
}

CharacterState World::character(CharacterId character) const noexcept {
    const detail::FakeCharacter& fake = impl_->characters[character];
    return {.position = fake.position, .rotation = fake.rotation, .velocity = fake.velocity, .ground = fake.ground};
}

void World::set_character_transform(CharacterId character, math::Vec3 position, math::Quat rotation) noexcept {
    BYTEE_PHYSICS_ASSERT(detail::is_finite(position) && detail::is_unit(rotation),
                         "set_character_transform: the position must be finite and the rotation unit length");
    detail::FakeCharacter& fake = impl_->characters[character];
    fake.position = position;
    fake.rotation = rotation;
    fake.velocity = {};
}

} // namespace bytee::physics
