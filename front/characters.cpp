// World's character functions shared by every implementation: validation, ids and preconditions; the engine moves
// the characters.

#include "engine.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <utility>

namespace bytee::physics {

Result<CharacterId> World::create_character(const CharacterDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    if (Result<void> valid = detail::validate(desc, impl.core.layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    if (impl.core.free_bodies() == 0) {
        return make_error(ErrorCode::CapacityExceeded, "the world has no room for the character's body");
    }
    const std::optional<CharacterId> character = impl.core.characters.insert({.layer = desc.layer});
    if (!character) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} characters already",
                          impl.core.characters.capacity());
    }
    impl.core.characters[*character].body = *impl.core.bodies.insert(
        {.motion = MotionType::Kinematic, .layer = desc.layer, .shape = desc.capsule, .character = *character});
    detail::engine::create_character(impl, *character, desc);
    return *character;
}

void World::destroy_character(CharacterId character) noexcept {
    const BodyId body = impl_->core.characters[character].body;
    BYTEE_PHYSICS_ASSERT(impl_->core.bodies[body].constraints == 0,
                         "destroy_character: constraints still hold the character's body");
    detail::engine::destroy_character(*impl_, character);
    impl_->core.characters.erase(character); // the engine's character, and with it its body, goes here
    impl_->core.bodies.erase(body);
}

bool World::contains(CharacterId character) const noexcept {
    return impl_->core.characters.contains(character);
}

std::uint32_t World::character_count() const noexcept {
    return impl_->core.characters.size();
}

void World::move_character(CharacterId character, math::Vec3 desired_velocity, float seconds) noexcept {
    impl_->core.characters.assert_contains(character);
    detail::assert_step(seconds);
    BYTEE_PHYSICS_ASSERT(detail::is_finite(desired_velocity), "move_character: the velocity is not finite");
    detail::engine::move_character(*impl_, character, desired_velocity, seconds);
}

CharacterState World::character(CharacterId character) const noexcept {
    impl_->core.characters.assert_contains(character);
    return detail::engine::character(*impl_, character);
}

void World::set_character_transform(CharacterId character, math::Vec3 position, math::Quat rotation) noexcept {
    impl_->core.characters.assert_contains(character);
    BYTEE_PHYSICS_ASSERT(detail::is_finite(position) && detail::is_unit(rotation),
                         "set_character_transform: the position must be finite and the rotation unit length");
    detail::engine::set_character_transform(*impl_, character, position, rotation);
}

BodyId World::character_body(CharacterId character) const noexcept {
    return impl_->core.characters[character].body;
}

} // namespace bytee::physics
