// World's character functions on Jolt: JPH::CharacterVirtual, moved with ExtendedUpdate (walk stairs, stick to the
// floor), colliding with each other through one CharacterVsCharacterCollisionSimple per world.

#include "layer_filters.hpp"
#include "shapes.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <algorithm>
#include <utility>

namespace bytee::physics {

namespace {

// The capsule standing on the character's position (its feet). Jolt lifts the shape by its padding and keeps the
// shape that far from what it touches, so the position itself rests on the ground.
JPH::Ref<JPH::CharacterVirtualSettings> character_settings(const CharacterDesc& desc) {
    JPH::Ref<JPH::CharacterVirtualSettings> settings = new JPH::CharacterVirtualSettings();
    settings->mShape = detail::make_shape(desc.capsule);
    settings->mShapeOffset = JPH::Vec3{0.0f, desc.capsule.half_height + desc.capsule.radius, 0.0f};
    // Only contacts below the capsule's lower hemisphere center support the character.
    settings->mSupportingVolume = JPH::Plane{JPH::Vec3::sAxisY(), -desc.capsule.radius};
    settings->mMaxSlopeAngle = desc.max_slope;
    settings->mMass = desc.mass;
    settings->mMaxStrength = desc.max_push_force;
    return settings;
}

// What a character collides with: the world's collision matrix for its layer.
struct CharacterFilters {
    JPH::DefaultBroadPhaseLayerFilter broad_phase;
    JPH::DefaultObjectLayerFilter layers;
    JPH::BodyFilter bodies;
    JPH::ShapeFilter shapes;

    CharacterFilters(const JPH::PhysicsSystem& system, Layer layer)
        : broad_phase(system.GetDefaultBroadPhaseLayerFilter(detail::object_layer(layer, true)))
        , layers(system.GetDefaultLayerFilter(detail::object_layer(layer, true))) {}
};

} // namespace

Result<CharacterId> World::create_character(const CharacterDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    if (Result<void> valid = detail::validate(desc, impl.layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::optional<CharacterId> id = impl.characters.insert({});
    if (!id) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} characters already",
                          impl.characters.capacity());
    }
    detail::JoltCharacter& character = impl.characters[*id];
    character.character = new JPH::CharacterVirtual(character_settings(desc), detail::to_jolt(desc.position),
                                                    detail::to_jolt(desc.rotation), 0, &impl.system);
    character.character->SetCharacterVsCharacterCollision(&impl.character_collision);
    impl.character_collision.Add(character.character);
    character.layer = desc.layer;
    character.step_height = desc.step_height;
    const CharacterFilters filters{impl.system, desc.layer};
    character.character->RefreshContacts(filters.broad_phase, filters.layers, filters.bodies, filters.shapes,
                                         impl.temp_allocator);
    return *id;
}

void World::destroy_character(CharacterId character) noexcept {
    detail::WorldImpl& impl = *impl_;
    impl.character_collision.Remove(impl.characters[character].character);
    impl.characters.erase(character);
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
    detail::WorldImpl& impl = *impl_;
    detail::JoltCharacter& record = impl.characters[character];
    JPH::CharacterVirtual& jolt = *record.character;
    jolt.UpdateGroundVelocity();
    const JPH::Vec3 up = jolt.GetUp();
    const JPH::Vec3 gravity = impl.system.GetGravity();
    const JPH::Vec3 vertical = up * up.Dot(jolt.GetLinearVelocity());
    const JPH::Vec3 ground_velocity = jolt.GetGroundVelocity();
    const bool leaving_ground = (vertical - ground_velocity).Dot(up) > 0.1f; // still rising from a jump
    JPH::Vec3 velocity = jolt.GetGroundState() == JPH::CharacterBase::EGroundState::OnGround && !leaving_ground
                             ? ground_velocity + up * desired_velocity.y // a jump only starts from the ground
                             : vertical;
    velocity += gravity * seconds + JPH::Vec3{desired_velocity.x, 0.0f, desired_velocity.z};
    jolt.SetLinearVelocity(velocity);

    JPH::CharacterVirtual::ExtendedUpdateSettings settings;
    settings.mWalkStairsStepUp = up * record.step_height;
    settings.mStickToFloorStepDown = -up * std::max(record.step_height, 0.1f);
    const CharacterFilters filters{impl.system, record.layer};
    jolt.ExtendedUpdate(seconds, gravity, settings, filters.broad_phase, filters.layers, filters.bodies, filters.shapes,
                        impl.temp_allocator);
}

CharacterState World::character(CharacterId character) const noexcept {
    const detail::WorldImpl& impl = *impl_;
    const JPH::CharacterVirtual& jolt = *impl.characters[character].character;
    CharacterState state{.position = detail::to_math(jolt.GetPosition()),
                         .rotation = detail::to_math(jolt.GetRotation()),
                         .velocity = detail::to_math(jolt.GetLinearVelocity()),
                         .ground = std::nullopt};
    if (jolt.GetGroundState() == JPH::CharacterBase::EGroundState::OnGround) {
        const JPH::BodyID ground = jolt.GetGroundBodyID();
        state.ground = Ground{
            .normal = detail::to_math(jolt.GetGroundNormal()),
            .velocity = detail::to_math(jolt.GetGroundVelocity()),
            .body = ground.IsInvalid() ? std::nullopt
                                       : std::optional{detail::unpack_body(impl.body_interface().GetUserData(ground))}};
    }
    return state;
}

void World::set_character_transform(CharacterId character, math::Vec3 position, math::Quat rotation) noexcept {
    BYTEE_PHYSICS_ASSERT(detail::is_finite(position) && detail::is_unit(rotation),
                         "set_character_transform: the position must be finite and the rotation unit length");
    detail::WorldImpl& impl = *impl_;
    detail::JoltCharacter& record = impl.characters[character];
    record.character->SetPosition(detail::to_jolt(position));
    record.character->SetRotation(detail::to_jolt(rotation));
    record.character->SetLinearVelocity(JPH::Vec3::sZero());
    const CharacterFilters filters{impl.system, record.layer};
    record.character->RefreshContacts(filters.broad_phase, filters.layers, filters.bodies, filters.shapes,
                                      impl.temp_allocator);
}

} // namespace bytee::physics
