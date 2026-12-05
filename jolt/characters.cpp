// The Jolt engine: characters — JPH::CharacterVirtual, moved with ExtendedUpdate (walk stairs, stick to the
// floor), colliding with each other through one CharacterVsCharacterCollisionSimple per world.

#include "engine.hpp"
#include "layer_filters.hpp"
#include "shapes.hpp"
#include "world_impl.hpp"

#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <algorithm>
#include <utility>

namespace bytee::physics::detail {

namespace {

// The capsule standing on the character's position (its feet). Jolt lifts the shape by its padding and keeps the
// shape that far from what it touches, so the position itself rests on the ground.
JPH::Ref<JPH::CharacterVirtualSettings> character_settings(const JoltCore& core, const CharacterDesc& desc) {
    JPH::Ref<JPH::CharacterVirtualSettings> settings = new JPH::CharacterVirtualSettings();
    settings->mShape = make_shape(core, desc.capsule);
    settings->mShapeOffset = JPH::Vec3{0.0f, desc.capsule.half_height + desc.capsule.radius, 0.0f};
    // Only contacts below the capsule's lower hemisphere center support the character.
    settings->mSupportingVolume = JPH::Plane{JPH::Vec3::sAxisY(), -desc.capsule.radius};
    settings->mMaxSlopeAngle = desc.max_slope;
    settings->mMass = desc.mass;
    settings->mMaxStrength = desc.max_push_force;
    // The inner body: a kinematic capsule following the character, so queries and contact events see it.
    settings->mInnerBodyShape = settings->mShape;
    settings->mInnerBodyLayer = object_layer(desc.layer, true);
    return settings;
}

// What a character collides with: the world's collision matrix for its layer.
struct CharacterFilters {
    JPH::DefaultBroadPhaseLayerFilter broad_phase;
    JPH::DefaultObjectLayerFilter layers;
    JPH::BodyFilter bodies;
    JPH::ShapeFilter shapes;

    CharacterFilters(const JPH::PhysicsSystem& system, Layer layer)
        : broad_phase(system.GetDefaultBroadPhaseLayerFilter(object_layer(layer, true)))
        , layers(system.GetDefaultLayerFilter(object_layer(layer, true))) {}
};

} // namespace

namespace engine {

void create_character(WorldImpl& impl, CharacterId character, const CharacterDesc& desc) {
    auto& record = impl.core.characters[character];
    JoltCharacter& jolt = record.engine;
    jolt.character = new JPH::CharacterVirtual(character_settings(impl.core, desc), to_jolt(desc.position),
                                               to_jolt(desc.rotation), pack(record.body), &impl.system);
    impl.core.bodies[record.body].engine.id = jolt.character->GetInnerBodyID();
    impl.body_index.add(jolt.character->GetInnerBodyID(), record.body);
    jolt.character->SetCharacterVsCharacterCollision(&impl.character_collision);
    impl.character_collision.Add(jolt.character);
    jolt.step_height = desc.step_height;
    const CharacterFilters filters{impl.system, desc.layer};
    jolt.character->RefreshContacts(filters.broad_phase, filters.layers, filters.bodies, filters.shapes,
                                    impl.temp_allocator);
}

void destroy_character(WorldImpl& impl, CharacterId character) noexcept {
    const auto& record = impl.core.characters[character];
    impl.body_index.remove(impl.jolt_id(record.body));
    impl.character_collision.Remove(record.engine.character);
}

void move_character(WorldImpl& impl, CharacterId character, math::Vec3 desired_velocity, float seconds) noexcept {
    const auto& record = impl.core.characters[character];
    JPH::CharacterVirtual& jolt = *record.engine.character;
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
    settings.mWalkStairsStepUp = up * record.engine.step_height;
    settings.mStickToFloorStepDown = -up * std::max(record.engine.step_height, 0.1f);
    const CharacterFilters filters{impl.system, record.layer};
    jolt.ExtendedUpdate(seconds, gravity, settings, filters.broad_phase, filters.layers, filters.bodies, filters.shapes,
                        impl.temp_allocator);
}

CharacterState character(const WorldImpl& impl, CharacterId character) noexcept {
    const JPH::CharacterVirtual& jolt = *impl.core.characters[character].engine.character;
    CharacterState state{.position = to_math(jolt.GetPosition()),
                         .rotation = to_math(jolt.GetRotation()),
                         .velocity = to_math(jolt.GetLinearVelocity()),
                         .ground = std::nullopt};
    if (jolt.GetGroundState() == JPH::CharacterBase::EGroundState::OnGround) {
        const JPH::BodyID ground = jolt.GetGroundBodyID();
        state.ground =
            Ground{.normal = to_math(jolt.GetGroundNormal()),
                   .velocity = to_math(jolt.GetGroundVelocity()),
                   .body = ground.IsInvalid() ? std::nullopt
                                              : std::optional{unpack_body(impl.body_interface().GetUserData(ground))}};
    }
    return state;
}

void set_character_transform(WorldImpl& impl, CharacterId character, math::Vec3 position,
                             math::Quat rotation) noexcept {
    const auto& record = impl.core.characters[character];
    JPH::CharacterVirtual& jolt = *record.engine.character;
    jolt.SetPosition(to_jolt(position));
    jolt.SetRotation(to_jolt(rotation));
    jolt.SetLinearVelocity(JPH::Vec3::sZero());
    const CharacterFilters filters{impl.system, record.layer};
    jolt.RefreshContacts(filters.broad_phase, filters.layers, filters.bodies, filters.shapes, impl.temp_allocator);
}

} // namespace engine

} // namespace bytee::physics::detail
