// The Jolt engine: bodies — creation, destruction, transforms, velocities, impulses, sleeping.

#include "engine.hpp"
#include "shapes.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>

namespace bytee::physics::detail {

namespace {

JPH::EMotionType to_jolt(MotionType motion) noexcept {
    switch (motion) {
    case MotionType::Static: return JPH::EMotionType::Static;
    case MotionType::Kinematic: return JPH::EMotionType::Kinematic;
    case MotionType::Dynamic: return JPH::EMotionType::Dynamic;
    }
    return JPH::EMotionType::Static;
}

JPH::BodyCreationSettings creation_settings(const JoltCore& core, const BodyDesc& desc, BodyId id, float mass) {
    const bool moving = desc.motion != MotionType::Static;
    JPH::BodyCreationSettings settings{make_shape(core, desc.shape), detail::to_jolt(desc.transform.translation),
                                       detail::to_jolt(desc.transform.rotation), to_jolt(desc.motion),
                                       object_layer(desc.layer, moving)};
    settings.mFriction = desc.material.friction;
    settings.mRestitution = desc.material.restitution;
    settings.mLinearDamping = desc.linear_damping;
    settings.mAngularDamping = desc.angular_damping;
    settings.mGravityFactor = desc.gravity_scale;
    settings.mLinearVelocity = detail::to_jolt(desc.linear_velocity);
    settings.mAngularVelocity = detail::to_jolt(desc.angular_velocity);
    settings.mMotionQuality = desc.continuous ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete;
    settings.mAllowSleeping = desc.allow_sleeping;
    settings.mIsSensor = desc.sensor;
    settings.mUserData = pack(id);
    if (moving) { // kinematic bodies too: they may become dynamic (set_motion_type)
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = mass;
    }
    return settings;
}

} // namespace

namespace engine {

bool create_body(WorldImpl& impl, BodyId body, const BodyDesc& desc, float mass) {
    JPH::BodyInterface& bodies = impl.body_interface();
    JPH::Body* created = bodies.CreateBody(creation_settings(impl.core, desc, body, mass));
    if (created == nullptr) { // Jolt's own body count includes articulation parts
        return false;
    }
    const bool active = desc.motion != MotionType::Static;
    bodies.AddBody(created->GetID(), active ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
    impl.core.bodies[body].engine.id = created->GetID();
    impl.body_index.add(created->GetID(), body);
    ++impl.bodies_added;
    return true;
}

void destroy_body(WorldImpl& impl, BodyId body) noexcept {
    const JPH::BodyID id = impl.jolt_id(body);
    impl.body_index.remove(id);
    impl.body_interface().RemoveBody(id);
    impl.body_interface().DestroyBody(id);
}

math::Transform transform(const WorldImpl& impl, BodyId body) noexcept {
    JPH::RVec3 position;
    JPH::Quat rotation;
    impl.body_interface().GetPositionAndRotation(impl.jolt_id(body), position, rotation);
    return {.translation = to_math(position), .rotation = to_math(rotation)};
}

void set_transform(WorldImpl& impl, BodyId body, const math::Transform& transform) noexcept {
    const bool moving = impl.core.bodies[body].motion != MotionType::Static;
    impl.body_interface().SetPositionAndRotation(impl.jolt_id(body), to_jolt(transform.translation),
                                                 to_jolt(transform.rotation),
                                                 moving ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
}

void move_kinematic(WorldImpl& impl, BodyId body, const math::Transform& target, float seconds) noexcept {
    impl.body_interface().MoveKinematic(impl.jolt_id(body), to_jolt(target.translation), to_jolt(target.rotation),
                                        seconds);
}

math::Vec3 linear_velocity(const WorldImpl& impl, BodyId body) noexcept {
    return to_math(impl.body_interface().GetLinearVelocity(impl.jolt_id(body)));
}

math::Vec3 angular_velocity(const WorldImpl& impl, BodyId body) noexcept {
    return to_math(impl.body_interface().GetAngularVelocity(impl.jolt_id(body)));
}

void set_linear_velocity(WorldImpl& impl, BodyId body, math::Vec3 velocity) noexcept {
    impl.body_interface().SetLinearVelocity(impl.jolt_id(body), to_jolt(velocity));
}

void set_angular_velocity(WorldImpl& impl, BodyId body, math::Vec3 velocity) noexcept {
    impl.body_interface().SetAngularVelocity(impl.jolt_id(body), to_jolt(velocity));
}

void add_force(WorldImpl& impl, BodyId body, math::Vec3 force) noexcept {
    impl.body_interface().AddForce(impl.jolt_id(body), to_jolt(force));
}

void add_impulse(WorldImpl& impl, BodyId body, math::Vec3 impulse) noexcept {
    impl.body_interface().AddImpulse(impl.jolt_id(body), to_jolt(impulse));
}

void add_impulse_at(WorldImpl& impl, BodyId body, math::Vec3 impulse, math::Vec3 point) noexcept {
    impl.body_interface().AddImpulse(impl.jolt_id(body), to_jolt(impulse), to_jolt(point));
}

void add_angular_impulse(WorldImpl& impl, BodyId body, math::Vec3 impulse) noexcept {
    impl.body_interface().AddAngularImpulse(impl.jolt_id(body), to_jolt(impulse));
}

float mass(const WorldImpl& impl, BodyId body) noexcept {
    const JPH::BodyLockRead lock{impl.body_locks(), impl.jolt_id(body)};
    return 1.0f / lock.GetBody().GetMotionProperties()->GetInverseMass();
}

bool is_active(const WorldImpl& impl, BodyId body) noexcept {
    return impl.body_interface().IsActive(impl.jolt_id(body));
}

void wake(WorldImpl& impl, BodyId body) noexcept {
    impl.body_interface().ActivateBody(impl.jolt_id(body));
}

void set_motion_type(WorldImpl& impl, BodyId body, MotionType motion) noexcept {
    impl.body_interface().SetMotionType(impl.jolt_id(body), to_jolt(motion), JPH::EActivation::Activate);
}

void set_layer(WorldImpl& impl, BodyId body, Layer layer) noexcept {
    const bool moving = impl.core.bodies[body].motion != MotionType::Static;
    impl.body_interface().SetObjectLayer(impl.jolt_id(body), object_layer(layer, moving));
}

void set_material(WorldImpl& impl, BodyId body, const Material& material) noexcept {
    const JPH::BodyID id = impl.jolt_id(body);
    impl.body_interface().SetFriction(id, material.friction);
    impl.body_interface().SetRestitution(id, material.restitution);
}

} // namespace engine

} // namespace bytee::physics::detail
