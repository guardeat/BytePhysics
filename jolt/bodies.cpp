// World's body functions on Jolt: creation, destruction, transforms, velocities, impulses, sleeping, user data.

#include "shapes.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <utility>

namespace bytee::physics {

namespace {

JPH::EMotionType to_jolt(MotionType motion) noexcept {
    switch (motion) {
    case MotionType::Static: return JPH::EMotionType::Static;
    case MotionType::Kinematic: return JPH::EMotionType::Kinematic;
    case MotionType::Dynamic: return JPH::EMotionType::Dynamic;
    }
    return JPH::EMotionType::Static;
}

MotionType to_api(JPH::EMotionType motion) noexcept {
    switch (motion) {
    case JPH::EMotionType::Static: return MotionType::Static;
    case JPH::EMotionType::Kinematic: return MotionType::Kinematic;
    case JPH::EMotionType::Dynamic: return MotionType::Dynamic;
    }
    return MotionType::Static;
}

JPH::BodyCreationSettings creation_settings(const BodyDesc& desc, BodyId id) {
    const bool moving = desc.motion != MotionType::Static;
    JPH::BodyCreationSettings settings{detail::make_shape(desc.shape), detail::to_jolt(desc.transform.translation),
                                       detail::to_jolt(desc.transform.rotation), to_jolt(desc.motion),
                                       detail::object_layer(desc.layer, moving)};
    settings.mFriction = desc.material.friction;
    settings.mRestitution = desc.material.restitution;
    settings.mLinearDamping = desc.linear_damping;
    settings.mAngularDamping = desc.angular_damping;
    settings.mGravityFactor = desc.gravity_scale;
    settings.mLinearVelocity = detail::to_jolt(desc.linear_velocity);
    settings.mAngularVelocity = detail::to_jolt(desc.angular_velocity);
    settings.mMotionQuality = desc.continuous ? JPH::EMotionQuality::LinearCast : JPH::EMotionQuality::Discrete;
    settings.mAllowSleeping = desc.allow_sleeping;
    settings.mUserData = detail::pack(id);
    if (desc.motion == MotionType::Dynamic) {
        settings.mOverrideMassProperties = JPH::EOverrideMassProperties::CalculateInertia;
        settings.mMassPropertiesOverride.mMass = detail::body_mass(desc);
    }
    return settings;
}

} // namespace

Result<BodyId> World::create_body(const BodyDesc& desc) {
    if (Result<void> valid = detail::validate(desc, impl_->layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    detail::WorldImpl& impl = *impl_;
    const std::optional<BodyId> id = impl.bodies.insert({.user_data = desc.user_data});
    if (!id) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} bodies already", impl.bodies.capacity());
    }
    JPH::BodyInterface& bodies = impl.body_interface();
    JPH::Body* body = bodies.CreateBody(creation_settings(desc, *id));
    if (body == nullptr) { // Jolt's own body count includes bodies other parts of the API create
        impl.bodies.erase(*id);
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} bodies already", impl.bodies.capacity());
    }
    const bool active = desc.motion != MotionType::Static;
    bodies.AddBody(body->GetID(), active ? JPH::EActivation::Activate : JPH::EActivation::DontActivate);
    impl.bodies[*id].id = body->GetID();
    ++impl.bodies_added;
    return *id;
}

void World::destroy_body(BodyId body) noexcept {
    detail::WorldImpl& impl = *impl_;
    BYTEE_PHYSICS_ASSERT(impl.bodies[body].constraints == 0, "destroy_body: {} constraints still hold the body",
                         impl.bodies[body].constraints);
    BYTEE_PHYSICS_ASSERT(!impl.bodies[body].part, "destroy_body: the body is an articulation part");
    const JPH::BodyID id = impl.jolt_id(body);
    impl.body_interface().RemoveBody(id);
    impl.body_interface().DestroyBody(id);
    impl.bodies.erase(body);
}

bool World::contains(BodyId body) const noexcept {
    return impl_->bodies.contains(body);
}

std::uint32_t World::body_count() const noexcept {
    return impl_->bodies.size();
}

math::Transform World::transform(BodyId body) const noexcept {
    JPH::RVec3 position;
    JPH::Quat rotation;
    impl_->body_interface().GetPositionAndRotation(impl_->jolt_id(body), position, rotation);
    return {.translation = detail::to_math(position), .rotation = detail::to_math(rotation)};
}

void World::set_transform(BodyId body, const math::Transform& transform) noexcept {
    detail::assert_transform(transform);
    const MotionType motion = motion_type(body);
    impl_->body_interface().SetPositionAndRotation(
        impl_->jolt_id(body), detail::to_jolt(transform.translation), detail::to_jolt(transform.rotation),
        motion == MotionType::Static ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
}

void World::move_kinematic(BodyId body, const math::Transform& target, float seconds) noexcept {
    detail::assert_transform(target);
    detail::assert_step(seconds);
    BYTEE_PHYSICS_ASSERT(motion_type(body) == MotionType::Kinematic, "move_kinematic: the body is not kinematic");
    impl_->body_interface().MoveKinematic(impl_->jolt_id(body), detail::to_jolt(target.translation),
                                          detail::to_jolt(target.rotation), seconds);
}

math::Vec3 World::linear_velocity(BodyId body) const noexcept {
    return detail::to_math(impl_->body_interface().GetLinearVelocity(impl_->jolt_id(body)));
}

math::Vec3 World::angular_velocity(BodyId body) const noexcept {
    return detail::to_math(impl_->body_interface().GetAngularVelocity(impl_->jolt_id(body)));
}

void World::set_linear_velocity(BodyId body, math::Vec3 velocity) noexcept {
    BYTEE_PHYSICS_ASSERT(motion_type(body) != MotionType::Static && detail::is_finite(velocity),
                         "set_linear_velocity: the body is static or the velocity not finite");
    impl_->body_interface().SetLinearVelocity(impl_->jolt_id(body), detail::to_jolt(velocity));
}

void World::set_angular_velocity(BodyId body, math::Vec3 velocity) noexcept {
    BYTEE_PHYSICS_ASSERT(motion_type(body) != MotionType::Static && detail::is_finite(velocity),
                         "set_angular_velocity: the body is static or the velocity not finite");
    impl_->body_interface().SetAngularVelocity(impl_->jolt_id(body), detail::to_jolt(velocity));
}

void World::add_force(BodyId body, math::Vec3 force) noexcept {
    BYTEE_PHYSICS_ASSERT(motion_type(body) == MotionType::Dynamic, "add_force: the body is not dynamic");
    impl_->body_interface().AddForce(impl_->jolt_id(body), detail::to_jolt(force));
}

void World::add_impulse(BodyId body, math::Vec3 impulse) noexcept {
    BYTEE_PHYSICS_ASSERT(motion_type(body) == MotionType::Dynamic, "add_impulse: the body is not dynamic");
    impl_->body_interface().AddImpulse(impl_->jolt_id(body), detail::to_jolt(impulse));
}

void World::add_impulse(BodyId body, math::Vec3 impulse, math::Vec3 point) noexcept {
    BYTEE_PHYSICS_ASSERT(motion_type(body) == MotionType::Dynamic, "add_impulse: the body is not dynamic");
    impl_->body_interface().AddImpulse(impl_->jolt_id(body), detail::to_jolt(impulse), detail::to_jolt(point));
}

void World::add_angular_impulse(BodyId body, math::Vec3 impulse) noexcept {
    BYTEE_PHYSICS_ASSERT(motion_type(body) == MotionType::Dynamic, "add_angular_impulse: the body is not dynamic");
    impl_->body_interface().AddAngularImpulse(impl_->jolt_id(body), detail::to_jolt(impulse));
}

MotionType World::motion_type(BodyId body) const noexcept {
    return to_api(impl_->body_interface().GetMotionType(impl_->jolt_id(body)));
}

Layer World::layer(BodyId body) const noexcept {
    return detail::api_layer(impl_->body_interface().GetObjectLayer(impl_->jolt_id(body)));
}

float World::mass(BodyId body) const noexcept {
    const JPH::BodyLockRead lock{impl_->body_locks(), impl_->jolt_id(body)};
    const JPH::Body& jolt_body = lock.GetBody();
    BYTEE_PHYSICS_ASSERT(jolt_body.IsDynamic(), "mass: the body is not dynamic");
    return 1.0f / jolt_body.GetMotionProperties()->GetInverseMass();
}

bool World::is_asleep(BodyId body) const noexcept {
    return motion_type(body) != MotionType::Static && !impl_->body_interface().IsActive(impl_->jolt_id(body));
}

void World::wake(BodyId body) noexcept {
    if (motion_type(body) != MotionType::Static) {
        impl_->body_interface().ActivateBody(impl_->jolt_id(body));
    }
}

std::uint64_t World::user_data(BodyId body) const noexcept {
    return impl_->bodies[body].user_data;
}

void World::set_user_data(BodyId body, std::uint64_t user_data) noexcept {
    impl_->bodies[body].user_data = user_data;
}

} // namespace bytee::physics
