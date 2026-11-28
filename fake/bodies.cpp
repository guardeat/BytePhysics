// World's body functions in the fake implementation: state is stored and returned exactly; nothing is simulated.

#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <utility>

namespace bytee::physics {

Result<BodyId> World::create_body(const BodyDesc& desc) {
    if (Result<void> valid = detail::validate(desc, impl_->layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::optional<BodyId> id = impl_->bodies.insert({
        .transform = desc.transform,
        .motion = desc.motion,
        .layer = desc.layer,
        .mass = desc.motion == MotionType::Dynamic ? detail::body_mass(desc) : 0.0f,
        .linear_velocity = desc.linear_velocity,
        .angular_velocity = desc.angular_velocity,
        .user_data = desc.user_data,
    });
    if (!id) {
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} bodies already", impl_->bodies.capacity());
    }
    return *id;
}

void World::destroy_body(BodyId body) noexcept {
    BYTEE_PHYSICS_ASSERT(impl_->bodies[body].constraints == 0, "destroy_body: {} constraints still hold the body",
                         impl_->bodies[body].constraints);
    BYTEE_PHYSICS_ASSERT(!impl_->bodies[body].part, "destroy_body: the body is an articulation part");
    impl_->bodies.erase(body);
}

bool World::contains(BodyId body) const noexcept {
    return impl_->bodies.contains(body);
}

std::uint32_t World::body_count() const noexcept {
    return impl_->bodies.size();
}

math::Transform World::transform(BodyId body) const noexcept {
    return impl_->bodies[body].transform;
}

void World::set_transform(BodyId body, const math::Transform& transform) noexcept {
    detail::assert_transform(transform);
    impl_->bodies[body].transform = transform;
}

void World::move_kinematic(BodyId body, const math::Transform& target, float seconds) noexcept {
    detail::assert_transform(target);
    detail::assert_step(seconds);
    detail::FakeBody& fake = impl_->bodies[body];
    BYTEE_PHYSICS_ASSERT(fake.motion == MotionType::Kinematic, "move_kinematic: the body is not kinematic");
    fake.kinematic_target = target;
}

math::Vec3 World::linear_velocity(BodyId body) const noexcept {
    return impl_->bodies[body].linear_velocity;
}

math::Vec3 World::angular_velocity(BodyId body) const noexcept {
    return impl_->bodies[body].angular_velocity;
}

void World::set_linear_velocity(BodyId body, math::Vec3 velocity) noexcept {
    detail::FakeBody& fake = impl_->bodies[body];
    BYTEE_PHYSICS_ASSERT(fake.motion != MotionType::Static && detail::is_finite(velocity),
                         "set_linear_velocity: the body is static or the velocity not finite");
    fake.linear_velocity = velocity;
}

void World::set_angular_velocity(BodyId body, math::Vec3 velocity) noexcept {
    detail::FakeBody& fake = impl_->bodies[body];
    BYTEE_PHYSICS_ASSERT(fake.motion != MotionType::Static && detail::is_finite(velocity),
                         "set_angular_velocity: the body is static or the velocity not finite");
    fake.angular_velocity = velocity;
}

void World::add_force(BodyId body, [[maybe_unused]] math::Vec3 force) noexcept {
    BYTEE_PHYSICS_ASSERT(motion_type(body) == MotionType::Dynamic, "add_force: the body is not dynamic");
}

// The linear part of an impulse is exact (Δv = J / m); spin needs inertia, which the fake does not model.
void World::add_impulse(BodyId body, math::Vec3 impulse) noexcept {
    detail::FakeBody& fake = impl_->bodies[body];
    BYTEE_PHYSICS_ASSERT(fake.motion == MotionType::Dynamic, "add_impulse: the body is not dynamic");
    fake.linear_velocity += impulse / fake.mass;
}

void World::add_impulse(BodyId body, math::Vec3 impulse, [[maybe_unused]] math::Vec3 point) noexcept {
    add_impulse(body, impulse);
}

void World::add_angular_impulse(BodyId body, [[maybe_unused]] math::Vec3 impulse) noexcept {
    BYTEE_PHYSICS_ASSERT(motion_type(body) == MotionType::Dynamic, "add_angular_impulse: the body is not dynamic");
}

MotionType World::motion_type(BodyId body) const noexcept {
    return impl_->bodies[body].motion;
}

Layer World::layer(BodyId body) const noexcept {
    return impl_->bodies[body].layer;
}

float World::mass(BodyId body) const noexcept {
    const detail::FakeBody& fake = impl_->bodies[body];
    BYTEE_PHYSICS_ASSERT(fake.motion == MotionType::Dynamic, "mass: the body is not dynamic");
    return fake.mass;
}

bool World::is_asleep(BodyId body) const noexcept {
    return impl_->bodies[body].asleep;
}

void World::wake(BodyId body) noexcept {
    impl_->bodies[body].asleep = false;
}

std::uint64_t World::user_data(BodyId body) const noexcept {
    return impl_->bodies[body].user_data;
}

void World::set_user_data(BodyId body, std::uint64_t user_data) noexcept {
    impl_->bodies[body].user_data = user_data;
}

} // namespace bytee::physics
