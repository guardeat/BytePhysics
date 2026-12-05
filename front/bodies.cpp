// World's body functions shared by every implementation: validation, ids, records and preconditions; the engine moves
// the bodies.

#include "engine.hpp"
#include "shape_users.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <utility>

namespace bytee::physics {

namespace {

// The record of a body that must be moving (kinematic or dynamic) or dynamic for `function`.
template <class Record_>
const Record_& require(const Record_& record, bool dynamic_only, [[maybe_unused]] const char* function) noexcept {
    BYTEE_PHYSICS_ASSERT(dynamic_only ? record.motion == MotionType::Dynamic : record.motion != MotionType::Static,
                         "{}: the body is {}", function, dynamic_only ? "not dynamic" : "static");
    return record;
}

} // namespace

Result<BodyId> World::create_body(const BodyDesc& desc) {
    detail::WorldImpl& impl = *impl_;
    if (Result<void> valid = detail::validate(desc, impl.core.layers); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    detail::assert_resources_alive(impl.core, desc.shape);
    const float mass = desc.mass.value_or(desc.density * volume(desc.shape));
    const std::optional<BodyId> body = impl.core.bodies.insert({.motion = desc.motion,
                                                                .layer = desc.layer,
                                                                .shape = desc.shape,
                                                                .material = desc.material,
                                                                .sensor = desc.sensor,
                                                                .user_data = desc.user_data});
    if (!body || !detail::engine::create_body(impl, *body, desc, mass)) {
        if (body) {
            impl.core.bodies.erase(*body);
        }
        return make_error(ErrorCode::CapacityExceeded, "the world holds {} bodies already",
                          impl.core.bodies.capacity());
    }
    detail::count_user(impl.core, desc.shape, +1);
    return *body;
}

void World::destroy_body(BodyId body) noexcept {
    detail::WorldImpl& impl = *impl_;
    const auto& record = impl.core.bodies[body];
    BYTEE_PHYSICS_ASSERT(record.constraints == 0, "destroy_body: {} constraints still hold the body",
                         record.constraints);
    BYTEE_PHYSICS_ASSERT(!record.is_owned(), "destroy_body: the body is an articulation part or a character's");
    detail::engine::destroy_body(impl, body);
    detail::count_user(impl.core, record.shape, -1);
    impl.core.bodies.erase(body);
}

bool World::contains(BodyId body) const noexcept {
    return impl_->core.bodies.contains(body);
}

std::uint32_t World::body_count() const noexcept {
    return impl_->core.bodies.size();
}

math::Transform World::transform(BodyId body) const noexcept {
    impl_->core.bodies.assert_contains(body);
    return detail::engine::transform(*impl_, body);
}

void World::set_transform(BodyId body, const math::Transform& transform) noexcept {
    impl_->core.bodies.assert_contains(body);
    detail::assert_transform(transform);
    detail::engine::set_transform(*impl_, body, transform);
}

void World::move_kinematic(BodyId body, const math::Transform& target, float seconds) noexcept {
    BYTEE_PHYSICS_ASSERT(impl_->core.bodies[body].motion == MotionType::Kinematic,
                         "move_kinematic: the body is not kinematic");
    detail::assert_transform(target);
    detail::assert_step(seconds);
    detail::engine::move_kinematic(*impl_, body, target, seconds);
}

math::Vec3 World::linear_velocity(BodyId body) const noexcept {
    impl_->core.bodies.assert_contains(body);
    return detail::engine::linear_velocity(*impl_, body);
}

math::Vec3 World::angular_velocity(BodyId body) const noexcept {
    impl_->core.bodies.assert_contains(body);
    return detail::engine::angular_velocity(*impl_, body);
}

void World::set_linear_velocity(BodyId body, math::Vec3 velocity) noexcept {
    require(impl_->core.bodies[body], false, "set_linear_velocity");
    BYTEE_PHYSICS_ASSERT(detail::is_finite(velocity), "set_linear_velocity: the velocity is not finite");
    detail::engine::set_linear_velocity(*impl_, body, velocity);
}

void World::set_angular_velocity(BodyId body, math::Vec3 velocity) noexcept {
    require(impl_->core.bodies[body], false, "set_angular_velocity");
    BYTEE_PHYSICS_ASSERT(detail::is_finite(velocity), "set_angular_velocity: the velocity is not finite");
    detail::engine::set_angular_velocity(*impl_, body, velocity);
}

void World::add_force(BodyId body, math::Vec3 force) noexcept {
    require(impl_->core.bodies[body], true, "add_force");
    detail::engine::add_force(*impl_, body, force);
}

void World::add_impulse(BodyId body, math::Vec3 impulse) noexcept {
    require(impl_->core.bodies[body], true, "add_impulse");
    detail::engine::add_impulse(*impl_, body, impulse);
}

void World::add_impulse(BodyId body, math::Vec3 impulse, math::Vec3 point) noexcept {
    require(impl_->core.bodies[body], true, "add_impulse");
    detail::engine::add_impulse_at(*impl_, body, impulse, point);
}

void World::add_angular_impulse(BodyId body, math::Vec3 impulse) noexcept {
    require(impl_->core.bodies[body], true, "add_angular_impulse");
    detail::engine::add_angular_impulse(*impl_, body, impulse);
}

MotionType World::motion_type(BodyId body) const noexcept {
    return impl_->core.bodies[body].motion;
}

Layer World::layer(BodyId body) const noexcept {
    return impl_->core.bodies[body].layer;
}

float World::mass(BodyId body) const noexcept {
    require(impl_->core.bodies[body], true, "mass");
    return detail::engine::mass(*impl_, body);
}

bool World::is_asleep(BodyId body) const noexcept {
    return impl_->core.bodies[body].motion != MotionType::Static && !detail::engine::is_active(*impl_, body);
}

void World::wake(BodyId body) noexcept {
    if (impl_->core.bodies[body].motion != MotionType::Static) {
        detail::engine::wake(*impl_, body);
    }
}

std::uint64_t World::user_data(BodyId body) const noexcept {
    return impl_->core.bodies[body].user_data;
}

void World::set_user_data(BodyId body, std::uint64_t user_data) noexcept {
    impl_->core.bodies[body].user_data = user_data;
}

const Shape& World::shape(BodyId body) const noexcept {
    return impl_->core.bodies[body].shape;
}

const math::Transform& World::shape_offset(BodyId body) const noexcept {
    return impl_->core.bodies[body].shape_offset;
}

Material World::material(BodyId body) const noexcept {
    return impl_->core.bodies[body].material;
}

bool World::is_sensor(BodyId body) const noexcept {
    return impl_->core.bodies[body].sensor;
}

std::uint32_t World::list_bodies(std::span<BodyId> bodies) const noexcept {
    std::uint32_t count = 0;
    impl_->core.bodies.for_each_key([&](BodyId body) {
        if (count < bodies.size()) {
            bodies[count++] = body;
        }
    });
    return count;
}

void World::set_motion_type(BodyId body, MotionType motion) noexcept {
    auto& record = impl_->core.bodies[body];
    BYTEE_PHYSICS_ASSERT(record.motion != MotionType::Static && motion != MotionType::Static && !record.is_owned(),
                         "set_motion_type: only between kinematic and dynamic, never for parts or character bodies");
    if (record.motion == motion) {
        return;
    }
    record.motion = motion;
    detail::engine::set_motion_type(*impl_, body, motion);
}

void World::set_layer(BodyId body, Layer layer) noexcept {
    auto& record = impl_->core.bodies[body];
    BYTEE_PHYSICS_ASSERT(impl_->core.layers.contains(layer), "set_layer: layer {}: the world has {} layers",
                         layer.index(), impl_->core.layers.size());
    record.layer = layer;
    detail::engine::set_layer(*impl_, body, layer);
}

void World::set_material(BodyId body, const Material& material) noexcept {
    auto& record = impl_->core.bodies[body];
    detail::assert_material(material);
    record.material = material;
    detail::engine::set_material(*impl_, body, material);
}

} // namespace bytee::physics
