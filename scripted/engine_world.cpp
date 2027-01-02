// The scripted engine: the world itself, bodies and constraints — state kept exactly as told; nothing is simulated.

#include "engine.hpp"
#include "world_impl.hpp"

#include <bytee/physics/detail/validation.hpp>

#include <algorithm>
#include <cstddef>
#include <utility>

namespace bytee::physics::detail::engine {

namespace {

// Moves up to `capacity` pending events into `reported` (reserved to the capacity: no allocation); returns how many
// were dropped.
template <class Event_>
std::uint32_t report(std::vector<Event_>& pending, std::vector<Event_>& reported, std::uint32_t capacity) {
    const std::size_t kept = std::min<std::size_t>(pending.size(), capacity);
    reported.assign(pending.begin(), pending.begin() + static_cast<std::ptrdiff_t>(kept));
    const auto dropped = static_cast<std::uint32_t>(pending.size() - kept);
    pending.clear();
    return dropped;
}

} // namespace

std::unique_ptr<WorldImpl> create_world(const WorldDesc& desc) {
    return std::make_unique<WorldImpl>(desc);
}

void step(WorldImpl& impl, float seconds, const ParallelFor& /*parallel_for*/) {
    // Kinematic bodies arrive where they were sent; everything else stays as it was told.
    impl.core.bodies.for_each([](auto& record) {
        if (record.engine.kinematic_target) {
            record.engine.transform = *std::exchange(record.engine.kinematic_target, std::nullopt);
        }
    });
    // The scripted contacts and ends are this step's.
    impl.dropped_contacts = report(impl.pending_contacts, impl.contacts, impl.core.capacity.contact_events) +
                            report(impl.pending_ends, impl.ends, impl.core.capacity.contact_events);
    ++impl.steps;
    impl.seconds += static_cast<double>(seconds);
}

math::Vec3 gravity(const WorldImpl& impl) noexcept {
    return impl.gravity;
}

void set_gravity(WorldImpl& impl, math::Vec3 gravity) noexcept {
    impl.gravity = gravity;
}

std::span<const ContactEvent> contacts(const WorldImpl& impl) noexcept {
    return impl.contacts;
}

std::span<const ContactEnd> contact_ends(const WorldImpl& impl) noexcept {
    return impl.ends;
}

std::uint32_t dropped_contacts(const WorldImpl& impl) noexcept {
    return impl.dropped_contacts;
}

Result<void> create_mesh(WorldImpl&, MeshId, const MeshDesc&) {
    return {};
}

void destroy_mesh(WorldImpl&, MeshId) noexcept {}

// The scripted implementation cooks nothing: a convex hull's volume is its points' bounding box's (an approximation,
// documented).
Result<float> create_convex_hull(WorldImpl&, ConvexHullId, const ConvexHullDesc& desc) {
    math::Vec3 low = desc.points.front();
    math::Vec3 high = low;
    for (const math::Vec3 p : desc.points) {
        low = math::min(low, p);
        high = math::max(high, p);
    }
    const math::Vec3 size = high - low;
    return size.x * size.y * size.z;
}

void destroy_convex_hull(WorldImpl&, ConvexHullId) noexcept {}

bool create_body(WorldImpl& impl, BodyId body, const BodyDesc& desc, float mass) {
    impl.body(body) = {.transform = desc.transform,
                       .mass = desc.motion != MotionType::Static ? mass : 0.0f,
                       .linear_velocity = desc.linear_velocity,
                       .angular_velocity = desc.angular_velocity};
    return true;
}

void destroy_body(WorldImpl&, BodyId) noexcept {}

math::Transform transform(const WorldImpl& impl, BodyId body) noexcept {
    return impl.body(body).transform;
}

void set_transform(WorldImpl& impl, BodyId body, const math::Transform& transform) noexcept {
    impl.body(body).transform = transform;
}

void move_kinematic(WorldImpl& impl, BodyId body, const math::Transform& target, float) noexcept {
    impl.body(body).kinematic_target = target;
}

math::Vec3 linear_velocity(const WorldImpl& impl, BodyId body) noexcept {
    return impl.body(body).linear_velocity;
}

math::Vec3 angular_velocity(const WorldImpl& impl, BodyId body) noexcept {
    return impl.body(body).angular_velocity;
}

void set_linear_velocity(WorldImpl& impl, BodyId body, math::Vec3 velocity) noexcept {
    impl.body(body).linear_velocity = velocity;
}

void set_angular_velocity(WorldImpl& impl, BodyId body, math::Vec3 velocity) noexcept {
    impl.body(body).angular_velocity = velocity;
}

void add_force(WorldImpl&, BodyId, math::Vec3) noexcept {} // forces act during steps, which simulate nothing

// The linear part of an impulse is exact (Δv = J / m); spin needs inertia, which the scripted world does not model.
void add_impulse(WorldImpl& impl, BodyId body, math::Vec3 impulse) noexcept {
    ScriptedBody& scripted = impl.body(body);
    scripted.linear_velocity += impulse / scripted.mass;
}

void add_impulse_at(WorldImpl& impl, BodyId body, math::Vec3 impulse, math::Vec3) noexcept {
    add_impulse(impl, body, impulse);
}

void add_angular_impulse(WorldImpl&, BodyId, math::Vec3) noexcept {}

float mass(const WorldImpl& impl, BodyId body) noexcept {
    return impl.body(body).mass;
}

bool is_active(const WorldImpl& impl, BodyId body) noexcept {
    return !impl.body(body).asleep;
}

void wake(WorldImpl& impl, BodyId body) noexcept {
    impl.body(body).asleep = false;
}

void set_motion_type(WorldImpl&, BodyId, MotionType) noexcept {} // the record holds it
void set_layer(WorldImpl&, BodyId, Layer) noexcept {}
void set_material(WorldImpl&, BodyId, const Material&) noexcept {}

void create_constraint(WorldImpl& impl, ConstraintId constraint, const ConstraintDesc& desc) {
    impl.core.constraints[constraint].engine.joint = desc.joint;
}

void destroy_constraint(WorldImpl&, ConstraintId) noexcept {}

namespace {

struct SetAngularMotor {
    const Motor& motor;

    void operator()(FixedJoint&) const noexcept {}
    void operator()(HingeJoint& hinge) const noexcept { hinge.motor = motor; }
    void operator()(SwingTwistJoint& joint) const noexcept { joint.motor = motor; }
    void operator()(SixDofJoint& joint) const noexcept { joint.rotation_motor = motor; }
};

} // namespace

void set_angular_motor(WorldImpl& impl, ConstraintId constraint, const Motor& motor) noexcept {
    std::visit(SetAngularMotor{motor}, impl.core.constraints[constraint].engine.joint);
}

void set_linear_motor(WorldImpl& impl, ConstraintId constraint, const Motor& motor) noexcept {
    std::get<SixDofJoint>(impl.core.constraints[constraint].engine.joint).translation_motor = motor;
}

// Targets move nothing in the scripted world.
void set_hinge_target(WorldImpl&, ConstraintId, float) noexcept {}
void set_rotation_target(WorldImpl&, ConstraintId, math::Quat) noexcept {}
void set_angular_velocity_target(WorldImpl&, ConstraintId, math::Vec3) noexcept {}
void set_translation_target(WorldImpl&, ConstraintId, math::Vec3) noexcept {}

float hinge_angle(const WorldImpl&, ConstraintId) noexcept {
    return 0.0f;
}

} // namespace bytee::physics::detail::engine
