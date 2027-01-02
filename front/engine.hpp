#pragma once

// The engine interface: what an implementation defines (in namespace bytee::physics::detail::engine) for the
// front-end (front/*.cpp, compiled into every implementation) to call. The front-end has already validated arguments,
// checked ids and preconditions, and kept the WorldCore records; an engine function only does the engine's work.
//
// Every front-end source includes "world_impl.hpp", the implementation's own (found on its include path), which
// defines WorldImpl with a WorldCore member named `core`.

#include <bytee/physics/world.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

namespace bytee::physics::detail {

struct WorldImpl;

namespace engine {

// World.
[[nodiscard]] std::unique_ptr<WorldImpl> create_world(const WorldDesc& desc);
void step(WorldImpl& impl, float seconds, const ParallelFor& parallel_for);
[[nodiscard]] math::Vec3 gravity(const WorldImpl& impl) noexcept;
void set_gravity(WorldImpl& impl, math::Vec3 gravity) noexcept;
[[nodiscard]] std::span<const ContactEvent> contacts(const WorldImpl& impl) noexcept;
[[nodiscard]] std::span<const ContactEnd> contact_ends(const WorldImpl& impl) noexcept;
[[nodiscard]] std::uint32_t dropped_contacts(const WorldImpl& impl) noexcept;

// Shape resources: the record exists. A convex hull's creation returns its volume (m³).
[[nodiscard]] Result<void> create_mesh(WorldImpl& impl, MeshId mesh, const MeshDesc& desc);
void destroy_mesh(WorldImpl& impl, MeshId mesh) noexcept;
[[nodiscard]] Result<float> create_convex_hull(WorldImpl& impl, ConvexHullId hull, const ConvexHullDesc& desc);
void destroy_convex_hull(WorldImpl& impl, ConvexHullId hull) noexcept;

// Bodies. create_body: the body's record exists (shared fields set); `mass` is the moving body's (kg; kinematic
// bodies keep it for when they become dynamic); false when the engine is full.
[[nodiscard]] bool create_body(WorldImpl& impl, BodyId body, const BodyDesc& desc, float mass);
void destroy_body(WorldImpl& impl, BodyId body) noexcept;
[[nodiscard]] math::Transform transform(const WorldImpl& impl, BodyId body) noexcept;
void set_transform(WorldImpl& impl, BodyId body, const math::Transform& transform) noexcept;
void move_kinematic(WorldImpl& impl, BodyId body, const math::Transform& target, float seconds) noexcept;
[[nodiscard]] math::Vec3 linear_velocity(const WorldImpl& impl, BodyId body) noexcept;
[[nodiscard]] math::Vec3 angular_velocity(const WorldImpl& impl, BodyId body) noexcept;
void set_linear_velocity(WorldImpl& impl, BodyId body, math::Vec3 velocity) noexcept;
void set_angular_velocity(WorldImpl& impl, BodyId body, math::Vec3 velocity) noexcept;
void add_force(WorldImpl& impl, BodyId body, math::Vec3 force) noexcept;
void add_impulse(WorldImpl& impl, BodyId body, math::Vec3 impulse) noexcept;
void add_impulse_at(WorldImpl& impl, BodyId body, math::Vec3 impulse, math::Vec3 point) noexcept;
void add_angular_impulse(WorldImpl& impl, BodyId body, math::Vec3 impulse) noexcept;
[[nodiscard]] float mass(const WorldImpl& impl, BodyId body) noexcept;
[[nodiscard]] bool is_active(const WorldImpl& impl, BodyId body) noexcept; // moving bodies: awake
void wake(WorldImpl& impl, BodyId body) noexcept;
// Runtime changes; the record already holds the new value.
void set_motion_type(WorldImpl& impl, BodyId body, MotionType motion) noexcept;
void set_layer(WorldImpl& impl, BodyId body, Layer layer) noexcept;
void set_material(WorldImpl& impl, BodyId body, const Material& material) noexcept;

// Constraints (the bodies' constraint counts are kept by the front-end).
void create_constraint(WorldImpl& impl, ConstraintId constraint, const ConstraintDesc& desc);
void destroy_constraint(WorldImpl& impl, ConstraintId constraint) noexcept;
void set_angular_motor(WorldImpl& impl, ConstraintId constraint, const Motor& motor) noexcept;
void set_linear_motor(WorldImpl& impl, ConstraintId constraint, const Motor& motor) noexcept;
void set_hinge_target(WorldImpl& impl, ConstraintId constraint, float target) noexcept;
void set_rotation_target(WorldImpl& impl, ConstraintId constraint, math::Quat rotation) noexcept;
void set_angular_velocity_target(WorldImpl& impl, ConstraintId constraint, math::Vec3 velocity) noexcept;
void set_translation_target(WorldImpl& impl, ConstraintId constraint, math::Vec3 target) noexcept;
[[nodiscard]] float hinge_angle(const WorldImpl& impl, ConstraintId constraint) noexcept;

// Articulations. create_articulation: the articulation's record and its parts' body records exist; false when the
// engine is full. destroy_articulation removes the parts' engine bodies too (the front-end erases their records).
[[nodiscard]] bool create_articulation(WorldImpl& impl, ArticulationId articulation, const ArticulationDesc& desc);
void destroy_articulation(WorldImpl& impl, ArticulationId articulation) noexcept;
void drive(WorldImpl& impl, ArticulationId articulation, std::span<const PartDrive> parts) noexcept;
// Places every part (valid world transforms, one per part) and stops all motion.
void teleport(WorldImpl& impl, ArticulationId articulation, std::span<const math::Transform> parts) noexcept;

// Characters. create_character: the character's record and its body's record exist (CharacterRecord::body).
void create_character(WorldImpl& impl, CharacterId character, const CharacterDesc& desc);
void destroy_character(WorldImpl& impl, CharacterId character) noexcept;
void move_character(WorldImpl& impl, CharacterId character, math::Vec3 desired_velocity, float seconds) noexcept;
[[nodiscard]] CharacterState character(const WorldImpl& impl, CharacterId character) noexcept;
void set_character_transform(WorldImpl& impl, CharacterId character, math::Vec3 position, math::Quat rotation) noexcept;

// Queries.
[[nodiscard]] std::optional<Hit> raycast(const WorldImpl& impl, math::Vec3 origin, math::Vec3 direction,
                                         float max_distance, const QueryFilter& filter) noexcept;
[[nodiscard]] std::size_t raycast_all(const WorldImpl& impl, math::Vec3 origin, math::Vec3 direction,
                                      float max_distance, std::span<Hit> hits, const QueryFilter& filter) noexcept;
[[nodiscard]] std::optional<Hit> shape_cast(const WorldImpl& impl, const Shape& shape, const math::Transform& start,
                                            math::Vec3 direction, float max_distance,
                                            const QueryFilter& filter) noexcept;
[[nodiscard]] std::size_t overlap(const WorldImpl& impl, const Shape& shape, const math::Transform& where,
                                  std::span<BodyId> bodies, const QueryFilter& filter) noexcept;

} // namespace engine

} // namespace bytee::physics::detail
