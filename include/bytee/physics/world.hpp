#pragma once

// World: everything simulated together, stepped by its user. Declared here once and defined by the implementation
// library the program links (bytee::physics_jolt, bytee::physics_scripted; docs/architecture.md §4).
//
//   physics::CollisionMatrix layers;
//   const physics::Layer props = *layers.add("props");
//   physics::Result<physics::World> world = physics::World::create({.layers = layers});
//   world->step(1.0f / 60.0f);
//
// A world is used by one thread at a time; its step may share the program's threads, world.step(seconds, jobs).

#include <bytee/math/transform.hpp>
#include <bytee/math/vec.hpp>
#include <bytee/physics/articulation.hpp>
#include <bytee/physics/body.hpp>
#include <bytee/physics/character.hpp>
#include <bytee/physics/constraint.hpp>
#include <bytee/physics/contact.hpp>
#include <bytee/physics/error.hpp>
#include <bytee/physics/ids.hpp>
#include <bytee/physics/layers.hpp>
#include <bytee/physics/parallel_for.hpp>
#include <bytee/physics/query.hpp>
#include <bytee/physics/shapes.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

namespace bytee::physics {

// Fixed when the world is created: nothing grows while it runs.
struct WorldCapacity {
    std::uint32_t bodies = 4096;
    std::uint32_t constraints = 4096;
    std::uint32_t articulations = 256;
    std::uint32_t characters = 64;
    std::uint32_t meshes = 256;
    std::uint32_t convex_hulls = 1024;
    std::uint32_t body_pairs = 16384;         // pairs of bodies whose bounds overlap, per step
    std::uint32_t contact_constraints = 8192; // touching pairs the solver handles, per step
    std::uint32_t contact_events = 1024;      // contact events (and, separately, ends) kept per step
};

struct WorldDesc {
    math::Vec3 gravity{0.0f, -9.81f, 0.0f}; // m/s²
    CollisionMatrix layers;
    WorldCapacity capacity;
    // The most threads a step uses, its caller's included, when it is given any (World::step). More than a few pay off
    // only with thousands of moving bodies. 1: always the caller's alone.
    std::uint32_t threads = 4;
};

namespace detail {
struct WorldImpl;   // defined by the implementation library
struct WorldAccess; // how implementations reach a world's WorldImpl (detail/world_core.hpp)
} // namespace detail

class World {
public:
    static constexpr std::uint32_t k_max_threads = 32;

private:
    std::unique_ptr<detail::WorldImpl> impl_;

public:
    // ErrorCode::InvalidArgument for a description no world can have (a zero capacity, no or too many threads, a
    // non-finite gravity).
    [[nodiscard]] static Result<World> create(const WorldDesc& desc = {});

    World(World&& other) noexcept;
    World& operator=(World&& other) noexcept;
    World(const World&) = delete;
    World& operator=(const World&) = delete;
    ~World();

    // Advances the simulation by `seconds` (> 0, asserted). Running out of a capacity during the step (body pairs,
    // contact constraints) is a configuration error: asserted, and some contacts are dropped.
    //
    // `parallel_for`: the program's threads; pass a job pool as it is. The step takes up to WorldDesc::threads of them,
    // none when few bodies move, and keeps them until it is over. Without it, the step runs on its caller alone; bodies
    // end up in the same places either way.
    void step(float seconds, const ParallelFor& parallel_for = {});

    [[nodiscard]] math::Vec3 gravity() const noexcept;
    void set_gravity(math::Vec3 gravity) noexcept;
    [[nodiscard]] const CollisionMatrix& layers() const noexcept;

    // Contact events (contact.hpp) of the last step: bodies that started touching during it, and pairs that stopped,
    // in no particular order (deterministic in single-threaded worlds). Valid until the next step. Beyond
    // WorldCapacity::contact_events of either kind, events are dropped and counted (both kinds together).
    [[nodiscard]] std::span<const ContactEvent> contacts() const noexcept;
    [[nodiscard]] std::span<const ContactEnd> contact_ends() const noexcept;
    [[nodiscard]] std::uint32_t dropped_contacts() const noexcept;

    // Shape resources (shapes.hpp): meshes and convex hulls, cooked once and shared by id. Every function taking a
    // MeshId or ConvexHullId asserts that it names a living one; one cannot be destroyed while bodies use it.
    //
    // ErrorCode::InvalidArgument for data that makes no shape (too few points, bad indices, a flat hull);
    // ErrorCode::CapacityExceeded beyond WorldCapacity::meshes / convex_hulls.
    [[nodiscard]] Result<MeshId> create_mesh(const MeshDesc& desc);
    void destroy_mesh(MeshId mesh) noexcept;
    [[nodiscard]] bool contains(MeshId mesh) const noexcept;
    [[nodiscard]] Result<ConvexHullId> create_convex_hull(const ConvexHullDesc& desc);
    void destroy_convex_hull(ConvexHullId hull) noexcept;
    [[nodiscard]] bool contains(ConvexHullId hull) const noexcept;
    // A shape's volume (m³): primitives' from their size, convex hulls' from the cooked hull; 0 for meshes.
    [[nodiscard]] float volume(const Shape& shape) const noexcept;

    // Bodies (body.hpp). Every function taking a BodyId asserts that it names a living body of this world.
    //
    // ErrorCode::InvalidArgument for an impossible description (a non-positive size, mass or density, a non-unit
    // rotation, a layer not in the matrix, a moving static body); ErrorCode::CapacityExceeded when the world holds
    // WorldCapacity::bodies bodies.
    [[nodiscard]] Result<BodyId> create_body(const BodyDesc& desc);
    void destroy_body(BodyId body) noexcept;
    [[nodiscard]] bool contains(BodyId body) const noexcept; // false once destroyed
    [[nodiscard]] std::uint32_t body_count() const noexcept;

    [[nodiscard]] math::Transform transform(BodyId body) const noexcept;
    // Teleports the body (unit scale; velocities unchanged). Kinematic bodies are moved with move_kinematic instead.
    void set_transform(BodyId body, const math::Transform& transform) noexcept;
    // Kinematic bodies only: sets the velocities that bring the body to `target` in `seconds` (> 0), normally the
    // next step's length, so it pushes what it moves through.
    void move_kinematic(BodyId body, const math::Transform& target, float seconds) noexcept;

    // Velocities in world space: m/s and rad/s. Setting them: moving (kinematic, dynamic) bodies only.
    [[nodiscard]] math::Vec3 linear_velocity(BodyId body) const noexcept;
    [[nodiscard]] math::Vec3 angular_velocity(BodyId body) const noexcept;
    void set_linear_velocity(BodyId body, math::Vec3 velocity) noexcept;
    void set_angular_velocity(BodyId body, math::Vec3 velocity) noexcept;

    // Dynamic bodies only. A force (N) acts during the next step; an impulse (N·s) changes the velocity at once, at
    // the center of mass or at a world-space point (which also spins the body).
    void add_force(BodyId body, math::Vec3 force) noexcept;
    void add_impulse(BodyId body, math::Vec3 impulse) noexcept;
    void add_impulse(BodyId body, math::Vec3 impulse, math::Vec3 point) noexcept;
    void add_angular_impulse(BodyId body, math::Vec3 impulse) noexcept; // N·m·s

    [[nodiscard]] MotionType motion_type(BodyId body) const noexcept;
    [[nodiscard]] Layer layer(BodyId body) const noexcept;
    [[nodiscard]] float mass(BodyId body) const noexcept; // kg; dynamic bodies only

    // A moving body at rest falls asleep (unless BodyDesc::allow_sleeping is false); touching or moving it wakes it.
    // Static bodies are never asleep; waking them does nothing.
    [[nodiscard]] bool is_asleep(BodyId body) const noexcept;
    void wake(BodyId body) noexcept;

    [[nodiscard]] std::uint64_t user_data(BodyId body) const noexcept;
    void set_user_data(BodyId body, std::uint64_t user_data) noexcept;

    // What a body is made of, for drawing and debugging. The shape sits at shape_offset in the body's frame (identity
    // except for articulation parts, PartDesc::shape_offset).
    [[nodiscard]] const Shape& shape(BodyId body) const noexcept;
    [[nodiscard]] const math::Transform& shape_offset(BodyId body) const noexcept;
    [[nodiscard]] Material material(BodyId body) const noexcept;
    [[nodiscard]] bool is_sensor(BodyId body) const noexcept;
    // Writes the ids of living bodies (articulation parts and character bodies included) into `bodies`, in no
    // particular order, up to its size; returns how many were written. A span of body_count() holds them all.
    std::uint32_t list_bodies(std::span<BodyId> bodies) const noexcept;

    // Runtime changes. Motion types change between kinematic and dynamic only (an animated body going limp and
    // back); static bodies stay static, and articulation parts and character bodies keep theirs (asserted).
    void set_motion_type(BodyId body, MotionType motion) noexcept;
    void set_layer(BodyId body, Layer layer) noexcept; // a layer of the world's matrix (asserted)
    void set_material(BodyId body, const Material& material) noexcept;

    // Constraints (constraint.hpp). Every function taking a ConstraintId asserts that it names a living constraint
    // of the kind it works on.
    //
    // The bodies must be living bodies of this world (asserted). ErrorCode::InvalidArgument for an impossible
    // description (non-unit axes, min > max, angles out of range, a body joined to itself, no dynamic body);
    // ErrorCode::CapacityExceeded when the world holds WorldCapacity::constraints constraints. A body cannot be
    // destroyed while constraints hold it (asserted).
    [[nodiscard]] Result<ConstraintId> create_constraint(const ConstraintDesc& desc);
    void destroy_constraint(ConstraintId constraint) noexcept;
    [[nodiscard]] bool contains(ConstraintId constraint) const noexcept; // false once destroyed
    [[nodiscard]] std::uint32_t constraint_count() const noexcept;

    // A motor's mode, spring and force limit: hinge and swing-twist joints' motor, six-DOF joints' rotation motor.
    void set_motor(ConstraintId constraint, const Motor& motor) noexcept;
    void set_translation_motor(ConstraintId constraint, const Motor& motor) noexcept; // six-DOF joints
    // Hinges: the target angle (radians, Position) or angular velocity (rad/s, Velocity).
    void set_motor_target(ConstraintId constraint, float target) noexcept;
    // Swing-twist and six-DOF joints, Position motors: a's target rotation relative to b, in the joint's frame.
    void set_motor_target(ConstraintId constraint, math::Quat rotation) noexcept;
    // Swing-twist and six-DOF joints, Velocity motors: a's target angular velocity relative to b (rad/s, joint frame).
    void set_motor_velocity(ConstraintId constraint, math::Vec3 angular_velocity) noexcept;
    // Six-DOF joints: a's target offset (meters, Position) or velocity (m/s, Velocity) in the joint's frame.
    void set_translation_target(ConstraintId constraint, math::Vec3 target) noexcept;
    // Hinges: the current angle (radians, 0 as created).
    [[nodiscard]] float hinge_angle(ConstraintId constraint) const noexcept;

    // Articulations (articulation.hpp). Every function taking an ArticulationId asserts that it names a living
    // articulation; spans hold one entry per part (asserted).
    //
    // ErrorCode::InvalidArgument for an impossible description (no parts, a parent that is not an earlier part, an
    // invalid shape, mass or limit); ErrorCode::CapacityExceeded when the world has no room for the articulation or
    // its bodies. Its parts are bodies of the world (part_body), destroyed with it.
    [[nodiscard]] Result<ArticulationId> create_articulation(const ArticulationDesc& desc);
    void destroy_articulation(ArticulationId articulation) noexcept;
    [[nodiscard]] bool contains(ArticulationId articulation) const noexcept; // false once destroyed
    [[nodiscard]] std::uint32_t articulation_count() const noexcept;
    [[nodiscard]] std::uint32_t part_count(ArticulationId articulation) const noexcept;
    [[nodiscard]] BodyId part_body(ArticulationId articulation, std::uint32_t part) const noexcept;

    // Sets every part's motor, waking the articulation when any motor is on.
    void drive(ArticulationId articulation, std::span<const PartDrive> parts) noexcept;
    // Every part's world transform.
    void read(ArticulationId articulation, std::span<math::Transform> parts) const noexcept;
    // Places every part (world transforms) and stops all motion.
    void teleport(ArticulationId articulation, std::span<const math::Transform> parts) noexcept;
    // The linear speed of the fastest part (m/s).
    [[nodiscard]] float max_speed(ArticulationId articulation) const noexcept;
    [[nodiscard]] bool is_asleep(ArticulationId articulation) const noexcept;

    // Characters (character.hpp). Every function taking a CharacterId asserts that it names a living character.
    //
    // ErrorCode::InvalidArgument for an impossible description; ErrorCode::CapacityExceeded when the world holds
    // WorldCapacity::characters characters or has no room for the character's body. Characters collide with bodies
    // and with each other; queries and contact events see them through their body (character_body).
    [[nodiscard]] Result<CharacterId> create_character(const CharacterDesc& desc);
    void destroy_character(CharacterId character) noexcept;
    [[nodiscard]] bool contains(CharacterId character) const noexcept; // false once destroyed
    [[nodiscard]] std::uint32_t character_count() const noexcept;
    // Moves the character for `seconds` (> 0), outside the step (before or after it). Horizontally it goes at the
    // desired velocity (m/s) as far as walls, slopes and stairs let it; vertically gravity pulls it, and a positive
    // desired y is a jump, taken only from walkable ground. It rides moving platforms and pushes dynamic bodies.
    void move_character(CharacterId character, math::Vec3 desired_velocity, float seconds) noexcept;
    [[nodiscard]] CharacterState character(CharacterId character) const noexcept;
    // Teleports the character (feet position, facing about +Y) and stops it.
    void set_character_transform(CharacterId character, math::Vec3 position, math::Quat rotation) noexcept;
    // The character's kinematic capsule body: what queries hit and contact events name (its transform is the
    // capsule's center). It moves with the character and ends with it.
    [[nodiscard]] BodyId character_body(CharacterId character) const noexcept;

    // Queries (query.hpp): they never change the world. Directions are unit length and distances positive
    // (asserted); spans are filled from the front.
    //
    // The nearest body a ray hits within `max_distance` meters.
    [[nodiscard]] std::optional<Hit> raycast(math::Vec3 origin, math::Vec3 direction, float max_distance,
                                             const QueryFilter& filter = {}) const noexcept;
    // The nearest `hits.size()` bodies the ray hits, nearest first; returns how many were written.
    std::size_t raycast_all(math::Vec3 origin, math::Vec3 direction, float max_distance, std::span<Hit> hits,
                            const QueryFilter& filter = {}) const noexcept;
    // The first body `shape`, placed at `start`, touches when swept along `direction` up to `max_distance`.
    [[nodiscard]] std::optional<Hit> shape_cast(const Shape& shape, const math::Transform& start, math::Vec3 direction,
                                                float max_distance, const QueryFilter& filter = {}) const noexcept;
    // Bodies touching `shape` placed at `where`, up to `bodies.size()` (in no particular order); returns how many
    // were written.
    std::size_t overlap(const Shape& shape, const math::Transform& where, std::span<BodyId> bodies,
                        const QueryFilter& filter = {}) const noexcept;

private:
    explicit World(std::unique_ptr<detail::WorldImpl> impl) noexcept;
    friend struct detail::WorldAccess;
};

} // namespace bytee::physics
