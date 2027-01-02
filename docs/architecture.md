# BytePhysics — Architecture

## 1. Goals
- **One physics API for the ByteEngine family.** Games, ByteAnimation's physical characters and samples use the same
  world: bodies, constraints, ragdolls, queries, contacts, a character controller. No one drops down to an engine's
  own API to get a ball, a wall or a contact.
- **Engine-independent, chosen at build time.** The API knows no engine; one implementation library is linked into
  a program (Jolt first). No virtual dispatch: calls cost what a direct call costs, and LTO inlines across the
  boundary.
- **Easy to use correctly.** Descriptions as plain structs with designated initializers, strong ids instead of
  pointers, SI units, every precondition written down and asserted in Debug, data errors as `Result`.
- **Animation-ready.** Articulations (ragdolls) are a first-class concept with batched drive and read (one call per
  character per frame each), contact events name the articulation part they touch, and queries answer "where is
  the ground under this foot".
- **Fast.** Capacities are set when the world is created; nothing allocates per frame.

## 2. Modules and layout
```
bytee::math (ByteMath, sibling directory)
   ↑
bytee::physics          the API: descriptions, ids, errors, validation (no engine)
   ↑
bytee::physics_jolt     the API implemented with Jolt Physics (Jolt private)     ─┐ a program links exactly one
bytee::physics_scripted a scripted implementation for downstream logic tests     ─┘
```
```
include/bytee/physics/
  physics.hpp       umbrella header
  config.hpp        BYTEE_PHYSICS_ASSERT and build switches
  error.hpp         ErrorCode, Error, Result<T>, make_error
  ids.hpp           Id<Tag_>: BodyId, ConstraintId, ArticulationId, CharacterId (index + generation)
  layers.hpp        Layer, CollisionMatrix
  shapes.hpp        Sphere, Box, Capsule, ConvexHull, Mesh, Shape (std::variant), MeshDesc, ConvexHullDesc
  body.hpp          MotionType, BodyDesc, Material
  constraint.hpp    Motor, JointLimits, FixedJoint / HingeJoint / SwingTwistJoint / SixDofJoint, ConstraintDesc
  articulation.hpp  PartDesc, PartJoint, ArticulationDesc, PartSprings, PartDrive, PartRef
  query.hpp         Hit, LayerMask, QueryFilter
  contact.hpp       ContactEvent
  character.hpp     CharacterDesc, CharacterState
  parallel_for.hpp  ParallelLoops, ParallelFor: the program's threads, lent to a step
  world.hpp         WorldDesc, World
  fixed_stepper.hpp FixedStepper: fixed steps from frame times
  detail/           internals implementations need: validation, SlotMap, WorldCore (records), WorldAccess
src/                engine-independent code: validation, errors, layers, shapes
front/              the front-end: every World function, written once, compiled into each implementation;
                    engine.hpp, the engine functions an implementation supplies
jolt/               bytee::physics_jolt: the engine functions on Jolt, private headers
scripted/           bytee::physics_scripted: the engine functions, scripted; include/bytee/physics/scripted.hpp
tests/              doctest tests (contract tests run against each implementation), death tests
benchmarks/         micro-benchmarks (Jolt)
```

## 3. Conventions
| | |
|---|---|
| Units | meters, kilograms, seconds, radians, newton-seconds for impulses |
| Frames | world space unless a name says otherwise (`local_frame`, `relative_rotation`); ByteMath: right-handed, Y up |
| Transforms | `math::Transform` with unit scale (bodies do not scale; shapes carry their size) |
| Precision | `float` (single-precision Jolt; a double-precision Jolt build is refused at compile time) |
| Ids | `Id<Tag_>`: a 32-bit index and a 32-bit generation; default-constructed = invalid; a destroyed thing's id never matches again |
| Ownership | the world owns every body, constraint, articulation and character; destroying the world destroys them |

## 4. Build-time implementation
`World` is declared once in `world.hpp` and holds its implementation behind a pointer to an incomplete type:
```cpp
namespace bytee::physics {
namespace detail { struct WorldImpl; }  // defined by the implementation library
class World {
private:
    std::unique_ptr<detail::WorldImpl> impl_;
public:
    [[nodiscard]] static Result<World> create(const WorldDesc& desc);
    ...
};
}
```
Every member function of `World` is written once, in the **front-end** (`front/*.cpp`), and compiled into each
implementation library. The front-end does everything that does not depend on the engine: validation, asserts, ids
and the `detail::WorldCore` records (motion type, layer, user data, constraint counts, part refs, joint kinds), and
error messages. It calls the **engine functions** (`front/engine.hpp`, namespace `detail::engine`) that each
implementation defines next to its `detail::WorldImpl`, which holds a `WorldCore` whose records carry the engine's
own data (`BodyRecord<JoltBody>`, ...). So the Jolt and scripted worlds behave identically wherever the engine is not
involved, by construction. Implementations reach a world's `WorldImpl` through `detail::WorldAccess` (World's only
friend). Libraries built on BytePhysics (ByteAnimation's `anim_physics`) link only
`bytee::physics`; the **executable** links one implementation. Linking none is an undefined-symbol error, linking two
is a duplicate-symbol error — both at link time, never at run time.

- Engine-independent work (validating descriptions, computing derived values) lives in `bytee::physics` and is called
  by every implementation, so behaviour that does not depend on the engine is identical.
- `bytee::physics_scripted` records what it is asked to do and returns what a test scripts (body transforms, contact
  events, query hits). Downstream libraries test their logic with it, exactly and without an engine.
- The cost of the boundary is a direct (non-virtual) call; with LTO, small accessors inline.

## 5. World
```cpp
physics::CollisionMatrix layers;           // which layers collide (default: all pairs)
const physics::Layer scenery = layers.add("scenery");
const physics::Layer props = layers.add("props");
const physics::Layer characters = layers.add("characters");
layers.set(scenery, scenery, false);

auto world = physics::World::create({.gravity = {0.0f, -9.81f, 0.0f}, .layers = layers,
                                     .capacity = {.bodies = 4096, .constraints = 4096}});
world->step(1.0f / 60.0f);
```
- `WorldDesc`: gravity, collision matrix, capacities (bodies, constraints, contact events per step, body pairs),
  the most threads a step uses (4).
- `step(seconds)`, or `step(seconds, jobs)` on the program's threads (§12), advances the simulation; afterwards
  `contacts()` lists what touched during it (§9).
- Fixed steps: `FixedStepper` (header-only, any implementation) turns frame times into fixed steps —
  `advance(frame_seconds, [&](float dt) { drive...; world.step(dt); read contacts...; })` or `advance(world, seconds)` —
  carrying the leftover over, capping catch-up steps per frame (the backlog of a hitch is dropped), and giving
  `alpha()` for render interpolation. This is what ByteAnimation's `JoltWorld::step` did.
- Layers: up to 32 named layers; the matrix is symmetric. Static bodies are kept apart from moving ones internally
  (the engine's broad phase), so users only think in layers.

## 6. Bodies and shapes
```cpp
const physics::BodyId ball = *world->create_body({
    .shape = physics::Sphere{.radius = 0.11f},
    .transform = {.translation = {0.0f, 1.5f, 0.0f}},
    .motion = physics::MotionType::Dynamic,
    .layer = props,
    .mass = 0.45f,
    .material = {.friction = 0.6f, .restitution = 0.6f},
    .linear_velocity = {0.0f, 2.0f, 12.0f},
});
world->add_impulse(ball, {0.0f, 3.0f, 0.0f});
const math::Transform where = world->transform(ball);
```
- Shapes: `Sphere`, `Box` (half extents), `Capsule` (radius, half height along local Y), and two kinds cooked once
  into world-owned resources shared by id: `ConvexHull{ConvexHullId}` (`create_convex_hull` from points; any body,
  articulation part or query) and `Mesh{MeshId}` (`create_mesh` from vertices and triangles; static bodies only, never
  a query shape). A resource cannot be destroyed while bodies use it (counted in its record). `World::volume(shape)`
  covers every shape (a hull's volume comes from cooking; flat hulls are refused); the scripted implementation
  approximates a hull's volume by its points' bounding box. Later: compounds, heightfields.
- Motion types: static, kinematic (`move_kinematic(id, target, seconds)` sets the velocity that reaches the target in
  one step), dynamic. Mass is given (`std::optional<float> mass`, kg; inertia from the shape) or, when none,
  `density` × the shape's volume (computed once, in the API).
- Per body: transform (get, `set_transform` teleports), linear / angular velocity (get, set), forces, impulses (at the
  center of mass or at a point), angular impulses, damping, gravity scale, material, continuous collision for fast
  bodies, sleeping (`is_asleep`, `wake`), user data (`std::uint64_t`), destroy.
- Introspection (drawing, debugging): `shape`, `shape_offset` (articulation parts), `material`, `list_bodies` (into a
  span of `body_count()`).
- Runtime changes: `set_motion_type` between kinematic and dynamic (an animated body going limp and back; moving
  bodies get mass properties at creation so they can switch), `set_layer`, `set_material`. Static bodies stay static;
  articulation parts and character bodies belong to what made them (asserted).
- Ids come from `detail::SlotMap` (fixed capacity, a generation per slot), shared by every implementation. Jolt
  bodies carry their `BodyId` as Jolt user data, so contacts and queries map back to ids without a lookup.
- `create_body` returns `ErrorCode::CapacityExceeded` when the world is full and `ErrorCode::InvalidArgument` for
  impossible descriptions (non-positive mass or size, a non-unit rotation).

## 7. Constraints and motors
```cpp
const physics::ConstraintId hinge = *world->create_constraint({
    .a = door, .b = std::nullopt,                         // a: what the joint moves; b: what it hangs from (none: the world)
    .joint = physics::HingeJoint{.anchor = {...}, .axis = math::axis::y,
                                 .limits = physics::Limits{.min = -1.5f, .max = 1.5f},
                                 .motor = {.mode = physics::MotorMode::Position, .frequency = 4.0f}},
});
world->set_motor_target(hinge, 0.8f);
```
- Joints v1: fixed, hinge (one axis, optional limits), swing-twist (a cone and a twist range: shoulders, hips), six-DOF
  (each axis locked, free or limited — `AxisLimit` = `std::variant<LockedAxis, FreeAxis, Limits>` — with
  translation and rotation motors: the anchor that pulls an articulation's root to a target).
- Frames are given in world space at creation; angles and offsets are 0 in the creation pose and motor targets
  describe a relative to b (Jolt: body 1 = b or the world, body 2 = a).
- `Motor`: off, position (spring toward a target with a frequency and damping ratio, mass-independent) or velocity;
  maximum force / torque. `set_motor`, `set_translation_motor`, `set_motor_target` (hinge angle; swing-twist /
  six-DOF rotation), `set_motor_velocity`, `set_translation_target`, `hinge_angle`. Calls on the wrong joint kind
  assert. Motor targets per part of an articulation go through its batched drive (§8).
- A body held by constraints cannot be destroyed (asserted): constraints are destroyed first.

## 8. Articulations (ragdolls)
A tree of bodies created, driven and read as one unit — what a physical character needs, mapped to the engine's
optimized form (Jolt's `Ragdoll`).
```cpp
const physics::ArticulationId body = *world->create_articulation({
    .parts = parts,          // PartDesc: world transform (its joint), shape + shape_offset, mass, parent (earlier part),
                             // joint limits (SwingTwistLimits or HingeLimits, axes in the part's frame)
    .layer = characters,     // a part never collides with its parent or children
    .springs = {.frequency = 8.0f, .damping = 1.0f},
});
// every frame, one call each:
world->drive(body, part_drives);       // span<const PartDrive>: target (root: world transform; others: rotation
                                       // relative to the parent part) and strength in [0, 1] (0: motor off)
world->step(dt);
world->read(body, part_transforms);    // span<math::Transform>: every part's world transform
```
- The root is always anchored to the world by a six-DOF joint whose motors pull it to its target; at strength 0 its
  motors are off and every axis is free, so the articulation is limp.
- Also: `teleport` (place every part, stop all motion), `max_speed`, `is_asleep`, `part_body(body, part)` (the part's
  `BodyId`: impulses, velocities, contacts and queries use the body API), destroy. Parts are bodies of the world
  (they cannot be destroyed on their own) and contact events name them (`PartRef`); contacts between two parts of
  one articulation are not reported; `QueryFilter::ignore_articulation` skips a character's own parts.
- Part masses may be evened out by the implementation for a stable simulation (Jolt's `RagdollSettings::Stabilize`).
- This is the contract ByteAnimation's `PhysicsBackend` has today (create, drive, read, teleport, impulse, speed,
  sleep), so ByteAnimation's physical characters move onto it without changing behaviour.

## 9. Queries and contact events
```cpp
if (const std::optional<physics::Hit> hit =
        world->raycast(foot + math::Vec3{0, 0.5f, 0}, -math::axis::y, 1.5f, {.layers = {scenery}})) {
    ground_height = hit->point.y;     // hit->body, hit->normal, hit->distance
}
for (const physics::ContactEvent& contact : world->contacts()) {
    // contact.a, contact.b (BodyId), contact.point, contact.normal (from a into b), contact.closing_speed (m/s),
    // contact.part_a / part_b: the articulation part a body belongs to, if any
}
```
- Queries: `raycast` (nearest hit), `raycast_all` (the nearest N hits into a span, nearest first), `shape_cast`
  (sphere / box / capsule swept along a direction), `overlap` (bodies touching a shape, into a span); one `Hit`
  type (body, point, surface normal, distance). A `QueryFilter` selects layers (`LayerMask`) and can ignore bodies
  or an articulation (a character's own parts). Queries never allocate: Jolt query shapes live on the stack
  (embedded), collectors write into the caller's spans.
- Contact events: bodies that started touching during the last step, with the closing speed at first touch — what a
  game turns into hits, sounds or damage. Contacts within one articulation are not reported. Events are collected
  inside the step (thread-safely, into the capacity set at creation) and read afterwards; no user code runs during a
  step (but the `parallel_for` that carries it, §12). Pairs that stopped touching are reported too (`contact_ends()`, `ContactEnd`); Jolt names only the bodies' ids
  then, so the Jolt implementation keeps a `JoltBodyIndex` (Jolt id with its sequence number → `BodyId`) and a body
  destroyed while touching reports no end. Beyond `WorldCapacity::contact_events` of either kind, events are dropped
  and counted (`dropped_contacts()`). Events are per touching pair of shapes (a body crossing a mesh touches its
  triangles in turn). Later: per-pair filters.
- Sensors (`BodyDesc::sensor`): trigger volumes that report the moving bodies they touch as contact events and ends,
  never pushing them; queries skip them unless `QueryFilter::sensors`; `is_sensor(id)`.

## 10. Jolt implementation (`bytee::physics_jolt`)
- One `JPH::PhysicsSystem` per `World`, Jolt's temp allocator sized from the `WorldDesc`.
- Jolt's process-wide registry (allocator hooks, factory, type registration) is initialized by the first `World` and
  released by the last, through a reference-counted lease — the only global state, never visible in the API.
- Layers map to Jolt object layers; the collision matrix becomes Jolt's object-layer pair filter; static and moving
  broad-phase layers are derived from motion types.
- Articulations use `JPH::Ragdoll` (swing-twist joints with motors, a group filter so parts do not collide), the root
  anchor a six-DOF constraint to the world. Contact events come from a contact listener that writes into a
  preallocated, lock-free buffer.
- Character controller (§11) uses `JPH::CharacterVirtual`.
- Moves from ByteAnimation (`physics_jolt/`): the ragdoll store, the body build, the runtime lease and their tests.
- Allocation: our code allocates nothing per frame, and neither does Jolt, with one exception inside Jolt — its broad
  phase rebuilds the part of its tree that moving bodies changed during a step and allocates that update's node list
  through Jolt's allocator (`QuadTree::UpdatePrepare`, ≤ 2 blocks per step). Accepted (2026-11-28): removing it would
  take a pool behind Jolt's process-wide allocation hooks (more global state) or a patched Jolt.

## 11. Character controller
```cpp
const physics::CharacterId player = *world->create_character({
    .capsule = {.radius = 0.3f, .half_height = 0.6f}, .position = {0, 0, 0},   // position: the feet
    .layer = characters, .max_slope = math::radians(45.0f), .step_height = 0.3f});
world->move_character(player, desired_velocity, dt); // gravity, sliding along walls, stepping up, pushing props
const physics::CharacterState state = world->character(player); // position, velocity, ground (normal, velocity, body)
```
- A kinematic capsule (Jolt `CharacterVirtual`, moved with `ExtendedUpdate`): the user says where it wants to go,
  the controller says where it can. Horizontal motion follows the desired velocity; gravity pulls it; a positive
  desired y is a jump, taken only from walkable ground. It pushes dynamic bodies (`mass`, `max_push_force`), rides
  moving platforms and collides with other characters.
- Each character has a kinematic capsule body (`character_body`, Jolt's inner body, its transform the capsule's
  center): queries hit it, contact events name it, dynamic bodies land on it. It moves with the character and ends
  with it.
- Animation drives the visible body (a physical character's articulation follows the controller's position);
  the controller decides where the character is.

## 12. Threading
- A `World` is used by one thread at a time; different worlds are independent.
- **The world has no threads.** Only `step` uses more than its caller's, and only when the program lends them:
  `world.step(dt, jobs)`, where `jobs` is anything with `parallel_for(count, range_size, function)` (`ParallelLoops`),
  such as ByteRuntime's `JobPool`. So physics and the rest of the program take turns on one set of threads. Passed per
  step: the world keeps no reference to it.
- A step takes one thread more per 200 moving bodies, up to `WorldDesc::threads` (4). Measured: with fewer bodies, waking
  a thread costs more than it saves, and four threads are about as fast as any number up to some thousands of bodies. So
  a program can always pass its pool; a small scene steps on its caller alone.
- Bodies move exactly alike with any number of threads, for the same inputs and build; only the order of `contacts()`
  may differ.
- Jolt splits a step into jobs that wait for each other and start new ones; a loop has no such thing. So **one loop
  spans the whole step** (`jolt/step_jobs.hpp`): the thread that comes first takes the step, the others do the jobs that
  come up, sleeping while there are none. Whoever waits for jobs does those nobody has taken, so no helper is ever
  needed: a loop that runs everything on its caller, as a busy pool's does, only makes the step slower. This is why one
  `parallel_for` is all a program has to give.
- The threads a step takes belong to it until it is over. Measurements: `bytee_runtime_physics_benchmarks` in ByteRuntime.

## 13. Errors
- `Result<T>` = `std::expected<T, Error>`; `Error { ErrorCode code; std::string message; }`; codes:
  `InvalidArgument` (an impossible description), `CapacityExceeded` (the world is full).
- `BYTEE_PHYSICS_ASSERT` for programmer errors: stale or foreign ids, span sizes that disagree with an articulation,
  calls during a step.

## 14. Build and testing
- An implementation is linked whole, so a program lists its libraries in any order: linkers that read static libraries
  once, in order (GNU ld), would else miss what a library further back asks of it.
- CMake: `bytee::physics` (static library), `bytee::physics_jolt` and `bytee::physics_scripted` (static libraries, each
  linking `bytee::physics` publicly). ByteMath from `BYTEE_PHYSICS_BYTEMATH_DIR` (default: the
  sibling `../ByteMath`; without one, a pinned commit is fetched) unless a `bytee::math` target exists;
  Jolt fetched (pinned) unless a `Jolt` target exists.
- Presets `debug`, `release` (LTO), `asan`, `tsan`; Jolt is compiled optimized in Debug too (unoptimized it dominates
  every debug step). The tsan preset runs tests with `tests/tsan_suppressions.txt`: one documented, provably
  harmless race in Jolt's debug-only mutex owner check.
- Tests (doctest): **contract tests** (`tests/contract/`) — behaviour any implementation must have (ids, validation,
  capacities, stored state, the articulation contract) — compiled once per implementation; Jolt simulation tests
  (`tests/jolt/`); the scripted implementation's tests (`tests/scripted/`); death tests for the asserts;
  zero-allocation tests (`tests/allocation/`: operator new replaced, Jolt's allocation hooks counted) for per-frame
  calls on both implementations.
- Tests script a world through `<bytee/physics/scripted.hpp>` (`bytee::physics_scripted` only): ray / shape-cast hits,
  overlaps, contact events and ends for the next step, sleep, character ground; it records each articulation's last
  drive and counts drives, teleports and steps. Scripted answers
  are filtered like real ones (distance, destroyed bodies, `QueryFilter`).
- Benchmarks (`bytee_physics_benchmarks [--quick]`, run quick in ctest): stepping N bodies,
  articulation drive + read and whole frames per character, each query kind, contact collection per event.

## 15. ByteAnimation on BytePhysics
- `anim_physics` depends on `bytee::physics` (API only): `PhysicalCharacter` builds its articulation from the
  skeleton (`RagdollDesc` stays in ByteAnimation: capsules from bones, limits, stiffness → part strength) and keeps
  its reactions. `PhysicsBackend`, `JoltWorld`, `JoltBackend` and `anim_physics_jolt` go away; games create a
  `physics::World` and pass it.
- ByteAnimation's logic tests run on `bytee::physics_scripted`; its Jolt-backed tests become BytePhysics tests or
  integration tests linking `bytee::physics_jolt`.
- Samples: Ball Toss's balls, walls, contacts and movement use BytePhysics (no raw Jolt); contact events name the
  part a ball struck; foot placement can raycast the level.
