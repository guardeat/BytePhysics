# BytePhysics — Roadmap

One step per prompt. Each step: plan → implement → from-scratch build of every preset, tests, benchmarks build
(zero noise) → one commit.

- [x] **Step 0 — Rules & design.** `CLAUDE.md`, `docs/architecture.md`, `docs/roadmap.md`. Decisions: the
  implementation is chosen at build time (one implementation library per program, no virtual dispatch);
  articulations (ragdolls) are part of the API with batched drive / read; no mode wrapping a game's own engine
  objects; a character controller in v1; ByteMath for math, Jolt first.
- [x] **Step 1 — Build system.** CMake (static library `bytee::physics`), presets (debug / release / asan / tsan),
  warnings as errors, LTO, sanitizers, `.clang-format` + `format` / `format_check`, doctest and death-test harnesses,
  `config.hpp` with `BYTEE_PHYSICS_ASSERT`, `error.hpp` (`Result`, `make_error`: the library's first source), ByteMath
  from the sibling directory.
- [x] **Step 2 — World core.** `ids.hpp`, `layers.hpp`, `WorldDesc`, `World::create` / `step`; the implementation
  libraries `bytee::physics_jolt` (Jolt fetched, pinned, optimized in Debug; the registry lease) and
  `bytee::physics_scripted`. Contract tests (creation, capacities, invalid descriptions) on both.
- [x] **Step 3 — Bodies & shapes.** Sphere, box, capsule; static / kinematic / dynamic; transforms, velocities,
  impulses, materials, sleeping, user data. Tests: falling, resting, bouncing, layers that do not collide.
- [x] **Step 4 — Queries.** Raycast (nearest, all), shape cast, overlap, `QueryFilter`.
- [x] **Step 5 — Contact events.** Collected during the step into a preallocated buffer, read afterwards; closing
  speed; no events inside an articulation.
- [x] **Step 6 — Constraints & motors.** Fixed, hinge, swing-twist, six-DOF; limits; position / velocity motors.
- [x] **Step 7 — Articulations.** `create_articulation`, batched `drive` / `read`, `teleport`, impulses, speed, sleep,
  `part_body`, contact events naming parts — ported from ByteAnimation's Jolt ragdoll store, with its tests.
- [x] **Step 8 — Character controller.** Capsule mover: slide, step up, slopes, pushing dynamic bodies, grounded state.
- [x] **Step 9 — Scripted implementation, benchmarks, docs.** `bytee::physics_scripted` complete, benchmarks (step,
  articulation drive + read, queries, contacts), zero-allocation tests, README.

## Hardening and additions (approved 2026-11-28)
- [x] **Step 10 — One front-end.** Every `World` function written once in `front/` (validation, asserts, ids, records,
  errors) and compiled into each implementation, which supplies only engine functions (`front/engine.hpp`);
  validation split by area; implementations reach a world through `detail::WorldAccess`; shared test fixtures.
  Jolt's bounded broad-phase allocation accepted as the one documented exception.
- [x] **Step 11 — Fixed-timestep stepper.** `FixedStepper`: an accumulator stepping in fixed steps with a cap on catch-up
  steps per frame and the leftover fraction for interpolation (what ByteAnimation's `JoltWorld::step` did).
- [x] **Step 12 — Introspection and runtime changes.** `shape(id)`, iterating bodies; changing a body's motion type
  (animated ↔ simulated), layer and material; characters given an inner body so queries and contacts see them.
- [x] **Step 13 — Meshes and convex hulls.** Static triangle meshes and convex hulls, cooked once into world-owned
  shape resources shared by many bodies.
- [x] **Step 14 — Sensors and contact ends.** Trigger volumes (overlap events, no response) and "stopped touching"
  contact events.
- [x] **Step 15 — The program's threads.** `step(seconds, jobs)`: a step shares its work with any job pool that has a
  `parallel_for`, with the same results as alone. The world's own threads are gone.

## ByteAnimation migration (in ByteAnimation, after Step 7)
- **M1** — `anim_physics` on `bytee::physics`: `PhysicalCharacter` over an articulation; `PhysicsBackend`,
  `JoltWorld`, `JoltBackend` and `anim_physics_jolt` removed.
- **M2** — Tests: logic tests on `bytee::physics_scripted`; Jolt integration tests on `bytee::physics_jolt`.
- **M3** — Samples on BytePhysics (Ball Toss without raw Jolt; contacts name parts; foot placement raycasts).
- **M4** — Docs: CLAUDE.md layering, architecture §10, glossary.

## Later
- Compound shapes, heightfields
- Per-pair contact filters
- A second implementation (to prove engine independence beyond the scripted one)
- Packaging: `install()` + `find_package(BytePhysics)`
