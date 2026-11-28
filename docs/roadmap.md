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
  `bytee::physics_fake`. Contract tests (creation, capacities, invalid descriptions) on both.
- [x] **Step 3 — Bodies & shapes.** Sphere, box, capsule; static / kinematic / dynamic; transforms, velocities,
  impulses, materials, sleeping, user data. Tests: falling, resting, bouncing, layers that do not collide.
- [ ] **Step 4 — Queries.** Raycast (nearest, all), shape cast, overlap, `QueryFilter`.
- [ ] **Step 5 — Contact events.** Collected during the step into a preallocated buffer, read afterwards; closing
  speed; no events inside an articulation.
- [ ] **Step 6 — Constraints & motors.** Fixed, hinge, swing-twist, six-DOF; limits; position / velocity motors.
- [ ] **Step 7 — Articulations.** `create_articulation`, batched `drive` / `read`, `teleport`, impulses, speed, sleep,
  `part_body`, contact events naming parts — ported from ByteAnimation's Jolt ragdoll store, with its tests.
- [ ] **Step 8 — Character controller.** Capsule mover: slide, step up, slopes, pushing dynamic bodies, grounded state.
- [ ] **Step 9 — Fake implementation, benchmarks, docs.** The scripted `bytee::physics_fake` complete, benchmarks
  (step, articulation drive + read, queries, contacts), zero-allocation tests, README.

## ByteAnimation migration (in ByteAnimation, after Step 7)
- **M1** — `anim_physics` on `bytee::physics`: `PhysicalCharacter` over an articulation; `PhysicsBackend`,
  `JoltWorld`, `JoltBackend` and `anim_physics_jolt` removed.
- **M2** — Tests: logic tests on `bytee::physics_fake`; Jolt integration tests on `bytee::physics_jolt`.
- **M3** — Samples on BytePhysics (Ball Toss without raw Jolt; contacts name parts; foot placement raycasts).
- **M4** — Docs: CLAUDE.md layering, architecture §10, glossary.

## Later
- Convex hulls, static triangle meshes, compound shapes, heightfields
- "Stopped touching" contact events, per-pair contact filters, sensors (trigger volumes)
- A second implementation (to prove engine independence beyond the fake)
- Packaging: `install()` + `find_package(BytePhysics)`
