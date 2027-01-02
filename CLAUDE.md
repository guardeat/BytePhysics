# BytePhysics — Project Rules

BytePhysics is an engine-independent 3D physics API in C++23 for the ByteEngine family (namespace `bytee::physics`):
a world of rigid bodies, shapes, constraints with motors, articulations (ragdolls), queries, contact events and a
character controller. Games and libraries (ByteAnimation) program against one API; the physics engine behind it is
**chosen at build time** (Jolt first). It depends only on ByteMath. **Correctness, ease of use and performance — none
optional.**

- Design: `docs/architecture.md`
- Plan: `docs/roadmap.md`

## Workflow
1. One roadmap step at a time. Never implement beyond the current step.
2. Plan the step before coding it; discuss design changes first, update `docs/architecture.md`, then implement.
3. Every step ends with a from-scratch build of **every preset** (`debug`, `release`, `asan`, `tsan`), tests
   passing, benchmarks building, `format_check` clean — then **one commit**. Judge every stage by its **exit code**,
   not only by searching logs for warnings.
4. If a step reveals a problem with an earlier decision, stop and raise it — never silently work around it.

## Zero-noise policy (100% clean)
- Configure, build, link and tests produce **zero warnings** (compiler, linker, CMake, third-party build scripts).
- Running tests and benchmarks produces no output beyond their own results.
- Fix root causes. Suppressing a message is only acceptable when it is provably harmless, and is documented where done.
- Code touching object lifetimes is verified under ASan+UBSan; anything claiming thread safety also under TSan.

## Architecture rules (non-negotiable)
1. Layering: `bytee::math` (ByteMath) ← `bytee::physics` (the API: descriptions, ids, validation; no engine) ←
   one implementation (`bytee::physics_jolt`, or `bytee::physics_scripted` for tests) ← user code. The API never
   includes an implementation; only `bytee::physics_jolt` knows Jolt.
2. **The implementation is chosen at build time** (architecture §4): the API's classes are declared once and defined
   by exactly one implementation library; a program links one. **No virtual dispatch** in the API.
3. Third-party code (Jolt, doctest) is linked `PRIVATE` to the module that needs it and never appears in public
   headers.
4. **No static classes, no singletons, no global mutable state.** Every object is an instance. Sole exception: Jolt's
   process-wide registry, hidden behind a reference-counted lease (architecture §10).
5. **The world owns everything in it.** Users hold strong ids (`BodyId`, `ConstraintId`, `ArticulationId`,
   `CharacterId`), never pointers into the engine. A stale id is a programmer error (asserted, generation-checked).
6. **SI units, ByteMath conventions**: meters, kilograms, seconds, radians; right-handed, Y up. Single precision.
7. **No user callbacks during a step.** What happened in a step (contacts) is read afterwards; a world is used by one
   thread at a time, and its step may share the program's (`step(seconds, jobs)`). The world starts none.
8. Data errors (an impossible description, a full world) return `Result<T>` (`std::expected<T, Error>`); programmer
   errors (stale ids, sizes that disagree) assert.

## Code organization (enforced in review)
1. **Public headers carry only the public API.** Internals live in `include/bytee/physics/detail/` (needed by inline
   code or implementations) or in private headers under `src/`, `front/` and the implementation directories.
   `World`'s functions live in `front/` only; an implementation adds engine functions, never `World` members.
2. **No parallel arrays where a struct fits**; descriptions are structs, collections hold structs.
3. **No sentinel values.** "None" is `std::optional`, an empty span, or an id's explicit invalid state.
4. **Strong ids** (`Id<Tag_>`, one tag per kind): distinct types, not interchangeable integers.
5. **One implementation per rule.** Validation exists once, in `bytee::physics`, and every implementation uses it.
6. **Small units.** Guidelines: a file ≤ ~300 lines, a function ≤ ~50 lines, one responsibility per class.
7. **Batch where it is hot**: per-frame operations on many things (driving and reading an articulation) take spans.
8. **Don't churn good code.**

### Glossary (use these words consistently)
| Term | Meaning |
|---|---|
| world | everything simulated together, stepped by the user (`World`) |
| body | a rigid body: a shape, a motion type, mass and surface properties (`BodyId`) |
| shape | a body's collision geometry: sphere, box, capsule (more later) |
| motion type | static (never moves), kinematic (moved by the user), dynamic (moved by the simulation) |
| layer | a collision category; the world's collision matrix says which layers collide |
| constraint | a joint between two bodies, or a body and the world (`ConstraintId`) |
| motor | a constraint's drive toward a target (position or velocity), spring-like |
| articulation | bodies joined in a tree, created, driven and read as one unit (`ArticulationId`): a ragdoll |
| part | one body of an articulation, by index (parents first) |
| contact event | two bodies touched during a step (`ContactEvent`) |
| query | a question about the world without changing it: raycast, shape cast, overlap |
| character | a capsule moved by the character controller (`CharacterId`): slides along walls, steps up |
| implementation | the engine behind the API (`bytee::physics_jolt`, `bytee::physics_scripted`) |

## Performance rules
- No heap allocation, exceptions, RTTI or locks in per-frame calls (driving, reading, stepping, queries, contacts);
  capacities are set when the world is created. One accepted exception (2026-11-28, architecture §10): Jolt's broad
  phase allocates its tree-update node list through Jolt's allocator during steps that moved bodies (≤ 2 blocks per
  step); the zero-allocation tests bound it. And a step on several threads may lock, to hand out its jobs and put
  threads without one to sleep.
- One call per articulation per frame to drive it and one to read it (spans of parts), never one per part.
- Asserts compile out in Release. Release builds use LTO (it inlines across the API / implementation boundary).
- Measure before and after optimizations that complicate code; keep benchmarks in `benchmarks/`.

## Error handling
- The library never throws.
- Fallible operations return `Result<T>`; create errors with `make_error(ErrorCode::X, "message {}", args...)`.
- Programmer errors: `BYTEE_PHYSICS_ASSERT(condition, "message {}", args...)` — on in Debug, compiled out otherwise
  (`BYTEE_PHYSICS_ASSERTS`: `AUTO` / `ON` / `OFF`).
- No `dynamic_cast` / `typeid`.

## Code style
- Types, classes, enums, concepts: `PascalCase` — `World`, `BodyDesc`, `MotionType::Dynamic`
- Functions, variables: `snake_case` — `create_body()`, `add_impulse()`, `raycast()`
- **Template parameters: `PascalCase_` (trailing underscore)** — `template <class Tag_>`
- Private members: trailing underscore — `bodies_`. Public fields of plain structs: plain — `desc.mass`
- Constants: `k_` prefix — `k_max_layers`
- Macros: `BYTEE_PHYSICS_` prefix, `UPPER_SNAKE_CASE`
- Namespaces (all lowercase): `bytee::physics`, internals in `bytee::physics::detail`; ByteMath as `bytee::math`.
- Files: `snake_case.hpp` / `.cpp`, one main type per file; public headers under `include/bytee/physics/`. CMake
  modules: `snake_case.cmake`.
- Formatting enforced by `.clang-format` (the ByteRender style: 4 spaces, 120 columns). Warnings are errors.
- Comments: plain `//`, explaining why and contracts (units, frames, who owns what); no Doxygen markup.

### Class / struct layout
In this order, omitting empty sections:
```cpp
class Example {
public:   // 1. public types: nested types and `using` aliases used outside the class
private:  // 2. member variables, plus private nested types used only internally
public:   // 3. public functions: constructors, destructor, operators, methods
private:  // 4. private functions, private constructors, friend declarations
};
```
Plain-data structs list their fields first, then any functions.

## Modern C++ (C++23)
- `std::span` instead of pointer + count; `std::expected` (as `Result<T>`) for fallible operations; `std::format`
  for messages; `std::variant` for closed sets of descriptions (shapes, constraint kinds).
- `enum class` always. `[[nodiscard]]`, `constexpr`, `noexcept` where they apply. Designated initializers for
  descriptions.
- `std::source_location` instead of `__FILE__` / `__LINE__`.
- No owning raw pointers or naked `new` / `delete` (Jolt's own reference counting stays inside its implementation).
- Templates when they are the right fit, **always constrained with concepts**.

## Platforms & toolchain
- C++23 with `std::expected`: Apple Clang 16+, Clang 17+, GCC 13+, MSVC 2022 (17.6+).
- Minimum CMake 3.25. ByteMath from the sibling directory when there is one
  (`BYTEE_PHYSICS_BYTEMATH_DIR`), else fetched. Fetched dependencies (ByteMath, Jolt, doctest) come via `FetchContent`,
  pinned by version or commit and SHA-256.
