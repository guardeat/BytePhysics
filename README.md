# BytePhysics

An engine-independent 3D physics API for the ByteEngine family in C++23 (namespace `bytee::physics`): a world of
rigid bodies, shapes, constraints with motors, articulations (ragdolls), queries, contact events and a character
controller. The engine behind it is chosen at build time: a program links `bytee::physics_jolt` (Jolt Physics) or
`bytee::physics_scripted` (a test scripts its answers, for downstream logic tests). There is no virtual dispatch. The
API depends only on [ByteMath](https://github.com/guardeat/ByteMath).

```cpp
#include <bytee/physics/physics.hpp>

namespace physics = bytee::physics;

physics::CollisionMatrix layers;
const physics::Layer props = *layers.add("props");
physics::World world = *physics::World::create({.layers = layers});

world.create_body({.shape = physics::Box{.half_extents = {50, 0.5f, 50}},
                   .transform = {.translation = {0, -0.5f, 0}}, .motion = physics::MotionType::Static});
const physics::BodyId ball = *world.create_body({.shape = physics::Sphere{.radius = 0.11f},
                                                 .transform = {.translation = {0, 2, 0}},
                                                 .layer = props, .mass = 0.45f,
                                                 .material = {.restitution = 0.6f}});
world.step(1.0f / 60.0f); // or step(1.0f / 60.0f, jobs): on your job pool, anything with a parallel_for
for (const physics::ContactEvent& contact : world.contacts()) { /* contact.closing_speed, contact.part_a, ... */ }
```

## Use
```cmake
include(FetchContent)
FetchContent_Declare(BytePhysics
    GIT_REPOSITORY https://github.com/guardeat/BytePhysics.git
    GIT_TAG main   # better: pin a commit
)
FetchContent_MakeAvailable(BytePhysics)        # or add_subdirectory(BytePhysics)
target_link_libraries(my_game PRIVATE bytee::physics_jolt)
```
Link `bytee::physics` from libraries and exactly one implementation from executables. Tests that script the world
include `<bytee/physics/scripted.hpp>` and link `bytee::physics_scripted`. ByteMath and Jolt are fetched when the
project does not provide them; a `ByteMath` directory next to BytePhysics is used instead of fetching.

## Build, test, benchmark
```sh
cmake --preset release && cmake --build --preset release && ctest --preset release
./build/release/bin/bytee_physics_benchmarks
```
Moved the directory? CMake's caches record absolute paths: configure once with `cmake --fresh --preset <preset>` (CMake
older than 3.30: delete `build/`).


Requirements: CMake 3.25+ and a C++23 compiler with `std::expected` (Apple Clang 16+, Clang 17+, GCC 13+, MSVC 2022
17.6+).

- Rules: [`CLAUDE.md`](CLAUDE.md)
- Design: [`docs/architecture.md`](docs/architecture.md)
- Plan: [`docs/roadmap.md`](docs/roadmap.md)

## License
MIT — see [LICENSE](LICENSE).
