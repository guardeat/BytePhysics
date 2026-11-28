# BytePhysics

An engine-independent 3D physics API for the ByteEngine family in C++23 (namespace `bytee::physics`): a world of
rigid bodies, shapes, constraints with motors, articulations (ragdolls), queries, contact events and a character
controller. The engine behind it is chosen at build time: a program links `bytee::physics_jolt` (Jolt Physics) or
`bytee::physics_fake` (scripted, for downstream logic tests). There is no virtual dispatch. The API depends only on
[ByteMath](../ByteMath).

```cpp
#include <bytee/physics/physics.hpp>

physics::CollisionMatrix layers;
const physics::Layer props = *layers.add("props");
physics::World world = *physics::World::create({.layers = layers});

world.create_body({.shape = physics::Box{.half_extents = {50, 0.5f, 50}},
                   .transform = {.translation = {0, -0.5f, 0}}, .motion = physics::MotionType::Static});
const physics::BodyId ball = *world.create_body({.shape = physics::Sphere{.radius = 0.11f},
                                                 .transform = {.translation = {0, 2, 0}},
                                                 .layer = props, .mass = 0.45f,
                                                 .material = {.restitution = 0.6f}});
world.step(1.0f / 60.0f);
for (const physics::ContactEvent& contact : world.contacts()) { /* contact.closing_speed, contact.part_a, ... */ }
```

```sh
cmake --preset release && cmake --build --preset release && ctest --preset release
./build/release/bin/bytee_physics_benchmarks
```

Link `bytee::physics` from libraries and exactly one implementation from executables:
`target_link_libraries(game PRIVATE bytee::physics_jolt)`. Tests that script the world include
`<bytee/physics/fake.hpp>` and link `bytee::physics_fake`.

- Rules: [`CLAUDE.md`](CLAUDE.md)
- Design: [`docs/architecture.md`](docs/architecture.md)
- Plan: [`docs/roadmap.md`](docs/roadmap.md)

## License
MIT — see [LICENSE](LICENSE).
