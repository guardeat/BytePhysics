# bytee::physics_fake — a scripted implementation for downstream logic tests (docs/architecture.md §4).
add_library(bytee_physics_fake STATIC
    articulations.cpp
    bodies.cpp
    characters.cpp
    constraints.cpp
    queries.cpp
    world.cpp
)
add_library(bytee::physics_fake ALIAS bytee_physics_fake)
target_link_libraries(bytee_physics_fake PUBLIC bytee::physics)
bytee_physics_configure_target(bytee_physics_fake)
