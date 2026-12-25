# bytee::physics_jolt — the API implemented with Jolt Physics (docs/architecture.md §10). Jolt is linked privately and
# never appears in a public header.
bytee_physics_fetch_jolt()

add_library(bytee_physics_jolt STATIC
    articulation_build.cpp
    articulations.cpp
    bodies.cpp
    characters.cpp
    constraints.cpp
    contact_collector.cpp
    joints.cpp
    layer_filters.cpp
    queries.cpp
    registry.cpp
    resources.cpp
    shapes.cpp
    world.cpp
)
add_library(bytee::physics_jolt ALIAS bytee_physics_jolt)
target_link_libraries(bytee_physics_jolt PUBLIC bytee::physics PRIVATE Jolt)
bytee_physics_add_front(bytee_physics_jolt)
bytee_physics_configure_target(bytee_physics_jolt)
# Jolt is built without RTTI, which UBSan's vptr check needs for every polymorphic type it sees (GCC: undefined
# typeinfo when linking). Only this check, only here.
if(NOT MSVC)
    target_compile_options(bytee_physics_jolt PRIVATE -fno-sanitize=vptr)
endif()
