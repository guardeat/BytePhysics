# bytee::physics_fake — a scripted implementation for downstream logic tests (docs/architecture.md §4).
add_library(bytee_physics_fake STATIC
    engine_parts.cpp
    engine_world.cpp
    script.cpp
)
add_library(bytee::physics_fake ALIAS bytee_physics_fake)
target_include_directories(bytee_physics_fake PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(bytee_physics_fake PUBLIC bytee::physics)
bytee_physics_add_front(bytee_physics_fake)
bytee_physics_configure_target(bytee_physics_fake)
