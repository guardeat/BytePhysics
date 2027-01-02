# bytee::physics_scripted — a scripted implementation for downstream logic tests (docs/architecture.md §4).
add_library(bytee_physics_scripted STATIC
    engine_parts.cpp
    engine_world.cpp
    script.cpp
)
bytee_physics_add_implementation(bytee::physics_scripted bytee_physics_scripted)
target_include_directories(bytee_physics_scripted PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(bytee_physics_scripted PUBLIC bytee::physics)
bytee_physics_add_front(bytee_physics_scripted)
bytee_physics_configure_target(bytee_physics_scripted)
