cmake_minimum_required(VERSION 3.25)

# std::format needs macOS 13.3+ (libc++ availability). Must be set before project().
if(NOT DEFINED CMAKE_OSX_DEPLOYMENT_TARGET)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "13.3" CACHE STRING "Minimum macOS version")
endif()

project(BytePhysics
    VERSION 0.1.0
    DESCRIPTION "Engine-independent 3D physics API (ByteEngine)"
    LANGUAGES CXX
)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(bytee_physics_options)
include(bytee_physics_compiler)
include(bytee_physics_dependencies)

if(PROJECT_IS_TOP_LEVEL)
    if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
        set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
    endif()
    set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}/bin")
    bytee_physics_enable_sanitizers()
    bytee_physics_add_format_targets()
endif()

bytee_physics_add_bytemath()

# bytee::physics — the API: descriptions, ids, errors, validation. No engine (an implementation library defines the
# world; docs/architecture.md §4).
add_library(bytee_physics STATIC
    src/error.cpp
    src/layers.cpp
    src/shapes.cpp
    src/validation.cpp
    src/validation_articulations.cpp
    src/validation_characters.cpp
    src/validation_joints.cpp
    src/validation_resources.cpp
)
add_library(bytee::physics ALIAS bytee_physics)
target_include_directories(bytee_physics PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(bytee_physics PUBLIC cxx_std_23)
target_link_libraries(bytee_physics PUBLIC bytee::math)
bytee_physics_configure_target(bytee_physics)
if(BYTEE_PHYSICS_ASSERTS STREQUAL "ON")
    target_compile_definitions(bytee_physics PUBLIC BYTEE_PHYSICS_ENABLE_ASSERTS)
elseif(BYTEE_PHYSICS_ASSERTS STREQUAL "OFF")
    target_compile_definitions(bytee_physics PUBLIC BYTEE_PHYSICS_DISABLE_ASSERTS)
endif()

# The front-end: every World function, written once and compiled into each implementation, which supplies the engine
# functions (front/engine.hpp) and a "world_impl.hpp" on its include path (docs/architecture.md §4).
function(bytee_physics_add_front target)
    target_sources(${target} PRIVATE
        "${PROJECT_SOURCE_DIR}/front/articulations.cpp"
        "${PROJECT_SOURCE_DIR}/front/bodies.cpp"
        "${PROJECT_SOURCE_DIR}/front/characters.cpp"
        "${PROJECT_SOURCE_DIR}/front/constraints.cpp"
        "${PROJECT_SOURCE_DIR}/front/queries.cpp"
        "${PROJECT_SOURCE_DIR}/front/resources.cpp"
        "${PROJECT_SOURCE_DIR}/front/world.cpp"
    )
    target_include_directories(${target} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${PROJECT_SOURCE_DIR}/front")
endfunction()

# Publishes an implementation under `name`, linked whole: it defines what bytee::physics only declares, so a library may
# need it that stands behind it on the command line, where GNU ld would no longer look.
function(bytee_physics_add_implementation name target)
    add_library(${target}_whole INTERFACE)
    target_link_libraries(${target}_whole INTERFACE "$<LINK_LIBRARY:WHOLE_ARCHIVE,${target}>")
    add_library(${name} ALIAS ${target}_whole)
endfunction()

# The implementations: a program links exactly one (docs/architecture.md §4).
if(BYTEE_PHYSICS_BUILD_JOLT)
    add_subdirectory(jolt)
endif()
add_subdirectory(scripted)

if(BYTEE_PHYSICS_BUILD_BENCHMARKS AND BYTEE_PHYSICS_BUILD_JOLT)
    add_subdirectory(benchmarks)
endif()

if(BYTEE_PHYSICS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
