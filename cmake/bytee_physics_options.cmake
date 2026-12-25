# User-facing build options. See docs/architecture.md §14.

set(BYTEE_PHYSICS_ASSERTS "AUTO" CACHE STRING "BYTEE_PHYSICS_ASSERT: AUTO (unless NDEBUG), ON, OFF")
set_property(CACHE BYTEE_PHYSICS_ASSERTS PROPERTY STRINGS AUTO ON OFF)
if(NOT BYTEE_PHYSICS_ASSERTS MATCHES "^(AUTO|ON|OFF)$")
    message(FATAL_ERROR "BYTEE_PHYSICS_ASSERTS='${BYTEE_PHYSICS_ASSERTS}' is invalid. Valid values: AUTO, ON, OFF")
endif()

option(BYTEE_PHYSICS_WARNINGS_AS_ERRORS "Treat warnings as errors in BytePhysics targets" ON)
option(BYTEE_PHYSICS_LTO "Link-time optimization for Release builds" ${PROJECT_IS_TOP_LEVEL})
option(BYTEE_PHYSICS_BUILD_JOLT "Build the Jolt implementation (bytee::physics_jolt, fetches Jolt Physics)" ON)
option(BYTEE_PHYSICS_BUILD_TESTS "Build BytePhysics tests" ${PROJECT_IS_TOP_LEVEL})
option(BYTEE_PHYSICS_BUILD_BENCHMARKS "Build BytePhysics micro-benchmarks" ${PROJECT_IS_TOP_LEVEL})

set(BYTEE_PHYSICS_SANITIZE "" CACHE STRING "Sanitizer for top-level builds: address (ASan+UBSan) or thread (TSan)")
set_property(CACHE BYTEE_PHYSICS_SANITIZE PROPERTY STRINGS "" address thread)
if(NOT BYTEE_PHYSICS_SANITIZE MATCHES "^(|address|thread)$")
    message(FATAL_ERROR "BYTEE_PHYSICS_SANITIZE='${BYTEE_PHYSICS_SANITIZE}' is invalid. Valid values: address, thread")
endif()

set(bytemath_sibling "${PROJECT_SOURCE_DIR}/../ByteMath")
if(NOT EXISTS "${bytemath_sibling}/CMakeLists.txt")
    set(bytemath_sibling "")
endif()
set(BYTEE_PHYSICS_BYTEMATH_DIR "${bytemath_sibling}" CACHE PATH
    "ByteMath source directory (used unless a bytee::math target already exists); empty: fetch the pinned version")
