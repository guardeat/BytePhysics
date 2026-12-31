# Dependencies. The API depends only on ByteMath; Jolt is for bytee::physics_jolt and doctest for tests, both pinned
# by SHA-256.

# Populate directly instead of through a sub-build, whose own cache records absolute paths: after the project directory
# is moved, `cmake --fresh` is then enough (CMake 3.30+; older versions need the build directory deleted).
if(POLICY CMP0168)
    cmake_policy(SET CMP0168 NEW)
endif()
include(FetchContent)

# doctest: header-only test framework; its own CMake is not used.
function(bytee_physics_fetch_doctest)
    if(TARGET bytee_physics_doctest)
        return()
    endif()
    FetchContent_Declare(doctest
        URL https://github.com/doctest/doctest/archive/refs/tags/v2.4.12.tar.gz
        URL_HASH SHA256=73381c7aa4dee704bd935609668cf41880ea7f19fa0504a200e13b74999c2d70
        SOURCE_SUBDIR do-not-build
    )
    FetchContent_MakeAvailable(doctest)
    add_library(bytee_physics_doctest INTERFACE)
    target_include_directories(bytee_physics_doctest SYSTEM INTERFACE "${doctest_SOURCE_DIR}")
    # doctest only declares std::ostream by default, which MSVC's standard library does not get along with.
    target_compile_definitions(bytee_physics_doctest INTERFACE DOCTEST_CONFIG_USE_STD_HEADERS)
endfunction()

# ByteMath: header-only, from BYTEE_PHYSICS_BYTEMATH_DIR (the sibling directory, when there is one) or else fetched,
# unless the parent project already provides bytee::math. Its own CMake is added by hand (SOURCE_SUBDIR do-not-build)
# because FetchContent_Declare knows EXCLUDE_FROM_ALL only since CMake 3.28.
function(bytee_physics_add_bytemath)
    if(TARGET bytee::math)
        return()
    endif()
    set(source_dir "${BYTEE_PHYSICS_BYTEMATH_DIR}")
    if(NOT source_dir)
        FetchContent_Declare(bytemath
            URL https://github.com/guardeat/ByteMath/archive/da0c4bc5ce6247b3a736b679a5076e192ec36e1d.tar.gz
            URL_HASH SHA256=a1b3a8b280e2a25eb46ea9e1a62161cc94cd596616299362a92ca0ce54fef6cb
            SOURCE_SUBDIR do-not-build
        )
        FetchContent_MakeAvailable(bytemath)
        set(source_dir "${bytemath_SOURCE_DIR}")
    elseif(NOT EXISTS "${source_dir}/CMakeLists.txt")
        message(FATAL_ERROR "ByteMath not found in BYTEE_PHYSICS_BYTEMATH_DIR='${source_dir}'")
    endif()
    add_subdirectory("${source_dir}" "${PROJECT_BINARY_DIR}/_deps/bytemath" EXCLUDE_FROM_ALL)
endfunction()

# Jolt Physics for bytee::physics_jolt (linked privately). Built with its own CMake: no tools, tests, GPU compute,
# debug renderer or profiler; floating-point exception traps off (they would fire in other code running during a
# step); the same MSVC runtime library as everything else; its own warning flags off (third-party code); its headers
# are SYSTEM includes for our targets. Single precision (jolt/jolt.hpp refuses a double-precision build).
function(bytee_physics_fetch_jolt)
    if(TARGET Jolt)
        return()
    endif()
    foreach(option IN ITEMS ENABLE_ALL_WARNINGS OVERRIDE_CXX_FLAGS INTERPROCEDURAL_OPTIMIZATION
                            FLOATING_POINT_EXCEPTIONS_ENABLED DEBUG_RENDERER_IN_DEBUG_AND_RELEASE
                            PROFILER_IN_DEBUG_AND_RELEASE ENABLE_OBJECT_STREAM ENABLE_INSTALL GENERATE_DEBUG_SYMBOLS
                            USE_STATIC_MSVC_RUNTIME_LIBRARY
                            JPH_USE_DX12 JPH_USE_VK JPH_USE_MTL JPH_USE_CPU_COMPUTE
                            TARGET_UNIT_TESTS TARGET_HELLO_WORLD TARGET_PERFORMANCE_TEST TARGET_SAMPLES TARGET_VIEWER)
        set(${option} OFF CACHE BOOL "" FORCE)
    endforeach()
    # The features turned off above leave some of Jolt's source files empty; macOS ranlib warns about each empty
    # object file ("has no symbols"). Provably harmless, so silenced for Jolt only (this function's scope).
    # Apple's ar builds the symbol table itself (warning too), so it skips it (S) and the quiet ranlib builds it.
    if(APPLE)
        set(CMAKE_CXX_ARCHIVE_CREATE "<CMAKE_AR> Sqc <TARGET> <LINK_FLAGS> <OBJECTS>")
        set(CMAKE_CXX_ARCHIVE_APPEND "<CMAKE_AR> Sq <TARGET> <LINK_FLAGS> <OBJECTS>")
        set(CMAKE_CXX_ARCHIVE_FINISH "<CMAKE_RANLIB> -no_warning_for_no_symbols -c <TARGET>")
    endif()
    # Jolt is optimized in Debug too (below): MSVC refuses /O2 with the runtime checks and warns when it overrides
    # /Od and /Ob0, so all three are dropped for Jolt only (this function's scope).
    foreach(flag IN ITEMS /RTC1 /Od /Ob0)
        string(REPLACE "${flag}" "" CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG}")
    endforeach()
    FetchContent_Declare(jolt
        URL https://github.com/jrouwe/JoltPhysics/archive/refs/tags/v5.7.0.tar.gz
        URL_HASH SHA256=9a0a405f2375dc4bd9f72486c56e1cbc7794c6a62e42fc48fadea45dfc93dacc
        SOURCE_SUBDIR Build
        SYSTEM
    )
    FetchContent_MakeAvailable(jolt)
    # Unoptimized, Jolt dominates every debug step; optimizing it keeps Debug builds usable while our own code stays
    # unoptimized and debuggable. Sanitizer flags still apply (they are not optimization flags), and Jolt's asserts
    # still follow the build type.
    if(MSVC)
        target_compile_options(Jolt PRIVATE /W0 "$<$<CONFIG:Debug>:/O2;/Ob2>")
    else()
        target_compile_options(Jolt PRIVATE -w $<$<CONFIG:Debug>:-O2>)
    endif()
endfunction()
