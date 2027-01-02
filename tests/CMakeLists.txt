bytee_physics_fetch_doctest()

# One test executable per implementation, each linking only what it tests; one ctest entry per test file (doctest's
# source file filter), so ctest reports and runs them separately.
function(bytee_physics_add_test_executable name)
    cmake_parse_arguments(PARSE_ARGV 1 arg "" "" "SOURCES;LIBRARIES")
    add_executable(${name} main.cpp ${arg_SOURCES})
    target_include_directories(${name} PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(${name} PRIVATE bytee_physics_doctest ${arg_LIBRARIES})
    bytee_physics_configure_target(${name})
    foreach(source IN LISTS arg_SOURCES)
        # contract/test_world.cpp -> <name>.contract.test_world
        string(REGEX REPLACE "\\.cpp$" "" stem "${source}")
        string(REPLACE "/" "." stem "${stem}")
        string(REPLACE "/" "?" pattern "${source}") # any character: compilers write the directories with / or \\
        add_test(NAME ${name}.${stem} COMMAND ${name} "--source-file=*${pattern}")
        # A filter that selects nothing would pass silently.
        set_tests_properties(${name}.${stem} PROPERTIES FAIL_REGULAR_EXPRESSION "test cases: +0 [|]")
        if(BYTEE_PHYSICS_SANITIZE STREQUAL "thread")
            set_tests_properties(${name}.${stem} PROPERTIES
                ENVIRONMENT "TSAN_OPTIONS=suppressions=${CMAKE_CURRENT_SOURCE_DIR}/tsan_suppressions.txt")
        endif()
    endforeach()
endfunction()

# The API on its own: errors, the assert macro, ids, layers, shapes, SlotMap, FixedStepper, ParallelFor.
bytee_physics_add_test_executable(bytee_physics_api_tests
    SOURCES test_config.cpp test_config_disabled.cpp test_error.cpp test_fixed_stepper.cpp test_ids.cpp test_layers.cpp
            test_parallel_for.cpp test_shapes.cpp test_slot_map.cpp
    LIBRARIES bytee::physics
)

# Contract tests: behaviour every implementation must have, compiled once per implementation.
set(bytee_physics_contract_tests
    contract/test_world.cpp
    contract/test_articulations.cpp
    contract/test_bodies.cpp
    contract/test_characters.cpp
    contract/test_constraints.cpp
    contract/test_fixed_stepper.cpp
    contract/test_introspection.cpp
    contract/test_resources.cpp
    contract/test_queries.cpp
)

if(BYTEE_PHYSICS_BUILD_JOLT)
    bytee_physics_add_test_executable(bytee_physics_jolt_tests
        SOURCES ${bytee_physics_contract_tests}
                jolt/test_articulations_simulated.cpp
                jolt/test_bodies_simulated.cpp
                jolt/test_characters_simulated.cpp
                jolt/test_constraints_simulated.cpp
                jolt/test_contacts.cpp
                jolt/test_queries.cpp
                jolt/test_resources_simulated.cpp
                jolt/test_runtime_changes.cpp
                jolt/test_sensors_and_ends.cpp
                jolt/test_shared_threads.cpp
        LIBRARIES bytee::physics_jolt
    )
endif()

# Zero-allocation tests replace the global operator new (allocation/counting_allocator.cpp) and count Jolt's
# allocation hooks (allocation/jolt_hooks.cpp, which includes it): added outside the per-file ctest entries, so the
# replacement never affects the other tests.
if(BYTEE_PHYSICS_BUILD_JOLT)
    bytee_physics_add_test_executable(bytee_physics_jolt_allocation_tests
        SOURCES allocation/test_jolt_allocations.cpp
        LIBRARIES bytee::physics_jolt
    )
    target_sources(bytee_physics_jolt_allocation_tests PRIVATE allocation/counting_allocator.cpp
                                                               allocation/jolt_hooks.cpp)
    # Compiled like Jolt; the implementation already links it (named twice, the linker warns).
    target_include_directories(bytee_physics_jolt_allocation_tests SYSTEM PRIVATE
        $<TARGET_PROPERTY:Jolt,INTERFACE_INCLUDE_DIRECTORIES>)
    target_compile_definitions(bytee_physics_jolt_allocation_tests PRIVATE
        $<TARGET_PROPERTY:Jolt,INTERFACE_COMPILE_DEFINITIONS>)
    target_compile_options(bytee_physics_jolt_allocation_tests PRIVATE
        $<TARGET_PROPERTY:Jolt,INTERFACE_COMPILE_OPTIONS>)
endif()

bytee_physics_add_test_executable(bytee_physics_scripted_allocation_tests
    SOURCES allocation/test_scripted_allocations.cpp
    LIBRARIES bytee::physics_scripted
)
target_sources(bytee_physics_scripted_allocation_tests PRIVATE allocation/counting_allocator.cpp)

bytee_physics_add_test_executable(bytee_physics_scripted_tests
    SOURCES ${bytee_physics_contract_tests}
            scripted/test_script.cpp
    LIBRARIES bytee::physics_scripted
)

# Death tests: one program runs the case named by its argument, which must abort with the expected report. One ctest
# entry per case.
# Asserts compile out without BYTEE_PHYSICS_ENABLE_ASSERTS, so the API's cases only exist in builds that have them;
# assert_failure forces them on in its own file and runs everywhere.
add_executable(bytee_physics_death_tests death/main.cpp death/assert_failure.cpp death/world_misuse.cpp)
target_link_libraries(bytee_physics_death_tests PRIVATE bytee::physics_scripted)
bytee_physics_configure_target(bytee_physics_death_tests)

function(bytee_physics_add_death_case name expected)
    add_test(NAME bytee_physics_death_tests.${name}
        COMMAND "${CMAKE_COMMAND}" "-DEXECUTABLE=$<TARGET_FILE:bytee_physics_death_tests>" "-DCASE=${name}"
                "-DEXPECTED=${expected}" -P "${CMAKE_CURRENT_SOURCE_DIR}/death/expect_abort.cmake"
    )
endfunction()

# The assert macro itself (asserts forced on in its source file, so it runs in every preset).
bytee_physics_add_death_case(assert_failure
    "tests[/\\\\]death[/\\\\]assert_failure.cpp:18: in '[^']*assert_failure[^']*'.*condition: joint < count.*message:   joint 7 out of range [[]0, 4[)]")

# The API's asserts (on in Debug presets, or with BYTEE_PHYSICS_ASSERTS=ON).
if(BYTEE_PHYSICS_ASSERTS STREQUAL "ON" OR (BYTEE_PHYSICS_ASSERTS STREQUAL "AUTO" AND CMAKE_BUILD_TYPE MATCHES "^(Debug|)$"))
    bytee_physics_add_death_case(step_not_positive "condition: seconds > 0.0f.*message:   step of 0 s: must be positive")
    bytee_physics_add_death_case(gravity_not_finite "message:   gravity [(]0, inf, 0[)] is not finite")
    bytee_physics_add_death_case(layer_not_in_matrix "message:   layers 0 and 5: the matrix has 1 layers")
    bytee_physics_add_death_case(stale_body_id "message:   id [(]index 0, generation 1[)] is stale or not from this world")
    bytee_physics_add_death_case(impulse_on_static_body "message:   add_impulse: the body is not dynamic")
    bytee_physics_add_death_case(destroy_held_body "message:   destroy_body: 1 constraints still hold the body")
    bytee_physics_add_death_case(wrong_joint_kind
        "message:   set_motor_target[(]float[)]: the constraint is not a joint of that kind")
    bytee_physics_add_death_case(drive_span_size "message:   drive: 2 entries for 1 parts")
    bytee_physics_add_death_case(destroy_part_body
        "message:   destroy_body: the body is an articulation part or a character's")
    bytee_physics_add_death_case(stale_character_id
        "message:   id [(]index 0, generation 1[)] is stale or not from this world")
    bytee_physics_add_death_case(static_to_dynamic
        "message:   set_motion_type: only between kinematic and dynamic, never for parts or character bodies")
    bytee_physics_add_death_case(destroy_character_body
        "message:   destroy_body: the body is an articulation part or a character's")
    bytee_physics_add_death_case(destroy_used_hull
        "message:   destroy_convex_hull: 1 bodies still use the convex hull")
endif()

# The benchmarks run as a test in quick mode (small workloads, one run): judged by exit code only.
if(TARGET bytee_physics_benchmarks)
    add_test(NAME bytee_physics_benchmarks.quick COMMAND bytee_physics_benchmarks --quick)
    set_tests_properties(bytee_physics_benchmarks.quick PROPERTIES LABELS benchmark)
endif()
