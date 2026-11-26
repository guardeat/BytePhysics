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
        get_filename_component(stem "${source}" NAME_WE)
        add_test(NAME ${name}.${stem} COMMAND ${name} "--source-file=*${source}")
        # A filter that selects nothing would pass silently.
        set_tests_properties(${name}.${stem} PROPERTIES FAIL_REGULAR_EXPRESSION "test cases: +0 [|]")
    endforeach()
endfunction()

# The API on its own: errors and the assert macro.
bytee_physics_add_test_executable(bytee_physics_api_tests
    SOURCES test_config.cpp test_config_disabled.cpp test_error.cpp
    LIBRARIES bytee::physics
)

# Death tests: one program runs the case named by its argument, which must abort with the expected report. One ctest
# entry per case.
add_executable(bytee_physics_death_tests death/main.cpp death/assert_failure.cpp)
target_link_libraries(bytee_physics_death_tests PRIVATE bytee::physics)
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
