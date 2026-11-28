# Micro-benchmarks on Jolt, one source file per area (bytee_physics_benchmarks [--quick]); registered in ctest from
# tests/CMakeLists.txt as bytee_physics_benchmarks.quick.
add_executable(bytee_physics_benchmarks
    main.cpp
    bench_articulations.cpp
    bench_contacts.cpp
    bench_queries.cpp
    bench_step.cpp
)
target_link_libraries(bytee_physics_benchmarks PRIVATE bytee::physics_jolt)
bytee_physics_configure_target(bytee_physics_benchmarks)
