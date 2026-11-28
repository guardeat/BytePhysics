// BytePhysics micro-benchmarks on Jolt: stepping, articulation drive + read, queries, contact collection.
//   bytee_physics_benchmarks [--quick]   (--quick: smaller workloads and one run, for automated runs: ctest)
// Build with the release preset for meaningful numbers. Each benchmark runs 5 times; the best run is printed.

#include "suites.hpp"

#include <cstdio>
#include <string_view>

namespace benchmarks = bytee::benchmarks;

int main(int argc, char** argv) {
    const bool quick = argc > 1 && std::string_view{argv[1]} == "--quick";
    if (argc > 2 || (argc == 2 && !quick)) {
        std::fprintf(stderr, "usage: bytee_physics_benchmarks [--quick]\n");
        return 2;
    }
    benchmarks::Harness harness{quick};
    std::printf("BytePhysics benchmarks (Jolt)\n");
    benchmarks::run_step(harness);
    benchmarks::run_articulations(harness);
    benchmarks::run_queries(harness);
    benchmarks::run_contacts(harness);
    return 0;
}
