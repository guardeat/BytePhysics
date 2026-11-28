#pragma once

// The benchmark suites, one per area (bench_*.cpp).

#include "harness.hpp"

namespace bytee::benchmarks {

void run_step(Harness& harness);          // bench_step.cpp
void run_articulations(Harness& harness); // bench_articulations.cpp
void run_queries(Harness& harness);       // bench_queries.cpp
void run_contacts(Harness& harness);      // bench_contacts.cpp

} // namespace bytee::benchmarks
