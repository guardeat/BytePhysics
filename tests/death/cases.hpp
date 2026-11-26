#pragma once

// Death test cases: each one commits a programmer error that must abort with an assert report (tests/CMakeLists.txt
// lists every case with the report it expects). No includes on purpose: assert_failure.cpp includes nothing but
// config.hpp (it forces asserts on).

namespace bytee::tests::death {

// The assert macro itself (assert_failure.cpp).
void assert_failure();

} // namespace bytee::tests::death
