#pragma once

// Death test cases: each one commits a programmer error that must abort with an assert report (tests/CMakeLists.txt
// lists every case with the report it expects). No includes on purpose: assert_failure.cpp includes nothing but
// config.hpp (it forces asserts on).

namespace bytee::tests::death {

// The assert macro itself (assert_failure.cpp).
void assert_failure();

// World and layers misuse (world_misuse.cpp).
void step_not_positive();
void gravity_not_finite();
void layer_not_in_matrix();
void stale_body_id();
void impulse_on_static_body();
void destroy_held_body();
void wrong_joint_kind();
void drive_span_size();
void destroy_part_body();
void stale_character_id();
void static_to_dynamic();
void destroy_character_body();
void destroy_used_hull();

} // namespace bytee::tests::death
