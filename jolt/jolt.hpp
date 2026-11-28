#pragma once

// Private to bytee::physics_jolt: Jolt Physics includes and conversions between ByteMath and Jolt types. Nothing
// outside jolt/ includes this header.

#include <bytee/math/quat.hpp>
#include <bytee/math/vec.hpp>

// Jolt.h must come before every other Jolt header (it defines the macros they use); clang-format's include sorting
// would move it, so this block keeps its order.
// clang-format off
#include <Jolt/Jolt.h>
// clang-format on

// World positions (RVec3) are passed to Jolt as single-precision vectors, which is only the same type when Jolt is
// built without double precision (docs/architecture.md §3).
#ifdef JPH_DOUBLE_PRECISION
    #error "bytee::physics_jolt does not support Jolt built with JPH_DOUBLE_PRECISION"
#endif

namespace bytee::physics::detail {

[[nodiscard]] inline JPH::Vec3 to_jolt(math::Vec3 v) noexcept {
    return {v.x, v.y, v.z};
}
[[nodiscard]] inline JPH::Quat to_jolt(math::Quat q) noexcept {
    return {q.x, q.y, q.z, q.w};
}
[[nodiscard]] inline math::Vec3 to_math(JPH::Vec3Arg v) noexcept {
    return {v.GetX(), v.GetY(), v.GetZ()};
}
[[nodiscard]] inline math::Quat to_math(JPH::QuatArg q) noexcept {
    return {q.GetX(), q.GetY(), q.GetZ(), q.GetW()};
}

} // namespace bytee::physics::detail
