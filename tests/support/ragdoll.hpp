#pragma once

// A small humanoid articulation for tests: 11 parts standing with its feet at y = 0 (pelvis root, spine, head, two arms
// with hinge elbows, two legs with hinge knees). Each part's frame is at its joint; its capsule runs along -Y (limbs
// hang down) or +Y (spine, head) from there.

#include <bytee/math/scalar.hpp>
#include <bytee/physics/articulation.hpp>

#include <array>
#include <cstdint>

namespace bytee::tests {

namespace ragdoll {
inline constexpr std::uint32_t k_pelvis = 0;
inline constexpr std::uint32_t k_spine = 1;
inline constexpr std::uint32_t k_head = 2;
inline constexpr std::uint32_t k_left_upper_arm = 3;
inline constexpr std::uint32_t k_left_forearm = 4;
inline constexpr std::uint32_t k_right_upper_arm = 5;
inline constexpr std::uint32_t k_right_forearm = 6;
inline constexpr std::uint32_t k_left_thigh = 7;
inline constexpr std::uint32_t k_left_shin = 8;
inline constexpr std::uint32_t k_right_thigh = 9;
inline constexpr std::uint32_t k_right_shin = 10;
inline constexpr std::uint32_t k_parts = 11;
} // namespace ragdoll

// A capsule of `length` from the part's origin along `direction` (±Y).
inline physics::PartDesc limb(math::Vec3 joint, float length, float radius, float direction, float mass,
                              std::uint32_t parent, physics::PartJoint limits) {
    const float half_height = 0.5f * length - radius;
    return {.transform = {.translation = joint},
            .shape = physics::Capsule{.radius = radius, .half_height = half_height},
            .shape_offset = {.translation = {0.0f, direction * 0.5f * length, 0.0f}},
            .mass = mass,
            .parent = parent,
            .joint = limits};
}

// The humanoid with its pelvis joint at `pelvis` (feet 0.9 m below it).
inline std::array<physics::PartDesc, ragdoll::k_parts> humanoid_parts(math::Vec3 pelvis = {0.0f, 0.9f, 0.0f}) {
    namespace r = ragdoll;
    const physics::SwingTwistLimits ball{.twist_axis = math::axis::y, .swing = 0.6f, .twist = {-0.4f, 0.4f}};
    const physics::SwingTwistLimits limb_ball{.twist_axis = -math::axis::y, .swing = 1.2f, .twist = {-0.5f, 0.5f}};
    const physics::HingeLimits bend{.axis = math::axis::x, .limits = {-2.4f, 0.0f}};
    const physics::HingeLimits knee{.axis = math::axis::x, .limits = {0.0f, 2.4f}};
    const math::Vec3 p = pelvis;
    std::array<physics::PartDesc, r::k_parts> parts{};
    parts[r::k_pelvis] = {
        .transform = {.translation = p}, .shape = physics::Box{.half_extents = {0.15f, 0.08f, 0.1f}}, .mass = 10.0f};
    parts[r::k_spine] = limb(p + math::Vec3{0.0f, 0.08f, 0.0f}, 0.45f, 0.12f, 1.0f, 15.0f, r::k_pelvis, ball);
    parts[r::k_head] = limb(p + math::Vec3{0.0f, 0.55f, 0.0f}, 0.25f, 0.1f, 1.0f, 5.0f, r::k_spine, ball);
    parts[r::k_left_upper_arm] =
        limb(p + math::Vec3{-0.25f, 0.45f, 0.0f}, 0.3f, 0.05f, -1.0f, 2.0f, r::k_spine, limb_ball);
    parts[r::k_left_forearm] =
        limb(p + math::Vec3{-0.25f, 0.15f, 0.0f}, 0.28f, 0.045f, -1.0f, 1.5f, r::k_left_upper_arm, bend);
    parts[r::k_right_upper_arm] =
        limb(p + math::Vec3{0.25f, 0.45f, 0.0f}, 0.3f, 0.05f, -1.0f, 2.0f, r::k_spine, limb_ball);
    parts[r::k_right_forearm] =
        limb(p + math::Vec3{0.25f, 0.15f, 0.0f}, 0.28f, 0.045f, -1.0f, 1.5f, r::k_right_upper_arm, bend);
    parts[r::k_left_thigh] =
        limb(p + math::Vec3{-0.1f, -0.08f, 0.0f}, 0.42f, 0.07f, -1.0f, 7.0f, r::k_pelvis, limb_ball);
    parts[r::k_left_shin] = limb(p + math::Vec3{-0.1f, -0.5f, 0.0f}, 0.4f, 0.055f, -1.0f, 4.0f, r::k_left_thigh, knee);
    parts[r::k_right_thigh] =
        limb(p + math::Vec3{0.1f, -0.08f, 0.0f}, 0.42f, 0.07f, -1.0f, 7.0f, r::k_pelvis, limb_ball);
    parts[r::k_right_shin] = limb(p + math::Vec3{0.1f, -0.5f, 0.0f}, 0.4f, 0.055f, -1.0f, 4.0f, r::k_right_thigh, knee);
    return parts;
}

// Drives that hold every part in its creation pose: the root at `root`, every joint at identity, full strength.
inline std::array<physics::PartDrive, ragdoll::k_parts> hold(const math::Transform& root, float strength = 1.0f) {
    std::array<physics::PartDrive, ragdoll::k_parts> drives{};
    for (physics::PartDrive& drive : drives) {
        drive.strength = strength;
    }
    drives[ragdoll::k_pelvis].target = root;
    return drives;
}

} // namespace bytee::tests
