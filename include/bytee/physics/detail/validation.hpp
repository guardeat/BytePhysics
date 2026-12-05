#pragma once

// Internal to BytePhysics and its implementations: every rule a description or call must follow, checked once here
// and used by every implementation (so what is accepted never depends on the engine).

#include <bytee/math/transform.hpp>
#include <bytee/physics/articulation.hpp>
#include <bytee/physics/body.hpp>
#include <bytee/physics/character.hpp>
#include <bytee/physics/config.hpp>
#include <bytee/physics/constraint.hpp>
#include <bytee/physics/error.hpp>
#include <bytee/physics/shapes.hpp>
#include <bytee/physics/world.hpp>

#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <variant>

namespace bytee::physics::detail {

[[nodiscard]] Result<void> validate(const WorldDesc& desc);
[[nodiscard]] Result<void> validate(const Shape& shape);
[[nodiscard]] Result<void> validate(const Material& material);
// Every rule of a body description; `layers` is the world's matrix.
[[nodiscard]] Result<void> validate(const BodyDesc& desc, const CollisionMatrix& layers);
[[nodiscard]] Result<void> validate(const MeshDesc& desc);
[[nodiscard]] Result<void> validate(const ConvexHullDesc& desc);
[[nodiscard]] Result<void> validate(const Motor& motor);
[[nodiscard]] Result<void> validate(const Joint& joint);
// Every rule of a constraint description, given its bodies' motion types (b: none for the world).
[[nodiscard]] Result<void> validate(const ConstraintDesc& desc, MotionType a, std::optional<MotionType> b);

// Every rule of an articulation description; `layers` is the world's matrix.
[[nodiscard]] Result<void> validate(const ArticulationDesc& desc, const CollisionMatrix& layers);

// Every rule of a character description; `layers` is the world's matrix.
[[nodiscard]] Result<void> validate(const CharacterDesc& desc, const CollisionMatrix& layers);

// A span passed for an articulation holds one entry per part.
inline void assert_part_span([[maybe_unused]] std::size_t size, [[maybe_unused]] std::size_t parts,
                             [[maybe_unused]] std::string_view function) noexcept {
    BYTEE_PHYSICS_ASSERT(size == parts, "{}: {} entries for {} parts", function, size, parts);
}

// Every rule of one frame's drive (the sizes checked already).
[[nodiscard]] bool is_valid_drive(std::span<const PartDrive> parts) noexcept;

// The index of `Alternative_` among a variant's types (the variant's size when it is not one of them).
template <class Alternative_, class... Types_>
consteval std::size_t index_of(const std::variant<Types_...>*) noexcept {
    std::size_t index = 0;
    const bool found = (... || (std::is_same_v<Alternative_, Types_> || (++index, false)));
    return found ? index : sizeof...(Types_);
}

// The index of a joint type in Joint (implementations remember which kind each constraint is).
template <class Joint_>
inline constexpr std::size_t joint_index = index_of<Joint_>(static_cast<const Joint*>(nullptr));

// Asserts that a constraint of kind `kind` is one of Joints_ (`function` names the call for the report).
template <class... Joints_>
    requires(... && (joint_index<Joints_> < std::variant_size_v<Joint>))
void assert_joint([[maybe_unused]] std::size_t kind, [[maybe_unused]] std::string_view function) noexcept {
    BYTEE_PHYSICS_ASSERT(((kind == joint_index<Joints_>) || ...), "{}: the constraint is not a joint of that kind",
                         function);
}

inline void assert_material([[maybe_unused]] const Material& material) noexcept {
    BYTEE_PHYSICS_ASSERT(validate(material).has_value(), "material: {}", validate(material).error().message);
}

inline void assert_motor([[maybe_unused]] const Motor& motor) noexcept {
    BYTEE_PHYSICS_ASSERT(validate(motor).has_value(), "motor: {}", validate(motor).error().message);
}

[[nodiscard]] inline bool is_finite(math::Vec3 v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

[[nodiscard]] inline bool is_unit(math::Quat q) noexcept {
    return std::abs(math::length_squared(q) - 1.0f) < 1e-3f;
}

// Finite, with a unit rotation and unit scale (bodies do not scale).
[[nodiscard]] inline bool is_valid_transform(const math::Transform& t) noexcept {
    return is_finite(t.translation) && std::isfinite(t.rotation.w) && is_finite(t.rotation.xyz()) &&
           is_unit(t.rotation) && t.scale == math::Vec3{1.0f, 1.0f, 1.0f};
}

inline void assert_transform(const math::Transform& transform) noexcept {
    BYTEE_PHYSICS_ASSERT(is_valid_transform(transform),
                         "transform ({}, {}, {}) is not finite with a unit rotation and unit scale",
                         transform.translation.x, transform.translation.y, transform.translation.z);
}

inline void assert_query(math::Vec3 origin, math::Vec3 direction, float max_distance) noexcept {
    BYTEE_PHYSICS_ASSERT(is_finite(origin) && std::abs(math::length_squared(direction) - 1.0f) < 1e-3f &&
                             max_distance > 0.0f && std::isfinite(max_distance),
                         "query from ({}, {}, {}): the direction must be unit length and the distance {} positive",
                         origin.x, origin.y, origin.z, max_distance);
}

inline void assert_query_shape(const Shape& shape) noexcept {
    BYTEE_PHYSICS_ASSERT(validate(shape).has_value(), "query shape: {}", validate(shape).error().message);
    BYTEE_PHYSICS_ASSERT(!std::holds_alternative<Mesh>(shape), "query shape: a mesh cannot be swept or overlapped");
}

inline void assert_step(float seconds) noexcept {
    BYTEE_PHYSICS_ASSERT(seconds > 0.0f && std::isfinite(seconds), "step of {} s: must be positive", seconds);
}

inline void assert_gravity(math::Vec3 gravity) noexcept {
    BYTEE_PHYSICS_ASSERT(is_finite(gravity), "gravity ({}, {}, {}) is not finite", gravity.x, gravity.y, gravity.z);
}

} // namespace bytee::physics::detail
