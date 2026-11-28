#pragma once

// Private to bytee::physics_jolt: a world's collision matrix as Jolt's layer interfaces (docs/architecture.md §10).
//
// Every API layer becomes two Jolt object layers, one for static bodies and one for moving (kinematic, dynamic)
// ones, and Jolt's broad phase has two layers, static and moving. So static bodies never test against each other,
// and users only think in API layers.

#include "jolt.hpp"

#include <bytee/physics/layers.hpp>

#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <array>
#include <cstdint>

namespace bytee::physics::detail {

[[nodiscard]] constexpr JPH::ObjectLayer object_layer(Layer layer, bool moving) noexcept {
    return static_cast<JPH::ObjectLayer>(layer.index() * 2u + (moving ? 1u : 0u));
}
[[nodiscard]] constexpr Layer api_layer(JPH::ObjectLayer layer) noexcept {
    return Layer{static_cast<std::uint8_t>(layer / 2u)};
}
[[nodiscard]] constexpr bool is_moving(JPH::ObjectLayer layer) noexcept {
    return (layer & 1u) != 0;
}

namespace broad_phase {
inline constexpr JPH::BroadPhaseLayer k_static{0};
inline constexpr JPH::BroadPhaseLayer k_moving{1};
inline constexpr JPH::uint k_count = 2;
} // namespace broad_phase

class BroadPhaseLayers final : public JPH::BroadPhaseLayerInterface {
public:
    JPH::uint GetNumBroadPhaseLayers() const override { return broad_phase::k_count; }
    JPH::BroadPhaseLayer GetBroadPhaseLayer(JPH::ObjectLayer layer) const override {
        return is_moving(layer) ? broad_phase::k_moving : broad_phase::k_static;
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(JPH::BroadPhaseLayer layer) const override {
        return layer == broad_phase::k_moving ? "moving" : "static";
    }
#endif
};

class ObjectVsBroadPhaseFilter final : public JPH::ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(JPH::ObjectLayer layer, JPH::BroadPhaseLayer broad_phase) const override {
        return is_moving(layer) || broad_phase == broad_phase::k_moving;
    }
};

// The collision matrix, copied when the world is created (it never changes afterwards).
class ObjectPairFilter final : public JPH::ObjectLayerPairFilter {
private:
    std::array<std::uint32_t, CollisionMatrix::k_max_layers> collides_{}; // bit j of entry i: layers i, j collide

public:
    explicit ObjectPairFilter(const CollisionMatrix& matrix) noexcept;

    bool ShouldCollide(JPH::ObjectLayer a, JPH::ObjectLayer b) const override {
        if (!is_moving(a) && !is_moving(b)) {
            return false;
        }
        return (collides_[api_layer(a).index()] & (1u << api_layer(b).index())) != 0;
    }
};

} // namespace bytee::physics::detail
