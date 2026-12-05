#pragma once

// Queries: questions about the world that do not change it (docs/architecture.md §9). Hits are in world space.
//
//   if (const std::optional<physics::Hit> hit =
//           world.raycast(foot + math::Vec3{0.0f, 0.5f, 0.0f}, -math::axis::y, 1.5f, {.layers = {scenery}})) {
//       ground_height = hit->point.y;
//   }

#include <bytee/math/vec.hpp>
#include <bytee/physics/ids.hpp>
#include <bytee/physics/layers.hpp>

#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>

namespace bytee::physics {

// A set of layers (default: every layer).
class LayerMask {
private:
    std::uint32_t bits_ = ~0u;

public:
    constexpr LayerMask() noexcept = default;
    constexpr LayerMask(std::initializer_list<Layer> layers) noexcept
        : bits_(0) {
        for (const Layer layer : layers) {
            bits_ |= 1u << layer.index();
        }
    }

    [[nodiscard]] static constexpr LayerMask none() noexcept { return LayerMask{std::initializer_list<Layer>{}}; }
    [[nodiscard]] constexpr bool contains(Layer layer) const noexcept { return (bits_ & (1u << layer.index())) != 0; }
    constexpr LayerMask& add(Layer layer) noexcept {
        bits_ |= 1u << layer.index();
        return *this;
    }
    constexpr LayerMask& remove(Layer layer) noexcept {
        bits_ &= ~(1u << layer.index());
        return *this;
    }
    friend constexpr bool operator==(LayerMask, LayerMask) noexcept = default;
};

// What a query may hit.
struct QueryFilter {
    LayerMask layers;               // bodies on these layers only
    std::span<const BodyId> ignore; // never these bodies (a thrower's own body); viewed during the query only
    std::optional<ArticulationId> ignore_articulation; // never this articulation's parts (a character's own body)
    bool sensors = false;                              // whether sensor bodies (trigger volumes) can be hit
};

// Where a ray or a swept shape first touches a body.
struct Hit {
    BodyId body;
    math::Vec3 point;      // the touching point on the body's surface
    math::Vec3 normal;     // the body's surface normal there (unit, pointing out of the body)
    float distance = 0.0f; // along the query's direction, from its origin (0: a shape cast that starts touching)
};

} // namespace bytee::physics
