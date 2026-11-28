#pragma once

// Collision layers: every body is on one layer, and a world's collision matrix says which layers collide. A new
// matrix has one layer, "default" (what a default-constructed Layer names); every layer added collides with every
// layer until told otherwise.
//
//   physics::CollisionMatrix layers;
//   const physics::Layer scenery = *layers.add("scenery");
//   const physics::Layer props = *layers.add("props");
//   layers.set(scenery, scenery, false); // scenery never collides with scenery (static bodies never do anyway)

#include <bytee/physics/error.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace bytee::physics {

// A layer of a collision matrix (an index into it; default: the "default" layer every matrix starts with).
class Layer {
private:
    std::uint8_t index_ = 0;

public:
    constexpr Layer() noexcept = default;
    // For CollisionMatrix and implementations.
    constexpr explicit Layer(std::uint8_t index) noexcept
        : index_(index) {}

    [[nodiscard]] constexpr std::uint8_t index() const noexcept { return index_; }
    friend constexpr bool operator==(Layer, Layer) noexcept = default;
};

class CollisionMatrix {
public:
    static constexpr std::size_t k_max_layers = 32;

private:
    struct Entry {
        std::string name;
        std::uint32_t collides = 0; // bit i: collides with layer i
    };
    std::vector<Entry> layers_;

public:
    CollisionMatrix();

    // A layer colliding with every layer. ErrorCode::InvalidArgument for an empty or duplicate name;
    // ErrorCode::CapacityExceeded beyond k_max_layers.
    [[nodiscard]] Result<Layer> add(std::string name);
    // Whether `a` and `b` collide (symmetric). Both must be layers of this matrix (asserted).
    void set(Layer a, Layer b, bool collide) noexcept;
    [[nodiscard]] bool collides(Layer a, Layer b) const noexcept;

    [[nodiscard]] std::size_t size() const noexcept { return layers_.size(); }
    [[nodiscard]] std::string_view name(Layer layer) const noexcept;
    [[nodiscard]] std::optional<Layer> find(std::string_view name) const noexcept;
    [[nodiscard]] bool contains(Layer layer) const noexcept { return layer.index() < layers_.size(); }
};

} // namespace bytee::physics
