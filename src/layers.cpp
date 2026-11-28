#include <bytee/physics/config.hpp>
#include <bytee/physics/layers.hpp>

#include <algorithm>
#include <utility>

namespace bytee::physics {

CollisionMatrix::CollisionMatrix() {
    layers_.push_back({.name = "default", .collides = 1u});
}

Result<Layer> CollisionMatrix::add(std::string name) {
    if (name.empty()) {
        return make_error(ErrorCode::InvalidArgument, "a layer needs a name");
    }
    if (find(name)) {
        return make_error(ErrorCode::InvalidArgument, "layer '{}' exists already", name);
    }
    if (layers_.size() == k_max_layers) {
        return make_error(ErrorCode::CapacityExceeded, "layer '{}': a world has at most {} layers", name, k_max_layers);
    }
    const auto index = static_cast<std::uint8_t>(layers_.size());
    const std::uint32_t bit = 1u << index;
    for (Entry& entry : layers_) {
        entry.collides |= bit;
    }
    // Collides with every existing layer and with itself.
    layers_.push_back({.name = std::move(name), .collides = (bit << 1u) - 1u});
    return Layer{index};
}

void CollisionMatrix::set(Layer a, Layer b, bool collide) noexcept {
    BYTEE_PHYSICS_ASSERT(contains(a) && contains(b), "layers {} and {}: the matrix has {} layers", a.index(), b.index(),
                         layers_.size());
    const std::uint32_t bit_a = 1u << a.index();
    const std::uint32_t bit_b = 1u << b.index();
    if (collide) {
        layers_[a.index()].collides |= bit_b;
        layers_[b.index()].collides |= bit_a;
    } else {
        layers_[a.index()].collides &= ~bit_b;
        layers_[b.index()].collides &= ~bit_a;
    }
}

bool CollisionMatrix::collides(Layer a, Layer b) const noexcept {
    BYTEE_PHYSICS_ASSERT(contains(a) && contains(b), "layers {} and {}: the matrix has {} layers", a.index(), b.index(),
                         layers_.size());
    return (layers_[a.index()].collides & (1u << b.index())) != 0;
}

std::string_view CollisionMatrix::name(Layer layer) const noexcept {
    BYTEE_PHYSICS_ASSERT(contains(layer), "layer {}: the matrix has {} layers", layer.index(), layers_.size());
    return layers_[layer.index()].name;
}

std::optional<Layer> CollisionMatrix::find(std::string_view name) const noexcept {
    const auto found = std::ranges::find(layers_, name, &Entry::name);
    if (found == layers_.end()) {
        return std::nullopt;
    }
    return Layer{static_cast<std::uint8_t>(found - layers_.begin())};
}

} // namespace bytee::physics
