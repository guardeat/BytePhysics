#pragma once

// Private to the front-end: bodies using shape resources. A body description naming a mesh or convex hull must name
// a living one (asserted); while a body uses it, it cannot be destroyed.

#include <bytee/physics/shapes.hpp>

#include <variant>

namespace bytee::physics::detail {

template <class Core_>
void assert_resources_alive([[maybe_unused]] const Core_& core, const Shape& shape) noexcept {
    if (const auto* hull = std::get_if<ConvexHull>(&shape)) {
        core.convex_hulls.assert_contains(hull->hull);
    } else if (const auto* mesh = std::get_if<Mesh>(&shape)) {
        core.meshes.assert_contains(mesh->mesh);
    }
}

// Adds `delta` (+1 or -1) to the users of the resource `shape` names, if any.
template <class Core_>
void count_user(Core_& core, const Shape& shape, int delta) noexcept {
    if (const auto* hull = std::get_if<ConvexHull>(&shape)) {
        core.convex_hulls[hull->hull].users += static_cast<std::uint32_t>(delta);
    } else if (const auto* mesh = std::get_if<Mesh>(&shape)) {
        core.meshes[mesh->mesh].users += static_cast<std::uint32_t>(delta);
    }
}

} // namespace bytee::physics::detail
