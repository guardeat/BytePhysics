#pragma once

// Shape resource data for tests: a unit cube's corners (a convex hull), and a flat square of two triangles (a mesh).

#include <bytee/physics/shapes.hpp>

#include <array>

namespace bytee::tests {

// The corners of a cube with half extent `h`, centered on the origin.
inline std::array<math::Vec3, 8> cube_points(float h = 0.5f) {
    return {math::Vec3{-h, -h, -h}, {h, -h, -h}, {-h, h, -h}, {h, h, -h},
            math::Vec3{-h, -h, h},  {h, -h, h},  {-h, h, h},  {h, h, h}};
}

// A horizontal square of side 2 × `half`, at y = 0, facing up.
struct FlatSquare {
    std::array<math::Vec3, 4> vertices;
    std::array<physics::Triangle, 2> triangles{physics::Triangle{0, 2, 1}, physics::Triangle{0, 3, 2}};

    explicit FlatSquare(float half)
        : vertices{math::Vec3{-half, 0.0f, -half}, {half, 0.0f, -half}, {half, 0.0f, half}, {-half, 0.0f, half}} {}

    [[nodiscard]] physics::MeshDesc desc() const { return {.vertices = vertices, .triangles = triangles}; }
};

} // namespace bytee::tests
