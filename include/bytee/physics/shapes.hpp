#pragma once

// Collision shapes: a body's geometry in its own local frame. Primitives carry their size (meters, positive and
// finite) and are centered on the body's origin; meshes and convex hulls are cooked once into world-owned resources
// (World::create_mesh, World::create_convex_hull) that any number of bodies share by id.
//
//   .shape = physics::Sphere{.radius = 0.11f}
//   .shape = physics::Box{.half_extents = {0.5f, 0.1f, 2.0f}}
//   .shape = physics::Capsule{.radius = 0.3f, .half_height = 0.6f} // 1.8 m tall
//   .shape = physics::ConvexHull{rock}                            // rock: a ConvexHullId
//   .shape = physics::Mesh{level}                                 // level: a MeshId; static bodies only

#include <bytee/math/vec.hpp>
#include <bytee/physics/ids.hpp>

#include <cstdint>
#include <span>
#include <variant>

namespace bytee::physics {

struct Sphere {
    float radius = 0.5f;
};

struct Box {
    math::Vec3 half_extents{0.5f, 0.5f, 0.5f};
};

// A cylinder along the local Y axis capped by two hemispheres: 2 × (half_height + radius) tall.
struct Capsule {
    float radius = 0.3f;
    float half_height = 0.5f; // half the length of the cylinder part
};

struct MeshTag {};
struct ConvexHullTag {};
using MeshId = Id<MeshTag>;
using ConvexHullId = Id<ConvexHullTag>;

// A triangle of a mesh: three vertex indices, counterclockwise seen from the side it faces.
struct Triangle {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    std::uint32_t c = 0;
};

// A static triangle mesh (level geometry), in the body's frame. Viewed during creation only.
struct MeshDesc {
    std::span<const math::Vec3> vertices;
    std::span<const Triangle> triangles;
};

// The convex hull of a point cloud (rocks, crates, debris), in the body's frame. Viewed during creation only.
struct ConvexHullDesc {
    std::span<const math::Vec3> points; // at least 4, not all in one plane
};

// A world's convex hull: any body, articulation part or query may use it.
struct ConvexHull {
    ConvexHullId hull;
};

// A world's triangle mesh: static bodies only, never a query shape.
struct Mesh {
    MeshId mesh;
};

using Shape = std::variant<Sphere, Box, Capsule, ConvexHull, Mesh>;

// Volumes in m³ (the mass of a body described by its density is density × volume; World::volume covers every shape).
[[nodiscard]] float volume(const Sphere& sphere) noexcept;
[[nodiscard]] float volume(const Box& box) noexcept;
[[nodiscard]] float volume(const Capsule& capsule) noexcept;

} // namespace bytee::physics
