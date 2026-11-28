#pragma once

// World: everything simulated together, stepped by its user. Declared here once and defined by the implementation
// library the program links (bytee::physics_jolt, bytee::physics_fake; docs/architecture.md §4).
//
//   physics::CollisionMatrix layers;
//   const physics::Layer props = *layers.add("props");
//   physics::Result<physics::World> world = physics::World::create({.layers = layers});
//   world->step(1.0f / 60.0f);
//
// A world is used by one thread at a time; its step may use worker threads internally (WorldDesc::threads).

#include <bytee/math/vec.hpp>
#include <bytee/physics/error.hpp>
#include <bytee/physics/layers.hpp>

#include <cstdint>
#include <memory>

namespace bytee::physics {

// Fixed when the world is created: nothing grows while it runs.
struct WorldCapacity {
    std::uint32_t bodies = 4096;
    std::uint32_t body_pairs = 16384;         // pairs of bodies whose bounds overlap, per step
    std::uint32_t contact_constraints = 8192; // touching pairs the solver handles, per step
};

struct WorldDesc {
    math::Vec3 gravity{0.0f, -9.81f, 0.0f}; // m/s²
    CollisionMatrix layers;
    WorldCapacity capacity;
    std::uint32_t threads = 0; // worker threads for a step; 0: the caller's thread only
};

namespace detail {
struct WorldImpl; // defined by the implementation library
} // namespace detail

class World {
public:
    static constexpr std::uint32_t k_max_threads = 64;

private:
    std::unique_ptr<detail::WorldImpl> impl_;

public:
    // ErrorCode::InvalidArgument for a description no world can have (a zero capacity, too many threads, a
    // non-finite gravity).
    [[nodiscard]] static Result<World> create(const WorldDesc& desc = {});

    World(World&& other) noexcept;
    World& operator=(World&& other) noexcept;
    World(const World&) = delete;
    World& operator=(const World&) = delete;
    ~World();

    // Advances the simulation by `seconds` (> 0, asserted).
    void step(float seconds);

    [[nodiscard]] math::Vec3 gravity() const noexcept;
    void set_gravity(math::Vec3 gravity) noexcept;
    [[nodiscard]] const CollisionMatrix& layers() const noexcept;

    // For implementations (WorldImpl is incomplete everywhere else).
    [[nodiscard]] detail::WorldImpl& impl() noexcept { return *impl_; }
    [[nodiscard]] const detail::WorldImpl& impl() const noexcept { return *impl_; }

private:
    explicit World(std::unique_ptr<detail::WorldImpl> impl) noexcept;
};

} // namespace bytee::physics
