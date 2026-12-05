#pragma once

// Internal to BytePhysics and its implementations: what every world keeps whatever its engine (docs/architecture.md
// §4). An implementation's WorldImpl holds a WorldCore whose records carry the implementation's own data (`engine`);
// the front-end (front/) reads and writes everything else, so ids, ownership rules and error messages are the same
// for every implementation.

#include <bytee/physics/articulation.hpp>
#include <bytee/physics/body.hpp>
#include <bytee/physics/detail/slot_map.hpp>
#include <bytee/physics/ids.hpp>
#include <bytee/physics/layers.hpp>
#include <bytee/physics/shapes.hpp>
#include <bytee/physics/world.hpp>

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace bytee::physics::detail {

template <class Data_>
struct BodyRecord {
    MotionType motion = MotionType::Dynamic;
    Layer layer;
    Shape shape;
    math::Transform shape_offset; // identity, except for articulation parts
    Material material;
    bool sensor = false;
    std::uint64_t user_data = 0;
    std::uint32_t constraints = 0;        // constraints holding the body (it cannot be destroyed while any do)
    std::optional<PartRef> part;          // the articulation part the body is, if any
    std::optional<CharacterId> character; // the character the body is the capsule of, if any
    Data_ engine;

    // Articulation parts and character bodies belong to what made them: only it changes their motion or ends them.
    [[nodiscard]] bool is_owned() const noexcept { return part.has_value() || character.has_value(); }
};

template <class Data_>
struct ConstraintRecord {
    std::size_t kind = 0; // the joint's index in Joint
    BodyId a;
    std::optional<BodyId> b;
    Data_ engine;
};

template <class Data_>
struct ArticulationRecord {
    std::vector<BodyId> parts; // the parts' bodies, by part index
    Data_ engine;
};

template <class Data_>
struct CharacterRecord {
    Layer layer;
    BodyId body; // its kinematic capsule body, which queries and contacts see
    Data_ engine;
};

template <class Data_>
struct MeshRecord {
    std::uint32_t users = 0; // bodies using it (it cannot be destroyed while any do)
    Data_ engine;
};

template <class Data_>
struct ConvexHullRecord {
    float volume = 0.0f;     // m³, for the mass of bodies given a density
    std::uint32_t users = 0; // bodies using it (it cannot be destroyed while any do)
    Data_ engine;
};

// What an implementation keeps per body, constraint, articulation, character, mesh and convex hull.
template <class Engine_>
concept EngineData =
    std::default_initializable<typename Engine_::Body> && std::default_initializable<typename Engine_::Constraint> &&
    std::default_initializable<typename Engine_::Articulation> &&
    std::default_initializable<typename Engine_::Character> && std::default_initializable<typename Engine_::Mesh> &&
    std::default_initializable<typename Engine_::ConvexHull>;

template <EngineData Engine_>
struct WorldCore {
    using Bodies = SlotMap<BodyTag, BodyRecord<typename Engine_::Body>>;
    using Constraints = SlotMap<ConstraintTag, ConstraintRecord<typename Engine_::Constraint>>;
    using Articulations = SlotMap<ArticulationTag, ArticulationRecord<typename Engine_::Articulation>>;
    using Characters = SlotMap<CharacterTag, CharacterRecord<typename Engine_::Character>>;
    using Meshes = SlotMap<MeshTag, MeshRecord<typename Engine_::Mesh>>;
    using ConvexHulls = SlotMap<ConvexHullTag, ConvexHullRecord<typename Engine_::ConvexHull>>;

    CollisionMatrix layers;
    WorldCapacity capacity;
    Bodies bodies;
    Constraints constraints;
    Articulations articulations;
    Characters characters;
    Meshes meshes;
    ConvexHulls convex_hulls;

    explicit WorldCore(const WorldDesc& desc)
        : layers(desc.layers)
        , capacity(desc.capacity)
        , bodies(desc.capacity.bodies)
        , constraints(desc.capacity.constraints)
        , articulations(desc.capacity.articulations)
        , characters(desc.capacity.characters)
        , meshes(desc.capacity.meshes)
        , convex_hulls(desc.capacity.convex_hulls) {}

    [[nodiscard]] std::uint32_t free_bodies() const noexcept { return bodies.capacity() - bodies.size(); }
};

// Implementations reach a World's WorldImpl through this (World befriends it); nothing else can.
struct WorldAccess {
    [[nodiscard]] static WorldImpl& impl(World& world) noexcept { return *world.impl_; }
    [[nodiscard]] static const WorldImpl& impl(const World& world) noexcept { return *world.impl_; }
};

} // namespace bytee::physics::detail
