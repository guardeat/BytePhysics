#pragma once

// Strong ids for what a world owns. An id is an index and a generation: the index finds the slot, the generation
// tells a living thing from a destroyed one that used the same slot (a stale id never matches again). Generation 0
// is the explicit invalid state of a default-constructed id.
//
//   physics::BodyId ball = *world.create_body(desc);
//   if (ball.is_valid()) { ... }

#include <compare>
#include <cstdint>

namespace bytee::physics {

template <class Tag_>
class Id {
private:
    std::uint32_t index_ = 0;
    std::uint32_t generation_ = 0;

public:
    constexpr Id() noexcept = default;
    // For implementations: `generation` is never 0 for a living thing.
    constexpr Id(std::uint32_t index, std::uint32_t generation) noexcept
        : index_(index)
        , generation_(generation) {}

    [[nodiscard]] constexpr std::uint32_t index() const noexcept { return index_; }
    [[nodiscard]] constexpr std::uint32_t generation() const noexcept { return generation_; }
    [[nodiscard]] constexpr bool is_valid() const noexcept { return generation_ != 0; }

    friend constexpr bool operator==(Id, Id) noexcept = default;
    friend constexpr auto operator<=>(Id, Id) noexcept = default;
};

struct BodyTag {};
struct ConstraintTag {};
struct ArticulationTag {};
struct CharacterTag {};

using BodyId = Id<BodyTag>;
using ConstraintId = Id<ConstraintTag>;
using ArticulationId = Id<ArticulationTag>;
using CharacterId = Id<CharacterTag>;

} // namespace bytee::physics
