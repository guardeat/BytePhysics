// Steps on threads of the caller's: the same simulation, whoever computes it.

#include "support/loops.hpp"
#include "support/scene.hpp"

#include <bytee/physics/world.hpp>

#include <doctest/doctest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace math = bytee::math;
namespace physics = bytee::physics;
using bytee::tests::k_step;
using bytee::tests::SerialLoops;
using bytee::tests::ThreadLoops;

namespace {

constexpr physics::WorldCapacity k_capacity{.body_pairs = 32768, .contact_constraints = 16384, .contact_events = 16384};

// Leaning towers of boxes that fall into each other, with the contacts they made on the way.
struct Towers {
    physics::World world;
    std::vector<physics::BodyId> boxes;
    std::size_t contacts = 0;

    explicit Towers(std::uint32_t threads = 4)
        : world(*physics::World::create({.capacity = k_capacity, .threads = threads})) {
        bytee::tests::add_floor(world);
        for (int i = 0; i < 1000; ++i) {
            const auto level = static_cast<float>(i % 10);
            const math::Vec3 place{static_cast<float>(i / 10 % 10) + 0.15f * level, 0.25f + 0.5f * level,
                                   static_cast<float>(i / 100)};
            boxes.push_back(*world.create_body(
                {.shape = physics::Box{.half_extents = {0.25f, 0.25f, 0.25f}}, .transform = {.translation = place}}));
        }
    }

    void fall(const physics::ParallelFor& parallel_for = {}) {
        for (int i = 0; i < 90; ++i) {
            world.step(k_step, parallel_for);
            contacts += world.contacts().size();
        }
    }
};

void check_same(const Towers& a, const Towers& b) {
    CHECK(a.contacts == b.contacts);
    std::size_t different = 0;
    for (std::size_t i = 0; i < a.boxes.size(); ++i) {
        const math::Transform left = a.world.transform(a.boxes[i]);
        const math::Transform right = b.world.transform(b.boxes[i]);
        if (left.translation != right.translation || left.rotation != right.rotation) {
            ++different;
        }
    }
    CHECK(different == 0);
}

// Remembers how many threads the last step asked for.
struct CountingLoops {
    std::size_t threads = 0;

    template <class Function_>
    void parallel_for(std::size_t count, std::size_t range_size, Function_&& function) {
        threads = count;
        SerialLoops{}.parallel_for(count, range_size, function);
    }
};

} // namespace

TEST_CASE("Bodies end up in exactly the same places with any threads") {
    Towers alone;
    alone.fall();
    REQUIRE(alone.contacts > 200);

    SUBCASE("the caller's, all at once") {
        for (const std::size_t helpers : {1uz, 3uz, 40uz}) { // 40: more than a step is split for
            ThreadLoops jobs{.helpers = helpers};
            Towers shared;
            shared.fall(jobs);
            check_same(alone, shared);
        }
    }
    SUBCASE("a loop that runs on the caller alone, as a busy job pool's does") {
        SerialLoops jobs;
        Towers shared;
        shared.fall(jobs);
        check_same(alone, shared);
    }
    SUBCASE("as many as the world may use") {
        for (const std::uint32_t threads : {2u, physics::World::k_max_threads}) {
            ThreadLoops jobs;
            Towers shared{threads};
            shared.fall(jobs);
            check_same(alone, shared);
        }
    }
}

TEST_CASE("A step takes threads only when it has work for them") {
    CountingLoops jobs;
    physics::World few = *physics::World::create();
    static_cast<void>(few.create_body({}));
    few.step(k_step, jobs);
    CHECK(jobs.threads == 0);

    Towers many;
    many.world.step(k_step, jobs);
    CHECK(jobs.threads == 4);

    Towers never{1};
    jobs.threads = 0;
    never.world.step(k_step, jobs);
    CHECK(jobs.threads == 0);
}

TEST_CASE("Every step chooses its threads") {
    ThreadLoops jobs;
    Towers alone;
    Towers mixed;
    for (int i = 0; i < 3; ++i) {
        alone.fall();
        mixed.fall(i == 1 ? physics::ParallelFor{} : physics::ParallelFor{jobs});
    }
    check_same(alone, mixed);
}

TEST_CASE("Several worlds step at the same time, each on threads of its own caller") {
    Towers alone;
    alone.fall();
    std::vector<Towers> worlds(4);
    ThreadLoops{}.parallel_for(worlds.size(), 1, [&worlds](std::size_t begin, std::size_t) {
        ThreadLoops jobs{.helpers = 2};
        worlds[begin].fall(jobs);
    });
    for (const Towers& world : worlds) {
        check_same(alone, world);
    }
}
