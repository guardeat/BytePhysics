// detail/slot_map.hpp: the table behind strong ids.

#include <bytee/physics/detail/slot_map.hpp>

#include <doctest/doctest.h>

namespace physics = bytee::physics;

namespace {

using Map = physics::detail::SlotMap<physics::BodyTag, int>;

} // namespace

TEST_CASE("Inserted values are found by their ids until erased") {
    Map map{4};
    const physics::BodyId a = *map.insert(10);
    const physics::BodyId b = *map.insert(20);
    CHECK(map.size() == 2);
    CHECK(map[a] == 10);
    CHECK(map[b] == 20);
    map[a] = 11;
    CHECK(map[a] == 11);

    map.erase(a);
    CHECK_FALSE(map.contains(a));
    CHECK(map.contains(b));
    CHECK(map.size() == 1);
}

TEST_CASE("A reused slot gets a new generation: old ids never match again") {
    Map map{1};
    const physics::BodyId first = *map.insert(1);
    map.erase(first);
    const physics::BodyId second = *map.insert(2);
    CHECK(second.index() == first.index());
    CHECK(second.generation() != first.generation());
    CHECK_FALSE(map.contains(first));
    CHECK(map.key_at(second.index()) == second);
}

TEST_CASE("A full map refuses more values") {
    Map map{2};
    REQUIRE(map.insert(1).has_value());
    REQUIRE(map.insert(2).has_value());
    CHECK_FALSE(map.insert(3).has_value());
    CHECK_FALSE(map.contains(physics::BodyId{}));
    CHECK_FALSE(map.contains(physics::BodyId{7, 1}));
    CHECK_FALSE(map.key_at(7).has_value());
}

TEST_CASE("for_each visits living values") {
    Map map{4};
    const physics::BodyId a = *map.insert(1);
    static_cast<void>(map.insert(2));
    static_cast<void>(map.insert(4));
    map.erase(a);
    int sum = 0;
    map.for_each([&sum](int& value) { sum += value; });
    CHECK(sum == 6);
}
