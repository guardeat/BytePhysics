// fixed_stepper.hpp: fixed steps from variable frame times.

#include <bytee/physics/fixed_stepper.hpp>

#include <doctest/doctest.h>

#include <vector>

namespace physics = bytee::physics;

TEST_CASE("Frame time becomes fixed steps; the leftover carries over") {
    physics::FixedStepper stepper{{.step = 0.01f}};
    std::vector<float> steps;
    const auto record = [&steps](float dt) { steps.push_back(dt); };
    CHECK(stepper.advance(0.025f, record) == 2);
    CHECK(stepper.alpha() == doctest::Approx(0.5f).epsilon(1e-3));
    CHECK(stepper.advance(0.006f, record) == 1); // 0.005 owed + 0.006
    CHECK(stepper.alpha() == doctest::Approx(0.1f).epsilon(1e-2));
    CHECK(stepper.advance(0.0f, record) == 0);
    REQUIRE(steps.size() == 3);
    for (const float dt : steps) {
        CHECK(dt == 0.01f);
    }
}

TEST_CASE("After a hitch the backlog beyond max_steps is dropped") {
    physics::FixedStepper stepper{{.step = 0.01f, .max_steps = 4}};
    int calls = 0;
    CHECK(stepper.advance(1.0f, [&calls](float) { ++calls; }) == 4);
    CHECK(calls == 4);
    CHECK(stepper.alpha() < 1.0f); // at most one step stays owed
    CHECK(stepper.advance(0.0f, [&calls](float) { ++calls; }) == 0);
}

TEST_CASE("reset forgets the leftover") {
    physics::FixedStepper stepper{{.step = 0.1f}};
    static_cast<void>(stepper.advance(0.05f, [](float) {}));
    CHECK(stepper.alpha() > 0.0f);
    stepper.reset();
    CHECK(stepper.alpha() == 0.0f);
}
