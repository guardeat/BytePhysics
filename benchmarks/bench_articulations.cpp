// Articulations: a crowd of driven humanoids — the API cost of drive + read, and a whole frame with the step.

#include "../tests/support/ragdoll.hpp"
#include "scene.hpp"
#include "suites.hpp"

#include <array>

namespace bytee::benchmarks {

void run_articulations(Harness& harness) {
    namespace ragdoll = tests::ragdoll;
    const std::size_t count = harness.size(100, 10);
    physics::World world = *physics::World::create({.capacity = capacity_for(count * ragdoll::k_parts)});
    add_floor(world);
    std::vector<physics::ArticulationId> crowd;
    std::vector<std::array<physics::PartDrive, ragdoll::k_parts>> drives;
    for (std::size_t i = 0; i < count; ++i) {
        const auto parts =
            tests::humanoid_parts({2.0f * static_cast<float>(i % 10), 0.95f, 2.0f * static_cast<float>(i / 10)});
        crowd.push_back(*world.create_articulation({.parts = parts}));
        drives.push_back(tests::hold(parts[0].transform));
    }
    std::array<math::Transform, ragdoll::k_parts> transforms{};
    const auto drive_and_read = [&] {
        float checksum = 0.0f;
        for (std::size_t i = 0; i < crowd.size(); ++i) {
            world.drive(crowd[i], drives[i]);
            world.read(crowd[i], transforms);
            checksum += transforms[ragdoll::k_head].translation.y;
        }
        return checksum;
    };
    world.step(k_step);
    harness.measure("articulation drive + read", count, "articulation", drive_and_read);
    constexpr std::size_t k_frames = 10;
    harness.measure("articulation frame (drive, step, read)", count * k_frames, "articulation", [&] {
        float checksum = 0.0f;
        for (std::size_t frame = 0; frame < k_frames; ++frame) {
            checksum += drive_and_read();
            world.step(k_step);
        }
        return checksum;
    });
}

} // namespace bytee::benchmarks
