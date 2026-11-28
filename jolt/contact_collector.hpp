#pragma once

// Private to bytee::physics_jolt: collects contact events during a step (docs/architecture.md §9). Jolt calls the
// listener from its worker threads; each event claims a slot of a buffer sized when the world is created with one
// atomic increment, so collecting never allocates or locks. Events beyond the capacity are counted and dropped.
// Contacts between two parts of one articulation are not reported. The world's bodies are only read during a step.

#include "jolt.hpp"
#include "records.hpp"

#include <bytee/physics/contact.hpp>
#include <bytee/physics/detail/slot_map.hpp>

#include <Jolt/Physics/Collision/ContactListener.h>
#include <atomic>
#include <cstdint>
#include <span>
#include <vector>

namespace bytee::physics::detail {

class ContactCollector final : public JPH::ContactListener {
private:
    const SlotMap<BodyTag, JoltBody>& bodies_;
    std::vector<ContactEvent> events_;
    std::atomic<std::uint32_t> claimed_{0}; // slots claimed during the current step (may exceed the capacity)

public:
    ContactCollector(const SlotMap<BodyTag, JoltBody>& bodies, std::uint32_t capacity);

    // Forgets the previous step's events.
    void begin_step() noexcept { claimed_.store(0, std::memory_order_relaxed); }
    [[nodiscard]] std::span<const ContactEvent> events() const noexcept;
    [[nodiscard]] std::uint32_t dropped() const noexcept;

    void OnContactAdded(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
                        JPH::ContactSettings& settings) override;
};

} // namespace bytee::physics::detail
