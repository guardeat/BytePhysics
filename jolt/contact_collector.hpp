#pragma once

// Private to bytee::physics_jolt: collects contact events and ends during a step (docs/architecture.md §9). Jolt
// calls the listener from its worker threads; each event claims a slot of a buffer sized when the world is created
// with one atomic increment, so collecting never allocates or locks. Events beyond the capacity are counted and
// dropped. Contacts between two parts of one articulation are not reported. The world's records are only read during
// a step.

#include "jolt.hpp"
#include "records.hpp"

#include <bytee/physics/contact.hpp>

#include <Jolt/Physics/Collision/ContactListener.h>
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <span>
#include <vector>

namespace bytee::physics::detail {

// A fixed buffer filled from many threads: claim() hands out each slot once.
template <class Event_>
class EventBuffer {
private:
    std::vector<Event_> events_;
    std::atomic<std::uint32_t> claimed_{0}; // slots claimed since clear() (may exceed the capacity)

public:
    explicit EventBuffer(std::uint32_t capacity)
        : events_(capacity) {}

    void clear() noexcept { claimed_.store(0, std::memory_order_relaxed); }
    // A slot for one event, or none when the buffer is full (the event is counted as dropped).
    [[nodiscard]] Event_* claim() noexcept {
        const std::uint32_t slot = claimed_.fetch_add(1, std::memory_order_relaxed);
        return slot < events_.size() ? &events_[slot] : nullptr;
    }
    [[nodiscard]] std::span<const Event_> events() const noexcept {
        return std::span{events_}.first(
            std::min<std::size_t>(claimed_.load(std::memory_order_relaxed), events_.size()));
    }
    [[nodiscard]] std::uint32_t dropped() const noexcept {
        const std::uint32_t claimed = claimed_.load(std::memory_order_relaxed);
        const auto capacity = static_cast<std::uint32_t>(events_.size());
        return claimed > capacity ? claimed - capacity : 0;
    }
};

class ContactCollector final : public JPH::ContactListener {
private:
    const JoltCore::Bodies& bodies_;
    const JoltBodyIndex& index_; // Jolt bodies back to BodyIds when only a Jolt id is known (ends)
    EventBuffer<ContactEvent> begins_;
    EventBuffer<ContactEnd> ends_;

public:
    ContactCollector(const JoltCore::Bodies& bodies, const JoltBodyIndex& index, std::uint32_t capacity);

    // Forgets the previous step's events.
    void begin_step() noexcept {
        begins_.clear();
        ends_.clear();
    }
    [[nodiscard]] std::span<const ContactEvent> events() const noexcept { return begins_.events(); }
    [[nodiscard]] std::span<const ContactEnd> ends() const noexcept { return ends_.events(); }
    [[nodiscard]] std::uint32_t dropped() const noexcept { return begins_.dropped() + ends_.dropped(); }

    void OnContactAdded(const JPH::Body& body1, const JPH::Body& body2, const JPH::ContactManifold& manifold,
                        JPH::ContactSettings& settings) override;
    void OnContactRemoved(const JPH::SubShapeIDPair& pair) override;

private:
    // The two bodies' part refs, or none when they are parts of one articulation (never reported).
    [[nodiscard]] bool reported(BodyId a, BodyId b, std::optional<PartRef>& part_a,
                                std::optional<PartRef>& part_b) const noexcept;
};

} // namespace bytee::physics::detail
