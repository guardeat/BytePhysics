#include "contact_collector.hpp"

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <algorithm>

namespace bytee::physics::detail {

namespace {

// The middle of the contact manifold: the average of its points on both surfaces.
JPH::RVec3 manifold_center(const JPH::ContactManifold& manifold) noexcept {
    JPH::Vec3 sum = JPH::Vec3::sZero();
    for (JPH::uint i = 0; i < manifold.mRelativeContactPointsOn1.size(); ++i) {
        sum += manifold.mRelativeContactPointsOn1[i];
    }
    for (JPH::uint i = 0; i < manifold.mRelativeContactPointsOn2.size(); ++i) {
        sum += manifold.mRelativeContactPointsOn2[i];
    }
    const auto points = manifold.mRelativeContactPointsOn1.size() + manifold.mRelativeContactPointsOn2.size();
    return manifold.mBaseOffset + (points == 0 ? sum : sum / static_cast<float>(points));
}

} // namespace

ContactCollector::ContactCollector(const SlotMap<BodyTag, JoltBody>& bodies, std::uint32_t capacity)
    : bodies_(bodies)
    , events_(capacity) {}

std::span<const ContactEvent> ContactCollector::events() const noexcept {
    const std::uint32_t claimed = claimed_.load(std::memory_order_relaxed);
    return std::span{events_}.first(std::min<std::size_t>(claimed, events_.size()));
}

std::uint32_t ContactCollector::dropped() const noexcept {
    const std::uint32_t claimed = claimed_.load(std::memory_order_relaxed);
    return claimed > events_.size() ? claimed - static_cast<std::uint32_t>(events_.size()) : 0;
}

void ContactCollector::OnContactAdded(const JPH::Body& body1, const JPH::Body& body2,
                                      const JPH::ContactManifold& manifold,
                                      [[maybe_unused]] JPH::ContactSettings& settings) {
    const BodyId a = unpack_body(body1.GetUserData());
    const BodyId b = unpack_body(body2.GetUserData());
    const std::optional<PartRef> part_a = bodies_[a].part;
    const std::optional<PartRef> part_b = bodies_[b].part;
    if (part_a && part_b && part_a->articulation == part_b->articulation) {
        return;
    }
    const std::uint32_t slot = claimed_.fetch_add(1, std::memory_order_relaxed);
    if (slot >= events_.size()) {
        return;
    }
    // Velocities here are from before the solver separates the bodies: the speed at first touch.
    const JPH::RVec3 point = manifold_center(manifold);
    const JPH::Vec3 normal = manifold.mWorldSpaceNormal; // from body 1 into body 2
    const float closing = (body1.GetPointVelocity(point) - body2.GetPointVelocity(point)).Dot(normal);
    events_[slot] = {.a = a,
                     .b = b,
                     .point = to_math(point),
                     .normal = to_math(normal),
                     .closing_speed = std::max(closing, 0.0f),
                     .part_a = part_a,
                     .part_b = part_b};
}

} // namespace bytee::physics::detail
