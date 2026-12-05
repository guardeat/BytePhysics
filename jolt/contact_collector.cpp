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

ContactCollector::ContactCollector(const JoltCore::Bodies& bodies, const JoltBodyIndex& index, std::uint32_t capacity)
    : bodies_(bodies)
    , index_(index)
    , begins_(capacity)
    , ends_(capacity) {}

bool ContactCollector::reported(BodyId a, BodyId b, std::optional<PartRef>& part_a,
                                std::optional<PartRef>& part_b) const noexcept {
    part_a = bodies_[a].part;
    part_b = bodies_[b].part;
    return !(part_a && part_b && part_a->articulation == part_b->articulation);
}

void ContactCollector::OnContactAdded(const JPH::Body& body1, const JPH::Body& body2,
                                      const JPH::ContactManifold& manifold,
                                      [[maybe_unused]] JPH::ContactSettings& settings) {
    const BodyId a = unpack_body(body1.GetUserData());
    const BodyId b = unpack_body(body2.GetUserData());
    std::optional<PartRef> part_a;
    std::optional<PartRef> part_b;
    if (!reported(a, b, part_a, part_b)) {
        return;
    }
    ContactEvent* event = begins_.claim();
    if (event == nullptr) {
        return;
    }
    // Velocities here are from before the solver separates the bodies: the speed at first touch.
    const JPH::RVec3 point = manifold_center(manifold);
    const JPH::Vec3 normal = manifold.mWorldSpaceNormal; // from body 1 into body 2
    const float closing = (body1.GetPointVelocity(point) - body2.GetPointVelocity(point)).Dot(normal);
    *event = {.a = a,
              .b = b,
              .point = to_math(point),
              .normal = to_math(normal),
              .closing_speed = std::max(closing, 0.0f),
              .part_a = part_a,
              .part_b = part_b};
}

// Jolt names only the bodies' ids here (a body may be gone already): the index maps living ones back.
void ContactCollector::OnContactRemoved(const JPH::SubShapeIDPair& pair) {
    const std::optional<BodyId> a = index_.find(pair.GetBody1ID());
    const std::optional<BodyId> b = index_.find(pair.GetBody2ID());
    if (!a || !b) {
        return;
    }
    std::optional<PartRef> part_a;
    std::optional<PartRef> part_b;
    if (!reported(*a, *b, part_a, part_b)) {
        return;
    }
    if (ContactEnd* end = ends_.claim()) {
        *end = {.a = *a, .b = *b, .part_a = part_a, .part_b = part_b};
    }
}

} // namespace bytee::physics::detail
