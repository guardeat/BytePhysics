#pragma once

// Private to bytee::physics_jolt: Jolt's process-wide registry (allocator hooks, the type factory) as a
// reference-counted lease. The first lease initializes Jolt, the last releases it. This is BytePhysics' only
// process-wide state (Jolt requires it, docs/architecture.md §10); every world holds a lease, so users never see it.

namespace bytee::physics::detail {

class JoltRegistryLease {
public:
    JoltRegistryLease();
    ~JoltRegistryLease();
    JoltRegistryLease(const JoltRegistryLease&) = delete;
    JoltRegistryLease& operator=(const JoltRegistryLease&) = delete;
};

} // namespace bytee::physics::detail
