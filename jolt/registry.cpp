#include "registry.hpp"

#include "jolt.hpp"

#include <Jolt/Core/Factory.h>
#include <Jolt/RegisterTypes.h>
#include <cstdarg>
#include <cstdio>
#include <mutex>

namespace bytee::physics::detail {

namespace {

// Jolt reports problems through this hook; any message is a bug to see, so it goes to stderr (the zero-noise checks
// then catch it). Declared printf-like, so the compiler checks the forwarding.
#if defined(__GNUC__) || defined(__clang__)
__attribute__((format(printf, 1, 2)))
#endif
void trace(const char* format, ...) {
    std::va_list arguments;
    va_start(arguments, format);
    std::fputs("[bytee::physics] jolt: ", stderr);
    std::vfprintf(stderr, format, arguments);
    std::fputc('\n', stderr);
    va_end(arguments);
}

// The documented exception to "no global state": Jolt's registry is process-wide.
std::mutex g_mutex;
int g_leases = 0;

} // namespace

JoltRegistryLease::JoltRegistryLease() {
    const std::scoped_lock lock{g_mutex};
    if (g_leases++ == 0) {
        JPH::RegisterDefaultAllocator();
        JPH::Trace = trace;
        JPH::Factory::sInstance = new JPH::Factory();
        JPH::RegisterTypes();
    }
}

JoltRegistryLease::~JoltRegistryLease() {
    const std::scoped_lock lock{g_mutex};
    if (--g_leases == 0) {
        JPH::UnregisterTypes();
        delete JPH::Factory::sInstance;
        JPH::Factory::sInstance = nullptr;
    }
}

} // namespace bytee::physics::detail
